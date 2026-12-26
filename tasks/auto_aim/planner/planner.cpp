#include "planner.hpp"

#include <cmath>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{

Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  coming_angle_ = tools::read<double>(yaml, "comming_angle") / 57.3;
  leaving_angle_ = tools::read<double>(yaml, "leaving_angle") / 57.3;

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

int Planner::select_aim_armor_id(const Target & target) const
{
  const auto xyza_list = target.armor_xyza_list();
  if (xyza_list.empty()) return -1;
  if (!target.jumped) return 0;

  const Eigen::VectorXd ekf_x = target.ekf_x();
  const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
  const double yaw_rate = ekf_x[7];

  int best_id = 0;
  double best_cost = 1e10;
  int incoming_id = -1;
  double incoming_cost = 1e10;

  for (int i = 0; i < static_cast<int>(xyza_list.size()); i++) {
    const double delta = tools::limit_rad(xyza_list[i][3] - center_yaw);
    const double abs_delta = std::abs(delta);

    if (std::abs(yaw_rate) <= 1.0) {
      if (abs_delta > 60.0 / 57.3) continue;
      if (abs_delta < best_cost) {
        best_cost = abs_delta;
        best_id = i;
      }
      continue;
    }

    const bool leaving =
      (yaw_rate > 0.0 && delta > leaving_angle_) || (yaw_rate < 0.0 && delta < -leaving_angle_);
    if (!leaving && abs_delta <= coming_angle_ && abs_delta < best_cost) {
      best_cost = abs_delta;
      best_id = i;
    }

    // After the front plate passes the leaving angle, take the next plate
    // that is rotating toward the camera, even if it is still outside the
    // coming window. Waiting for a pure facing score keeps aim on a plate
    // that can no longer be hit.
    const bool incoming = (yaw_rate > 0.0 && delta < 0.0) || (yaw_rate < 0.0 && delta > 0.0);
    if (incoming && abs_delta < 90.0 / 57.3 && abs_delta < incoming_cost) {
      incoming_cost = abs_delta;
      incoming_id = i;
    }
  }

  int chosen = best_id;
  if (best_cost >= 1e9) {
    if (incoming_id >= 0) chosen = incoming_id;
    else {
      for (int i = 0; i < static_cast<int>(xyza_list.size()); i++) {
        const double abs_delta = std::abs(tools::limit_rad(xyza_list[i][3] - center_yaw));
        if (abs_delta < best_cost) {
          best_cost = abs_delta;
          best_id = i;
        }
      }
      chosen = best_id;
    }
  }

  // Keep the previous plate while it is still inside the leaving window so a
  // single noisy frame cannot jump the reference onto the next plate and back.
  if (last_aim_id_ >= 0 && last_aim_id_ < static_cast<int>(xyza_list.size()) && chosen != last_aim_id_) {
    const double last_delta = tools::limit_rad(xyza_list[last_aim_id_][3] - center_yaw);
    const bool last_leaving =
      (yaw_rate > 0.0 && last_delta > leaving_angle_) ||
      (yaw_rate < 0.0 && last_delta < -leaving_angle_);
    if (!last_leaving && std::abs(last_delta) <= coming_angle_) chosen = last_aim_id_;
  }
  return chosen;
}

Eigen::Vector4d Planner::armor_by_id(const Target & target, int id) const
{
  const auto xyza_list = target.armor_xyza_list();
  if (id < 0 || id >= static_cast<int>(xyza_list.size())) return Eigen::Vector4d::Zero();
  return xyza_list[id];
}

Eigen::Vector4d Planner::select_aim_armor(const Target & target) const
{
  return armor_by_id(target, select_aim_armor_id(target));
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  if (bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = 22;
  }

  // 1. Predict fly_time
  locked_aim_id_ = select_aim_armor_id(target);
  const Eigen::Vector4d aim_armor = armor_by_id(target, locked_aim_id_);
  Eigen::Vector3d xyz = aim_armor.head<3>();
  auto min_dist = xyz.head<2>().norm();
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  target.predict(bullet_traj.fly_time);
  locked_aim_id_ = select_aim_armor_id(target);

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  Eigen::Matrix<double, 2, 1> ballistic;
  try {
    ballistic = aim(target, bullet_speed);
    yaw0 = ballistic(0);
    traj = get_trajectory(target, yaw0, bullet_speed);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);
  plan.aim_id = locked_aim_id_;
  // Keep the ballistic aim as the reference. The trajectory midpoint is the
  // command that will be rate-limited before USB-CDC send.
  plan.ref_yaw = static_cast<float>(ballistic(0));
  plan.ref_pitch = static_cast<float>(ballistic(1));
  last_aim_id_ = locked_aim_id_;

  auto shoot_offset_ = 2;
  plan.fire =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  return plan;
}

void Planner::set_delay_times(double low_speed_delay_time, double high_speed_delay_time)
{
  low_speed_delay_time_ = low_speed_delay_time;
  high_speed_delay_time_ = high_speed_delay_time;
}

void Planner::reset()
{
  locked_aim_id_ = -1;
  last_aim_id_ = -1;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  const int aim_id = locked_aim_id_ >= 0 ? locked_aim_id_ : select_aim_armor_id(target);
  const Eigen::Vector4d aim_armor = armor_by_id(target, aim_id);
  Eigen::Vector3d xyz = aim_armor.head<3>();
  double yaw = aim_armor[3];
  auto min_dist = xyz.head<2>().norm();
  debug_xyza = aim_armor;

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(Target & target, double yaw0, double bullet_speed)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

}  // namespace auto_aim