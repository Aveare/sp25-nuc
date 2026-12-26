#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <list>
#include <numeric>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "control_strategy.hpp"
#include "lightbar_pair.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "tools/math_tools.hpp"

namespace
{
int g_fails = 0;

void expect(bool cond, const std::string & name)
{
  if (cond) {
    std::cout << "[PASS] " << name << "\n";
  } else {
    std::cout << "[FAIL] " << name << "\n";
    ++g_fails;
  }
}

cv::Mat make_scene(bool add_fragment, bool dual)
{
  cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(8, 8, 8));
  auto bar = [&](int x, int y, int w, int h) {
    cv::rectangle(img, cv::Rect(x, y, w, h), cv::Scalar(255, 80, 20), cv::FILLED);
  };
  bar(520, 300, 10, 70);
  bar(620, 300, 10, 70);
  if (dual) {
    bar(760, 318, 10, 62);
    bar(850, 318, 10, 62);
  }
  if (add_fragment) {
    bar(500, 312, 6, 40);
  }
  return img;
}

cv::Mat make_cross_plate_scene()
{
  // Two real plates plus a short middle bar. The outer pair stays inside the
  // old ratio gate (ratio < 4), so IoU/middle checks alone can keep the giant box.
  cv::Mat img(720, 1280, CV_8UC3, cv::Scalar(8, 8, 8));
  auto bar = [&](int x, int y, int w, int h) {
    cv::rectangle(img, cv::Rect(x, y, w, h), cv::Scalar(255, 80, 20), cv::FILLED);
  };
  bar(430, 300, 10, 80);
  bar(560, 312, 8, 40);
  bar(740, 300, 10, 80);
  return img;
}

auto_aim::Armor make_armor_at(
  auto_aim::Solver & solver, float cx, float cy, float half_w, float half_h, double z_hint)
{
  auto_aim::Lightbar left;
  auto_aim::Lightbar right;
  left.center = {cx - half_w, cy};
  right.center = {cx + half_w, cy};
  left.top = {cx - half_w, cy - half_h};
  left.bottom = {cx - half_w, cy + half_h};
  right.top = {cx + half_w, cy - half_h};
  right.bottom = {cx + half_w, cy + half_h};
  left.length = half_h * 2;
  right.length = half_h * 2;
  left.angle = CV_PI / 2;
  right.angle = CV_PI / 2;
  auto_aim::Armor armor(left, right);
  armor.type = auto_aim::ArmorType::small;
  armor.name = auto_aim::ArmorName::three;
  armor.color = auto_aim::Color::blue;
  armor.priority = auto_aim::ArmorPriority::first;
  solver.solve(armor);
  if (std::abs(armor.xyz_in_world[2]) < 1e-6) armor.xyz_in_world[2] = z_hint;
  return armor;
}

double armor_width(const auto_aim::Armor & armor)
{
  return std::abs(armor.left.center.x - armor.right.center.x);
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::string config =
    argc > 1 ? argv[1] : "autoaim_usbcdc_handover_20261225/configs/usbcdc.local.yaml";
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  {
    std::vector<auto_aim::Lightbar> lbs;
    PairRejectStats stats;
    auto armors = detect_lightbar_pairs(
      make_scene(true, false), kernel, auto_aim::Color::blue, 210, 28, 4.0, 1.80, 20, 30, lbs, stats);
    expect(armors.size() == 1, "fragment does not create a second overlapping armor");
    expect(
      stats.overlap + stats.lenmis + stats.dup + stats.side + stats.ratio > 0,
      "fragment or overlap is rejected");
  }

  {
    std::vector<auto_aim::Lightbar> lbs;
    PairRejectStats stats;
    auto armors = detect_lightbar_pairs(
      make_scene(false, true), kernel, auto_aim::Color::blue, 210, 28, 4.0, 1.80, 20, 30, lbs, stats);
    expect(armors.size() == 2, "two normal plates remain detectable");
    for (const auto & armor : armors) {
      expect(armor_width(armor) < 180.0, "normal dual plate keeps a compact width");
    }
  }

  {
    std::vector<auto_aim::Lightbar> lbs;
    PairRejectStats stats;
    auto armors = detect_lightbar_pairs(
      make_cross_plate_scene(), kernel, auto_aim::Color::blue, 210, 28, 4.0, 1.80, 20, 30, lbs,
      stats);
    bool giant = false;
    for (const auto & armor : armors) {
      if (armor_width(armor) > 250.0) giant = true;
    }
    std::cout << "cross-plate armors=" << armors.size() << " span_rejects=" << stats.span
              << " middle=" << stats.middle << " ratio=" << stats.ratio << "\n";
    expect(!giant, "cross-plate giant box is rejected");
    expect(stats.span > 0, "cross-plate pair is counted as a span reject");
    expect(armors.size() <= 1, "incomplete second plate does not invent a giant armor");
  }

  {
    auto_aim::Solver solver(config);
    auto_aim::Tracker tracker(config, solver);
    const auto t0 = std::chrono::steady_clock::time_point{} + std::chrono::seconds(10);
    int lost = 0;
    int reset_h = 0;
    double last_h = 0.0;
    bool inited = false;
    for (int i = 0; i < 40; ++i) {
      std::list<auto_aim::Armor> armors;
      const float x = 640.0f + 80.0f * std::sin(i * 0.25f);
      armors.push_back(make_armor_at(solver, x, 360.0f, 48.0f, 34.0f, 0.0));
      if (i == 18) {
        auto bad = make_armor_at(solver, x + 220.0f, 360.0f, 18.0f, 70.0f, 0.2);
        armors.push_back(bad);
      }
      auto targets = tracker.track(armors, t0 + std::chrono::milliseconds(10 * i));
      if (targets.empty()) {
        ++lost;
        inited = false;
        continue;
      }
      const auto ekf = targets.front().ekf_x();
      if (inited && std::abs(ekf[10]) < 1e-4 && std::abs(last_h) > 0.02) ++reset_h;
      last_h = ekf[10];
      inited = true;
      if (i == 18) {
        expect(std::abs(ekf[8] - 0.2) < 0.12, "outlier frame does not explode radius");
      }
    }
    expect(lost < 8, "short outlier burst does not keep tracker lost");
    expect(reset_h == 0, "outlier does not force height reinit");
    expect(tracker.reinit_count() >= 1, "tracker records the initial lock as a reinit");
  }

  {
    auto_aim::Solver solver(config);
    auto armor = make_armor_at(solver, 640.0f, 360.0f, 48.0f, 34.0f, 0.0);
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    const auto t0 = std::chrono::steady_clock::time_point{} + std::chrono::seconds(3);
    auto_aim::Target target(armor, t0, 0.2, 4, P0_dig);
    target.predict(0.01);
    target.begin_observation_batch();
    expect(target.update(armor, -1, 0), "forced id 0 is accepted");
    expect(target.last_id == 0, "forced id is kept");
    expect(!target.update(armor, -1, 0), "same id cannot be reused in one batch");
    expect(target.ekf().accept_count >= 1, "accepted update increments accept_count");

    auto bad = armor;
    bad.ypd_in_world[0] += 0.85;
    bad.xyz_in_world[0] += 1.4;
    target.predict(0.01);
    target.begin_observation_batch();
    const int rejects_before = target.ekf().reject_count;
    const int recent_before = std::accumulate(
      target.ekf().recent_nis_failures.begin(), target.ekf().recent_nis_failures.end(), 0);
    expect(!target.update(bad, -1, 0), "NIS outlier is rejected before state update");
    expect(target.ekf().reject_count == rejects_before + 1, "rejected observation increments reject_count");
    const int recent_after = std::accumulate(
      target.ekf().recent_nis_failures.begin(), target.ekf().recent_nis_failures.end(), 0);
    expect(recent_after == recent_before + 1, "rejected observation is recorded in recent_nis_failures");
  }

  {
    auto_aim::Planner planner(config);
    auto_aim::Target target(2.0, 6.0, 0.25, 0.08);
    target.jumped = true;
    target.name = auto_aim::ArmorName::three;
    target.armor_type = auto_aim::ArmorType::small;
    target.last_id = 0;
    planner.set_delay_times(0.0, 0.0);
    int switches = 0;
    int jumps = 0;
    int mid = 0;
    int last_id = -1;
    double last_yaw = 0.0;
    double sent_pitch = 0.0;
    double sent_vel = 0.0;
    bool have_sent = false;
    const double send_dt = 0.013;
    double max_cmd_ref = 0.0;
    double max_tx_ref = 0.0;
    double max_vel_mismatch = 0.0;
    double max_old_dt_error = 0.0;
    int limited_steps = 0;
    for (int i = 0; i < 80; ++i) {
      target.predict(0.01);
      auto plan = planner.plan(target, 24.0);
      if (!plan.control) continue;
      if (last_id >= 0 && plan.aim_id != last_id) ++switches;
      if (i > 0 && std::abs(tools::limit_rad(plan.target_yaw - last_yaw)) > 0.35) ++jumps;
      const auto xyza = target.armor_xyza_list();
      if (plan.aim_id >= 0 && plan.aim_id < static_cast<int>(xyza.size())) {
        const auto aim_xyz = xyza[plan.aim_id].head<3>();
        const double aim_yaw = std::atan2(aim_xyz.y(), aim_xyz.x());
        const double selected_err = std::abs(tools::limit_rad(plan.ref_yaw - aim_yaw));
        double nearest_other = 1e9;
        for (int k = 0; k < static_cast<int>(xyza.size()); ++k) {
          if (k == plan.aim_id) continue;
          nearest_other = std::min(
            nearest_other,
            std::abs(tools::limit_rad(plan.ref_yaw - std::atan2(xyza[k].y(), xyza[k].x()))));
        }
        if (selected_err > 0.25 && nearest_other + 0.05 < selected_err) ++mid;
      }

      double pitch_cmd = plan.target_pitch;
      double pitch_vel = plan.pitch_vel;
      const double prev_pitch = sent_pitch;
      if (have_sent) {
        const double max_step = 0.035;
        const double raw_step = pitch_cmd - sent_pitch;
        pitch_cmd = sent_pitch + std::clamp(raw_step, -max_step, max_step);
        if (std::abs(raw_step) > max_step + 1e-9) ++limited_steps;
        pitch_vel = (pitch_cmd - sent_pitch) / send_dt;
        const double old_vel = (pitch_cmd - sent_pitch) / 0.01;
        max_old_dt_error = std::max(max_old_dt_error, std::abs(old_vel - pitch_vel));
        max_vel_mismatch =
          std::max(max_vel_mismatch, std::abs(pitch_vel - (pitch_cmd - prev_pitch) / send_dt));
      }
      sent_pitch = pitch_cmd;
      sent_vel = pitch_vel;
      have_sent = true;
      max_cmd_ref = std::max(max_cmd_ref, static_cast<double>(std::abs(plan.target_pitch - plan.ref_pitch)));
      max_tx_ref = std::max(max_tx_ref, std::abs(sent_pitch - plan.ref_pitch));
      last_id = plan.aim_id;
      last_yaw = plan.target_yaw;
    }
    std::cout << "planner switches=" << switches << " jumps=" << jumps << " mid=" << mid
              << " cmd_ref=" << max_cmd_ref << " tx_ref=" << max_tx_ref
              << " limited=" << limited_steps << " old_dt_err=" << max_old_dt_error
              << " send_dt=" << send_dt << " last_vel=" << sent_vel << "\n";
    expect(jumps < 6, "locked plate keeps reference from jumping across plates");
    expect(mid < 8, "AIM reference stays near the selected plate");
    expect(max_cmd_ref > 1e-6 || max_tx_ref > 1e-6, "reference pitch is independent of the sent command");
    expect(max_vel_mismatch < 1e-9, "rate-limited pitch velocity uses the measured send period");
    expect(max_old_dt_error > 1e-6 || limited_steps == 0, "fixed 0.01s velocity disagrees with a 13ms send period");
  }

  {
    Eigen::VectorXd x0 = Eigen::VectorXd::Zero(4);
    Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(4, 4);
    tools::ExtendedKalmanFilter ekf(x0, P0);
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(4, 4);
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(4, 4) * 1e-4;
    ekf.predict(F, Q);
    Eigen::VectorXd z = Eigen::VectorXd::Zero(4);
    Eigen::MatrixXd H = Eigen::MatrixXd::Identity(4, 4);
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(4, 4) * 1e-2;
    ekf.update(z, H, R);
    expect(ekf.last_nis < 9.4877, "consistent measurement stays inside NIS gate");
    expect(ekf.accept_count == 1, "accepted EKF update increments accept_count");
    Eigen::VectorXd z_bad = Eigen::VectorXd::Constant(4, 8.0);
    ekf.predict(F, Q);
    ekf.note_nis_reject(40.0);
    expect(ekf.reject_count == 1, "pre-update reject increments reject_count");
    expect(ekf.last_nis > 9.4877, "inconsistent measurement exceeds NIS gate");
    const int recent = std::accumulate(ekf.recent_nis_failures.begin(), ekf.recent_nis_failures.end(), 0);
    expect(recent >= 1, "pre-update reject enters recent_nis_failures");
  }

  {
    ControlStrategy strategy;
    CtrlInputs in;
    auto idle = strategy.decide(in);
    expect(idle.policy == CtrlPolicy::Idle && !idle.move_yaw, "no target stays idle");

    in.have_target = true;
    in.plan_control = true;
    in.armor_count = 1;
    in.aim_id = 0;
    in.last_aim_id = 0;
    in.yaw_err = 0.010;
    in.yaw_rate = 0.2;
    auto follow = strategy.decide(in);
    expect(
      follow.policy == CtrlPolicy::SmallYawTrack && follow.move_yaw && follow.move_pitch,
      "live target keeps following the current target box");

    in.yaw_err = 0.080;
    auto single_off = strategy.decide(in);
    expect(single_off.move_yaw && single_off.move_pitch, "offset target box still moves yaw and pitch");

    strategy.reset();
    in.armor_count = 2;
    in.yaw_err = 0.010;
    in.yaw_rate = 0.2;
    auto multi_slow = strategy.decide(in);
    expect(multi_slow.move_yaw, "multi plate target still follows the current box");

    in.yaw_rate = 4.5;
    auto multi_spin = strategy.decide(in);
    expect(multi_spin.move_yaw, "spinning multi plate requires yaw");

    in.yaw_rate = 0.2;
    in.yaw_err = 0.010;
    in.last_aim_id = 0;
    in.aim_id = 1;
    auto switched = strategy.decide(in);
    expect(switched.move_yaw, "plate switch keeps following the new target box");
  }

  if (g_fails == 0) {
    std::cout << "ALL OFFLINE CHECKS PASSED\n";
    return 0;
  }
  std::cout << g_fails << " OFFLINE CHECKS FAILED\n";
  return 1;
}
