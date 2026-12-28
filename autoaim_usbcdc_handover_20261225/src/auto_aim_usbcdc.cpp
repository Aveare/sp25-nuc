#include <fmt/core.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <list>
#include <mutex>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <fstream>
#include <unistd.h>
#endif

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/sp_usbcdc_protocol.h"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/classifier.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

#if __has_include("lightbar_pair.hpp")
#include "lightbar_pair.hpp"
#include "control_strategy.hpp"
#else
#include "src/lightbar_pair.hpp"
#include "src/control_strategy.hpp"
#endif

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/usbcdc.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

constexpr const char * kBuildId = "usbcdc-main-r16";

struct PlanSnapshot
{
  uint64_t seq = 0;
  uint8_t tx_mode = 0;
  float cmd_yaw = 0;
  float cmd_pitch = 0;
  float cmd_pitch_vel = 0;
  float cmd_pitch_acc = 0;
  float ref_yaw = 0;
  float ref_pitch = 0;
  int plan_id = -1;
  double send_dt = 0.01;
  double yaw_err = 0;
  const char * ctrl_name = "IDLE";
  std::vector<Eigen::Vector4d> pred_xyza;
};

#ifdef __linux__
static std::string runtime_exe_path()
{
  char buf[512] = {};
  const ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n <= 0) return {};
  return std::string(buf, static_cast<size_t>(n));
}

static bool runtime_matches_disk(std::string & detail)
{
  const std::string exe = runtime_exe_path();
  detail = exe;
  if (exe.empty()) return false;
  if (exe.find("(deleted)") != std::string::npos) return false;
  std::ifstream self("/proc/self/exe", std::ios::binary);
  std::ifstream disk(exe, std::ios::binary);
  if (!self || !disk) return false;
  self.seekg(0, std::ios::end);
  disk.seekg(0, std::ios::end);
  if (self.tellg() != disk.tellg()) return false;
  self.seekg(0);
  disk.seekg(0);
  constexpr std::size_t kChunk = 1 << 16;
  std::string a(kChunk, '\0'), b(kChunk, '\0');
  while (self && disk) {
    self.read(a.data(), static_cast<std::streamsize>(kChunk));
    disk.read(b.data(), static_cast<std::streamsize>(kChunk));
    const auto na = self.gcount();
    const auto nb = disk.gcount();
    if (na != nb || a.compare(0, static_cast<size_t>(na), b, 0, static_cast<size_t>(nb)) != 0)
      return false;
    if (na == 0) break;
  }
  return true;
}
#endif


struct TimingStats
{
  double capture_ms = 0;
  double pose_ms = 0;
  double detect_ms = 0;
  double track_ms = 0;
  double ctrl_ms = 0;
  double draw_ms = 0;
  double e2e_ms = 0;
  double delay_s = 0;
};

struct ViewSnapshot
{
  cv::Mat img;
  std::vector<auto_aim::Lightbar> lightbars;
  std::list<auto_aim::Armor> armors;
  std::list<auto_aim::Target> targets;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  io::GimbalState gs{};
  io::GimbalMode mode = io::GimbalMode::IDLE;
  uint8_t tx_mode = SP_CMD_IDLE;
  float cmd_yaw = 0;
  float cmd_pitch = 0;
  float ref_yaw = 0;
  float ref_pitch = 0;
  int obs_id = -1;
  int plan_id = -1;
  double fps = 0;
  double px_dx = 0;
  double px_dy = 0;
  TimingStats timing;
  PairRejectStats rejects;
  bool use_lightbar_only = true;
  uint64_t seq = 0;
  uint64_t plan_seq = 0;
  std::vector<Eigen::Vector4d> pred_xyza;
  std::string build_id;
  bool runtime_ok = true;
  double yaw_err = 0;
  const char * ctrl_name = "IDLE";
};

static void draw_debug_view(
  const ViewSnapshot & snap, auto_aim::Solver & solver, const std::string & mode_str)
{
  cv::Mat show = snap.img.clone();
  for (const auto & lb : snap.lightbars) {
    cv::Scalar c =
      (lb.color == auto_aim::Color::blue) ? cv::Scalar(255, 200, 0) : cv::Scalar(0, 100, 255);
    cv::line(show, lb.top, lb.bottom, c, 3);
    cv::circle(show, lb.center, 4, cv::Scalar(0, 255, 255), -1);
  }
  for (const auto & armor : snap.armors) {
    std::vector<cv::Point> pts;
    for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
    cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
    auto label = fmt::format(
                   "{} {} {:.2f}", auto_aim::COLORS[armor.color],
                   auto_aim::ARMOR_NAMES[armor.name], armor.confidence);
    tools::draw_text(
      show, label, cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10),
      cv::Scalar(0, 255, 0), 0.6, 2);
  }

  auto line1 = fmt::format(
    "FPS: {:.1f} | {} | LB:{} Armors:{} Tgt:{} | {} | fire=LOCKED | {}{}", snap.fps, mode_str,
    snap.lightbars.size(), snap.armors.size(), snap.targets.size(),
    snap.use_lightbar_only ? "LB+CLS" : "YOLO", snap.build_id,
    snap.runtime_ok ? "" : " | RUNTIME_MISMATCH");
  auto line2 = fmt::format(
    "RX yaw={:.3f} pitch={:.3f} bspd={:.1f} | TX mode={} yaw={:.3f} pitch={:.3f} | REF yaw={:.3f} pitch={:.3f} | {} yaw_err={:.3f}",
    snap.gs.yaw, snap.gs.pitch, snap.gs.bullet_speed, snap.tx_mode, snap.cmd_yaw, snap.cmd_pitch,
    snap.ref_yaw, snap.ref_pitch, snap.ctrl_name, snap.yaw_err);
  auto line_t = fmt::format(
    "dt cap:{:.1f} pose:{:.1f} det:{:.1f} trk:{:.1f} ctrl:{:.1f} draw:{:.1f} e2e:{:.1f}ms dly:{:.0f}ms",
    snap.timing.capture_ms, snap.timing.pose_ms, snap.timing.detect_ms, snap.timing.track_ms,
    snap.timing.ctrl_ms, snap.timing.draw_ms, snap.timing.e2e_ms, snap.timing.delay_s * 1e3);
  tools::draw_text(show, line1, cv::Point(10, 30), cv::Scalar(0, 255, 255), 0.62, 2);
  tools::draw_text(show, line2, cv::Point(10, 58), cv::Scalar(0, 255, 0), 0.58, 2);
  tools::draw_text(show, line_t, cv::Point(10, 86), cv::Scalar(180, 255, 180), 0.52, 2);

  solver.set_R_gimbal2world(snap.q);
  if (!snap.targets.empty()) {
    const auto & tgt = snap.targets.front();
    auto ekf_x = tgt.ekf_x();
    auto line3 = fmt::format(
      "EKF r={:.3f}m l={:.3f}m h={:.3f}m z={:.3f}m w={:.2f}rad/s | obs={} plan={} seq={}/{} dx={:.1f} dy={:.1f}",
      ekf_x[8], ekf_x[9], ekf_x[10], ekf_x[4], ekf_x[7], snap.obs_id, snap.plan_id, snap.seq,
      snap.plan_seq, snap.px_dx, snap.px_dy);
    tools::draw_text(show, line3, cv::Point(10, 114), cv::Scalar(255, 255, 0), 0.58, 2);

    std::vector<cv::Point3f> center_w{
      {static_cast<float>(ekf_x[0]), static_cast<float>(ekf_x[2]), static_cast<float>(ekf_x[4])}};
    auto center_px = solver.world2pixel(center_w);
    if (
      !center_px.empty() && center_px[0].x >= 0 && center_px[0].x < show.cols &&
      center_px[0].y >= 0 && center_px[0].y < show.rows) {
      cv::drawMarker(show, center_px[0], cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 20, 2);
      tools::draw_text(
        show, "C", cv::Point(cvRound(center_px[0].x) + 8, cvRound(center_px[0].y) - 8),
        cv::Scalar(255, 0, 255), 0.6, 2);
    }

    auto xyza_list = tgt.armor_xyza_list();
    for (std::size_t idx = 0; idx < xyza_list.size(); ++idx) {
      const auto & xyza = xyza_list[idx];
      auto pts_f = solver.reproject_armor(xyza.head<3>(), xyza[3], tgt.armor_type, tgt.name);
      if (pts_f.size() != 4) continue;
      std::vector<cv::Point> pts;
      bool in_view = false;
      for (const auto & p : pts_f) {
        pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
        if (p.x >= -200 && p.x < show.cols + 200 && p.y >= -200 && p.y < show.rows + 200)
          in_view = true;
      }
      if (!in_view) continue;
      cv::Scalar box_color = (static_cast<int>(idx) == snap.plan_id) ? cv::Scalar(0, 255, 255)
                                                                    : cv::Scalar(255, 200, 0);
      const int box_thick = (static_cast<int>(idx) == snap.plan_id) ? 3 : 2;
      cv::polylines(show, pts, true, box_color, box_thick);
      tools::draw_text(
        show, fmt::format("#{}", idx), cv::Point(pts[0].x, std::max(20, pts[0].y - 6)), box_color,
        0.6, 2);
    }
  }

  double proj_dist = 2.0;
  if (!snap.targets.empty()) {
    auto ekf_x = snap.targets.front().ekf_x();
    double d = std::sqrt(ekf_x[0] * ekf_x[0] + ekf_x[2] * ekf_x[2] + ekf_x[4] * ekf_x[4]);
    if (d > 0.3 && d < 12.0) proj_dist = d;
  }
  auto yaw_pitch_to_world = [&](double y, double p, double dist) {
    return cv::Point3f(
      static_cast<float>(dist * std::cos(p) * std::cos(y)),
      static_cast<float>(dist * std::cos(p) * std::sin(y)),
      static_cast<float>(-dist * std::sin(p)));
  };
  {
    std::vector<cv::Point3f> bore_w{yaw_pitch_to_world(snap.gs.yaw, snap.gs.pitch, proj_dist)};
    auto bore_px = solver.world2pixel(bore_w);
    if (
      !bore_px.empty() && bore_px[0].x >= 0 && bore_px[0].x < show.cols && bore_px[0].y >= 0 &&
      bore_px[0].y < show.rows) {
      cv::drawMarker(show, bore_px[0], cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 36, 2);
      cv::circle(show, bore_px[0], 6, cv::Scalar(255, 255, 255), 1);
      tools::draw_text(
        show, "GUN", cv::Point(cvRound(bore_px[0].x) + 12, cvRound(bore_px[0].y) + 18),
        cv::Scalar(255, 255, 255), 0.55, 2);
    }

    if (snap.tx_mode != SP_CMD_IDLE) {
      std::vector<cv::Point3f> ref_w{yaw_pitch_to_world(snap.ref_yaw, snap.ref_pitch, proj_dist)};
      auto ref_px = solver.world2pixel(ref_w);
      if (
        !ref_px.empty() && ref_px[0].x >= 0 && ref_px[0].x < show.cols && ref_px[0].y >= 0 &&
        ref_px[0].y < show.rows) {
        cv::drawMarker(show, ref_px[0], cv::Scalar(0, 255, 255), cv::MARKER_TILTED_CROSS, 16, 2);
        tools::draw_text(
          show, "REF", cv::Point(cvRound(ref_px[0].x) + 10, cvRound(ref_px[0].y) + 16),
          cv::Scalar(0, 255, 255), 0.5, 2);
      }

      std::vector<cv::Point3f> aim_w{yaw_pitch_to_world(snap.cmd_yaw, snap.cmd_pitch, proj_dist)};
      auto aim_px = solver.world2pixel(aim_w);
      if (
        !aim_px.empty() && aim_px[0].x >= 0 && aim_px[0].x < show.cols && aim_px[0].y >= 0 &&
        aim_px[0].y < show.rows) {
        cv::circle(show, aim_px[0], 10, cv::Scalar(0, 0, 255), 2);
        cv::circle(show, aim_px[0], 3, cv::Scalar(0, 0, 255), -1);
        tools::draw_text(
          show, "AIM", cv::Point(cvRound(aim_px[0].x) + 12, cvRound(aim_px[0].y) - 8),
          cv::Scalar(0, 0, 255), 0.6, 2);
      }
    }
  }

  cv::Mat view;
  cv::resize(show, view, cv::Size(720, 540));
  cv::imshow("sp25_usbcdc_view", view);
}

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);
  bool small_yaw_only = yaml["small_yaw_only"].as<bool>(false);
  bool use_lightbar_only = yaml["use_lightbar_only"].as<bool>(false);
  bool enable_record = yaml["enable_record"].as<bool>(false);
  bool enable_debug_view = yaml["enable_debug_view"].as<bool>(true);
  bool enable_timing_log = yaml["enable_timing_log"].as<bool>(true);
  bool enable_auto_delay = yaml["enable_auto_delay"].as<bool>(true);
  double auto_delay_margin = yaml["auto_delay_margin"].as<double>(0.015);
  double yaml_low_delay = yaml["low_speed_delay_time"].as<double>(0.0);
  double yaml_high_delay = yaml["high_speed_delay_time"].as<double>(0.0);
  std::string enemy_str = yaml["enemy_color"].as<std::string>("blue");
  auto enemy_color = (enemy_str == "red") ? auto_aim::Color::red : auto_aim::Color::blue;

  double lb_threshold = yaml["lightbar_threshold"].as<double>(210);
  double lb_min_len = yaml["lightbar_min_length"].as<double>(28);
  double lb_max_ar = yaml["lightbar_max_armor_ratio"].as<double>(4.0);
  double lb_max_sr = yaml["lightbar_max_side_ratio"].as<double>(1.8);
  double lb_max_ad = yaml["lightbar_max_angle_diff"].as<double>(20.0);
  double lb_max_re = yaml["lightbar_max_rect_err"].as<double>(30.0);
  const double yaw_offset = yaml["yaw_offset"].as<double>(-0.8) / 57.3;
  const double pitch_offset = yaml["pitch_offset"].as<double>(-1.0) / 57.3;

  // Yaw/Pitch anti-shake & rate-limit tuning parameters (defaults match 165fps baseline)
  const double yaw_alpha = std::clamp(yaml["yaw_alpha"].as<double>(0.80), 0.05, 1.0);
  const double yaw_deadzone_rad = std::clamp(yaml["yaw_deadzone_rad"].as<double>(0.004), 0.0, 0.05);
  const double yaw_max_step_rad =
    std::clamp(yaml["yaw_max_step_rad"].as<double>(0.045), 0.005, 0.25);
  const double yaw_vel_lpf = std::clamp(yaml["yaw_vel_lpf"].as<double>(0.45), 0.05, 1.0);
  const double yaw_max_vel = std::clamp(yaml["yaw_max_vel_rad_s"].as<double>(4.0), 0.5, 12.0);
  const double pitch_alpha = std::clamp(yaml["pitch_alpha"].as<double>(0.18), 0.05, 1.0);
  const double pitch_deadzone_rad =
    std::clamp(yaml["pitch_deadzone_rad"].as<double>(0.006), 0.0, 0.05);
  const double pitch_max_step_rad =
    std::clamp(yaml["pitch_max_step_rad"].as<double>(0.010), 0.002, 0.15);
  const double pitch_vel_lpf = std::clamp(yaml["pitch_vel_lpf"].as<double>(0.30), 0.05, 1.0);
  const double pitch_max_vel = std::clamp(yaml["pitch_max_vel_rad_s"].as<double>(1.5), 0.2, 8.0);
  // Variable-speed anti-gyro strategy: low |w| chases plate actively; high |w| locks predicted center
  const double spin_low_w = std::clamp(yaml["spin_low_w"].as<double>(2.2), 0.5, 8.0);
  const double spin_high_w =
    std::max(spin_low_w + 0.5, std::clamp(yaml["spin_high_w"].as<double>(4.2), 1.0, 12.0));
  const double yaw_alpha_high = std::clamp(yaml["yaw_alpha_high"].as<double>(0.35), 0.05, 1.0);
  const double yaw_max_step_high =
    std::clamp(yaml["yaw_max_step_high"].as<double>(0.015), 0.003, 0.15);
  const double high_speed_center_weight =
    std::clamp(yaml["high_speed_center_weight"].as<double>(0.85), 0.0, 1.0);

  tools::Exiter exiter;
  tools::Plotter plotter;
  std::unique_ptr<tools::Recorder> recorder;
  if (enable_record) recorder = std::make_unique<tools::Recorder>();

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  bool use_lightbar_cls = yaml["use_lightbar_cls"].as<bool>(true);
  std::unique_ptr<auto_aim::YOLO> yolo;
  std::unique_ptr<auto_aim::Classifier> classifier;
  if (!use_lightbar_only) {
    yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
  } else if (use_lightbar_cls) {
    classifier = std::make_unique<auto_aim::Classifier>(config_path);
  }
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  struct TimedTarget
  {
    std::optional<auto_aim::Target> target;
    std::chrono::steady_clock::time_point t{};
    uint64_t seq = 0;
    std::vector<std::pair<int, Eigen::Vector3d>> observations;
  };
  tools::ThreadSafeQueue<TimedTarget, true> target_queue(1);
  target_queue.push(TimedTarget{});

  struct CapturedFrame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t{};
    double capture_ms = 0;
  };
  struct DetectedFrame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point t{};
    double capture_ms = 0;
    double detect_ms = 0;
    double pose_ms = 0;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    io::GimbalState gs{};
    std::vector<auto_aim::Lightbar> lightbars;
    std::list<auto_aim::Armor> armors;
    PairRejectStats rejects;
  };
  tools::ThreadSafeQueue<CapturedFrame, true> capture_queue(1);
  tools::ThreadSafeQueue<DetectedFrame, true> detect_queue(1);
  std::mutex solver_mutex;
  std::mutex view_mutex;
  std::condition_variable view_cv;
  ViewSnapshot latest_view;
  bool view_ready = false;
  uint64_t view_seq = 0;

  cv::Mat morph_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  std::atomic<bool> quit = false;
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};
  std::mutex plan_mutex;
  PlanSnapshot plan_snap;
  std::atomic<double> applied_delay_s{0.0};
  std::atomic<double> last_e2e_ms{0.0};
  std::atomic<int64_t> last_image_ns{0};

  std::string runtime_detail = "n/a";
  bool runtime_ok = true;
#ifdef __linux__
  runtime_ok = runtime_matches_disk(runtime_detail);
#endif
  tools::logger()->info(
    "[USB-CDC] build={} runtime={} match={}", kBuildId, runtime_detail, runtime_ok);
  if (!runtime_ok) {
    tools::logger()->warn(
      "[USB-CDC] running binary does not match the file on disk; do not use this process to judge new code");
  }

  tools::logger()->info(
    "[USB-CDC] small_yaw_only={} use_lightbar_only={} debug_view={} auto_delay={} enemy={} "
    "(thr={:.0f}, minL={:.0f}, ar<{:.1f}, sr<{:.2f}, ad<{:.0f}, re<{:.0f})",
    small_yaw_only, use_lightbar_only, enable_debug_view, enable_auto_delay, enemy_str, lb_threshold,
    lb_min_len, lb_max_ar, lb_max_sr, lb_max_ad, lb_max_re);
  tools::logger()->info(
    "[USB-CDC] ctrl yaw(a={:.2f} dz={:.4f} step={:.4f} lpf={:.2f} vmax={:.1f}) "
    "pitch(a={:.2f} dz={:.4f} step={:.4f} lpf={:.2f} vmax={:.1f}) "
    "spin(w={:.1f}..{:.1f} a_hi={:.2f} step_hi={:.4f} cw={:.2f})",
    yaw_alpha, yaw_deadzone_rad, yaw_max_step_rad, yaw_vel_lpf, yaw_max_vel, pitch_alpha,
    pitch_deadzone_rad, pitch_max_step_rad, pitch_vel_lpf, pitch_max_vel, spin_low_w, spin_high_w,
    yaw_alpha_high, yaw_max_step_high, high_speed_center_weight);

  auto plan_thread = std::thread([&]() {
    double sent_pitch = 0.0;
    double sent_pitch_vel = 0.0;
    double sent_yaw = 0.0;
    double sent_yaw_vel = 0.0;
    bool have_sent_pitch = false;
    bool have_sent_yaw = false;
    int last_aim_id = -1;
    ControlStrategy strategy;
    auto last_send = std::chrono::steady_clock::now();
    auto publish_idle = [&]() {
      strategy.reset();
      last_aim_id = -1;
      have_sent_yaw = false;
      sent_yaw_vel = 0.0;
      std::lock_guard<std::mutex> lock(plan_mutex);
      plan_snap = PlanSnapshot{};
    };
    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        auto item = target_queue.front();
        if (!item.target.has_value()) {
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          publish_idle();
          gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
          std::this_thread::sleep_for(10ms);
          continue;
        }

        const double age_s = tools::delta_time(std::chrono::steady_clock::now(), item.t);
        if (age_s > 0.12) {
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          publish_idle();
          std::this_thread::sleep_for(10ms);
          continue;
        }

        double delay = applied_delay_s.load();
        planner.set_delay_times(delay, delay);

        auto gs = gimbal.state();
        auto plan = planner.plan(item.target, gs.bullet_speed);

        CtrlInputs ctrl_in;
        ctrl_in.have_target = item.target.has_value();
        ctrl_in.plan_control = plan.control;
        ctrl_in.armor_count = item.target.has_value() ? 1 : 0;
        if (item.target.has_value()) {
          int visible = 0;
          for (const auto & xyza : item.target->armor_xyza_list()) {
            const double facing = std::abs(tools::limit_rad(
              xyza[3] - std::atan2(item.target->ekf_x()[2], item.target->ekf_x()[0])));
            if (facing < 1.2) ++visible;
          }
          ctrl_in.armor_count = std::max(1, visible);
          ctrl_in.yaw_rate = item.target->ekf_x()[7];
          ctrl_in.jumped = item.target->jumped;
        }
        ctrl_in.aim_id = plan.aim_id;
        ctrl_in.last_aim_id = last_aim_id;
        ctrl_in.yaw_err = tools::limit_rad(plan.target_yaw - gs.yaw);
        ctrl_in.pitch_err = plan.target_pitch - gs.pitch;
        const CtrlDecision decision = strategy.decide(ctrl_in);

        io::VisionToGimbal cmd{};
        cmd.head[0] = 'S';
        cmd.head[1] = 'P';
        bool fire = false;
        if (!plan.control || decision.policy == CtrlPolicy::Idle) {
          cmd.mode = SP_CMD_IDLE;
          planner.reset();
          have_sent_pitch = false;
          sent_pitch_vel = 0.0;
          have_sent_yaw = false;
        } else if (small_yaw_only) {
          cmd.mode = fire ? SP_CMD_SMALL_YAW_FIRE : SP_CMD_SMALL_YAW_ONLY;
        } else {
          cmd.mode = fire ? SP_CMD_CTRL_FIRE : SP_CMD_CTRL_NO_FIRE;
        }

        const auto send_now = std::chrono::steady_clock::now();
        double send_dt = tools::delta_time(send_now, last_send);
        if (send_dt < 0.004 || send_dt > 0.050) send_dt = 0.01;
        Eigen::Vector3d box_xyz = Eigen::Vector3d::Zero();
        bool have_box = false;
        if (item.target.has_value() && plan.aim_id >= 0) {
          for (const auto & obs : item.observations) {
            if (obs.first == plan.aim_id) {
              box_xyz = obs.second;
              have_box = true;
              break;
            }
          }
          if (!have_box) {
            const auto xyza_list = item.target->armor_xyza_list();
            if (plan.aim_id < static_cast<int>(xyza_list.size())) {
              box_xyz = xyza_list[plan.aim_id].head<3>();
              have_box = true;
            }
          }
        }

        double box_yaw = plan.target_yaw;
        double box_pitch = plan.target_pitch;
        if (have_box) {
          double bspd = gs.bullet_speed;
          if (bspd < 10.0 || bspd > 25.0) bspd = 22.0;
          const double horiz = box_xyz.head<2>().norm();
          tools::Trajectory bullet_traj(bspd, horiz, box_xyz.z());
          if (!bullet_traj.unsolvable) {
            box_yaw = tools::limit_rad(std::atan2(box_xyz.y(), box_xyz.x()) + yaw_offset);
            box_pitch = -bullet_traj.pitch - pitch_offset;
          }
        }

        // Variable-speed anti-gyro strategy:
        // Low |w| -> actively chase predicted plate (small yaw moves crisply).
        // High |w| -> smoothly blend onto predicted center impact point so bullets hit flat without sawtooth lag.
        double spin_blend = 0.0;
        double yaw_target = plan.target_yaw;
        double pitch_target = box_pitch;
        const char * regime_name = decision.name;
        if (decision.move_yaw && item.target.has_value()) {
          const double abs_w = std::abs(ctrl_in.yaw_rate);
          spin_blend = std::clamp((abs_w - spin_low_w) / (spin_high_w - spin_low_w), 0.0, 1.0);
          if (spin_blend > 0.0) {
            const auto ekf_x = item.target->ekf_x();
            double bspd = gs.bullet_speed;
            if (bspd < 10.0 || bspd > 25.0) bspd = 22.0;
            const double cx0 = ekf_x[0];
            const double cy0 = ekf_x[2];
            const double horiz_c = std::hypot(cx0, cy0);
            double t_fly = (horiz_c > 0.1) ? (horiz_c / bspd) : 0.0;
            tools::Trajectory c_traj(bspd, horiz_c, ekf_x[4]);
            if (!c_traj.unsolvable) t_fly = c_traj.fly_time;
            const double t_lead = t_fly + delay;
            const double pred_cx = cx0 + ekf_x[1] * t_lead;
            const double pred_cy = cy0 + ekf_x[3] * t_lead;
            const double center_yaw = tools::limit_rad(std::atan2(pred_cy, pred_cx) + yaw_offset);
            const double cw = spin_blend * high_speed_center_weight;
            yaw_target =
              tools::limit_rad(plan.target_yaw + cw * tools::limit_rad(center_yaw - plan.target_yaw));
            pitch_target = box_pitch + spin_blend * (plan.target_pitch - box_pitch);
          }
          if (spin_blend < 0.15) regime_name = "FOLLOW_LOW";
          else if (spin_blend > 0.85) regime_name = "CENTER_HIGH";
          else regime_name = "SPIN_BLEND";
        }
        const double eff_yaw_alpha = yaw_alpha + spin_blend * (yaw_alpha_high - yaw_alpha);
        const double eff_yaw_step =
          yaw_max_step_rad + spin_blend * (yaw_max_step_high - yaw_max_step_rad);

        double yaw_cmd = yaw_target;
        double yaw_vel = 0.0;
        double yaw_acc = 0.0;
        if (decision.move_yaw && have_sent_yaw) {
          const double dt_safe = std::max(send_dt, 0.005);
          const double prev_yaw = sent_yaw;
          const double err = tools::limit_rad(yaw_target - prev_yaw);
          if (std::abs(err) < yaw_deadzone_rad) {
            yaw_cmd = prev_yaw;
            yaw_vel = 0.0;
          } else {
            const double step = std::clamp(err * eff_yaw_alpha, -eff_yaw_step, eff_yaw_step);
            yaw_cmd = tools::limit_rad(prev_yaw + step);
            yaw_vel = std::clamp(
              (1.0 - yaw_vel_lpf) * sent_yaw_vel + yaw_vel_lpf * (step / dt_safe), -yaw_max_vel,
              yaw_max_vel);
          }
        }
        sent_yaw = yaw_cmd;
        sent_yaw_vel = yaw_vel;
        have_sent_yaw = plan.control;
        last_aim_id = plan.aim_id;
        cmd.yaw = static_cast<float>(yaw_cmd);
        cmd.yaw_vel = static_cast<float>(yaw_vel);
        cmd.yaw_acc = static_cast<float>(yaw_acc);
        double pitch_cmd = pitch_target;
        double pitch_vel = 0.0;
        double pitch_acc = 0.0;  // Disable noisy 2nd-order diff feedforward to stop pitch overshoot & big-yaw shake
        if (have_sent_pitch) {
          const double dt_safe = std::max(send_dt, 0.005);
          const double err = pitch_target - sent_pitch;
          if (std::abs(err) < pitch_deadzone_rad) {
            pitch_cmd = sent_pitch;
            pitch_vel = 0.0;
          } else {
            const double step =
              std::clamp(err * pitch_alpha, -pitch_max_step_rad, pitch_max_step_rad);
            pitch_cmd = sent_pitch + step;
            pitch_vel = std::clamp(
              (1.0 - pitch_vel_lpf) * sent_pitch_vel + pitch_vel_lpf * (step / dt_safe),
              -pitch_max_vel, pitch_max_vel);
          }
        }
        sent_pitch = pitch_cmd;
        sent_pitch_vel = pitch_vel;
        have_sent_pitch = plan.control;
        last_send = send_now;
        cmd.pitch = static_cast<float>(pitch_cmd);
        cmd.pitch_vel = static_cast<float>(pitch_vel);
        cmd.pitch_acc = static_cast<float>(pitch_acc);
        gimbal.send(cmd);

        PlanSnapshot next;
        next.seq = item.seq;
        next.tx_mode = cmd.mode;
        next.cmd_yaw = static_cast<float>(yaw_cmd);
        next.cmd_pitch = static_cast<float>(pitch_cmd);
        next.ctrl_name = regime_name;
        next.cmd_pitch_vel = static_cast<float>(pitch_vel);
        next.cmd_pitch_acc = static_cast<float>(pitch_acc);
        next.ref_yaw = static_cast<float>(box_yaw);
        next.ref_pitch = static_cast<float>(box_pitch);
        next.plan_id = plan.aim_id;
        next.send_dt = send_dt;
        next.yaw_err = tools::limit_rad(box_yaw - gs.yaw);
        {
          std::lock_guard<std::mutex> lock(plan_mutex);
          plan_snap = std::move(next);
        }

        last_e2e_ms.store(tools::delta_time(std::chrono::steady_clock::now(), item.t) * 1e3);
        std::this_thread::sleep_for(10ms);
      } else {
        planner.reset();
        have_sent_pitch = false;
        sent_pitch_vel = 0.0;
        publish_idle();
        std::this_thread::sleep_for(20ms);
      }
    }
  });

  double fps = 0.0;
  double smooth_e2e_ms = 0.0;
  std::atomic<double> last_draw_ms_atomic{0.0};

  auto capture_thread = std::thread([&]() {
    while (!quit && !exiter.exit()) {
      const auto capture_start = std::chrono::steady_clock::now();
      cv::Mat img;
      std::chrono::steady_clock::time_point t;
      camera.read(img, t);
      if (img.empty()) continue;
      CapturedFrame frame;
      frame.img = img;
      frame.t = t;
      frame.capture_ms = tools::delta_time(std::chrono::steady_clock::now(), capture_start) * 1e3;
      last_image_ns.store(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
      capture_queue.push(std::move(frame));
    }
    capture_queue.push(CapturedFrame{});
  });

  auto detect_thread = std::thread([&]() {
    while (!quit && !exiter.exit()) {
      CapturedFrame frame = capture_queue.pop();
      if (frame.img.empty()) break;
      const auto detect_start = std::chrono::steady_clock::now();
      DetectedFrame detected;
      detected.img = std::move(frame.img);
      detected.t = frame.t;
      detected.capture_ms = frame.capture_ms;
      if (use_lightbar_only) {
        detected.armors = detect_lightbar_pairs(
          detected.img, morph_kernel, enemy_color, lb_threshold, lb_min_len, lb_max_ar, lb_max_sr,
          lb_max_ad, lb_max_re, detected.lightbars, detected.rejects);
        if (classifier) {
          const cv::Point2f dst_pts[4] = {{0.f, 0.f}, {31.f, 0.f}, {31.f, 31.f}, {0.f, 31.f}};
          for (auto & armor : detected.armors) {
            // 4-point perspective warp to upright 32x32 patch (matches tiny_resnet training layout)
            // Extend vertically along each lightbar axis, trim slightly inward to reduce LED bloom
            auto l2r = armor.right.center - armor.left.center;
            auto trim = l2r * 0.08f;
            cv::Point2f src_pts[4] = {
              armor.left.center - armor.left.top2bottom * 1.1f + trim,
              armor.right.center - armor.right.top2bottom * 1.1f - trim,
              armor.right.center + armor.right.top2bottom * 1.1f - trim,
              armor.left.center + armor.left.top2bottom * 1.1f + trim,
            };
            cv::Mat M = cv::getPerspectiveTransform(src_pts, dst_pts);
            cv::Mat warp;
            cv::warpPerspective(detected.img, warp, M, cv::Size(32, 32));
            armor.pattern = warp;
            classifier->classify(armor);
          }
          if (detected.armors.size() > 2) {
            detected.armors.sort([](const auto_aim::Armor & a, const auto_aim::Armor & b) {
              const bool a_ok = (a.name != auto_aim::ArmorName::not_armor);
              const bool b_ok = (b.name != auto_aim::ArmorName::not_armor);
              if (a_ok != b_ok) return a_ok;
              return a.confidence > b.confidence;
            });
            while (detected.armors.size() > 2) detected.armors.pop_back();
          }
        }
      } else {
        detected.armors = yolo->detect(detected.img);
      }
      detected.detect_ms = tools::delta_time(std::chrono::steady_clock::now(), detect_start) * 1e3;
      detect_queue.push(std::move(detected));
    }
    detect_queue.push(DetectedFrame{});
  });

  std::thread draw_thread;
  if (enable_debug_view) {
    draw_thread = std::thread([&]() {
      auto_aim::Solver draw_solver(config_path);
      uint64_t drawn_seq = 0;
      while (!quit && !exiter.exit()) {
        ViewSnapshot snap;
        {
          std::unique_lock<std::mutex> lock(view_mutex);
          view_cv.wait_for(lock, 20ms, [&] { return quit.load() || view_seq != drawn_seq; });
          if (quit || exiter.exit()) break;
          if (!view_ready || view_seq == drawn_seq) continue;
          snap = latest_view;
          drawn_seq = view_seq;
        }
        const auto draw_start = std::chrono::steady_clock::now();
        draw_debug_view(snap, draw_solver, gimbal.str(snap.mode));
        last_draw_ms_atomic.store(
          tools::delta_time(std::chrono::steady_clock::now(), draw_start) * 1e3);
        if (cv::waitKey(1) == 'q') {
          quit = true;
          view_cv.notify_all();
          break;
        }
      }
    });
  }

  auto last_loop = std::chrono::steady_clock::now();
  auto last_log = last_loop;
  uint64_t frame_seq = 0;

  while (!quit && !exiter.exit()) {
    DetectedFrame detected = detect_queue.pop();
    if (detected.img.empty()) break;
    const auto track_start = std::chrono::steady_clock::now();

    mode = gimbal.mode();
    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    const auto pose_start = std::chrono::steady_clock::now();
    auto q = gimbal.latest_q();
    auto gs = gimbal.state();
    detected.pose_ms = tools::delta_time(std::chrono::steady_clock::now(), pose_start) * 1e3;
    const auto after_pose = std::chrono::steady_clock::now();
    if (recorder) recorder->record(detected.img, q, detected.t);

    std::list<auto_aim::Target> targets;
    ++frame_seq;
    {
      std::lock_guard<std::mutex> lock(solver_mutex);
      solver.set_R_gimbal2world(q);
      if (mode.load() == io::GimbalMode::AUTO_AIM) {
        targets = tracker.track(detected.armors, detected.t);
      }
    }

    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      TimedTarget item;
      item.t = detected.t;
      item.seq = frame_seq;
      if (!targets.empty()) item.target = targets.front();
      for (const auto & armor : detected.armors) {
        if (armor.id >= 0) item.observations.emplace_back(armor.id, armor.xyz_in_world);
      }
      target_queue.push(item);
    } else {
      target_queue.clear();
      target_queue.push(TimedTarget{});
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }
    const auto after_track = std::chrono::steady_clock::now();

    double px_err = -1.0;
    double px_dx = 0.0;
    double px_dy = 0.0;
    int obs_id = targets.empty() ? -1 : targets.front().last_id;
    if (!targets.empty() && !detected.armors.empty() && obs_id >= 0) {
      auto xyza_list = targets.front().armor_xyza_list();
      if (obs_id < static_cast<int>(xyza_list.size())) {
        const auto & xyza = xyza_list[obs_id];
        std::vector<cv::Point2f> pts;
        {
          std::lock_guard<std::mutex> lock(solver_mutex);
          pts = solver.reproject_armor(
            xyza.head<3>(), xyza[3], targets.front().armor_type, targets.front().name);
        }
        if (pts.size() == 4) {
          cv::Point2f model_c(0.f, 0.f);
          for (const auto & p : pts) model_c += p;
          model_c *= 0.25f;
          const auto_aim::Armor * matched = nullptr;
          for (const auto & armor : detected.armors) {
            if (armor.id == obs_id) {
              matched = &armor;
              break;
            }
          }
          if (matched != nullptr) {
            px_dx = model_c.x - matched->center.x;
            px_dy = model_c.y - matched->center.y;
            px_err = cv::norm(matched->center - model_c);
          }
        }
      }
    }

    double e2e_ms = last_e2e_ms.load();
    if (e2e_ms > 0.0) smooth_e2e_ms = (smooth_e2e_ms == 0.0) ? e2e_ms : 0.9 * smooth_e2e_ms + 0.1 * e2e_ms;

    double delay_s = 0.0;
    if (yaml_low_delay > 0.0 || yaml_high_delay > 0.0) {
      delay_s = std::max(yaml_low_delay, yaml_high_delay);
    } else if (enable_auto_delay) {
      delay_s = auto_delay_margin;
      if (smooth_e2e_ms > 0.0) delay_s = std::clamp(smooth_e2e_ms / 1e3 * 0.35 + auto_delay_margin, 0.015, 0.080);
    }
    applied_delay_s.store(delay_s);

    auto loop_now = std::chrono::steady_clock::now();
    double loop_dt = tools::delta_time(loop_now, last_loop);
    last_loop = loop_now;
    if (loop_dt > 0.0) {
      double inst_fps = 1.0 / loop_dt;
      fps = (fps == 0.0) ? inst_fps : 0.9 * fps + 0.1 * inst_fps;
    }

    TimingStats timing;
    timing.capture_ms = detected.capture_ms;
    timing.pose_ms = detected.pose_ms;
    timing.detect_ms = detected.detect_ms;
    timing.track_ms = tools::delta_time(after_track, after_pose) * 1e3;
    timing.ctrl_ms = tools::delta_time(after_track, track_start) * 1e3;
    timing.draw_ms = last_draw_ms_atomic.load();
    timing.e2e_ms = e2e_ms;
    timing.delay_s = delay_s;

    static auto last_draw_ts = std::chrono::steady_clock::now();
    const bool do_draw = enable_debug_view && (tools::delta_time(std::chrono::steady_clock::now(), last_draw_ts) >= 0.033);
    if (do_draw) {
      last_draw_ts = std::chrono::steady_clock::now();
      ViewSnapshot snap;
      snap.img = detected.img;
      snap.lightbars = detected.lightbars;
      snap.armors = detected.armors;
      snap.targets = targets;
      snap.q = q;
      snap.gs = gs;
      snap.mode = mode.load();
      snap.fps = fps;
      snap.timing = timing;
      snap.rejects = detected.rejects;
      snap.use_lightbar_only = use_lightbar_only;
      PlanSnapshot plan_copy;
      {
        std::lock_guard<std::mutex> lock(plan_mutex);
        plan_copy = plan_snap;
      }
      snap.tx_mode = plan_copy.tx_mode;
      snap.cmd_yaw = plan_copy.cmd_yaw;
      snap.cmd_pitch = plan_copy.cmd_pitch;
      snap.ref_yaw = plan_copy.ref_yaw;
      snap.ref_pitch = plan_copy.ref_pitch;
      snap.obs_id = obs_id;
      snap.plan_id = plan_copy.plan_id;
      snap.yaw_err = plan_copy.yaw_err;
      snap.ctrl_name = plan_copy.ctrl_name;
      snap.px_dx = px_dx;
      snap.px_dy = px_dy;
      snap.seq = frame_seq;
      snap.plan_seq = plan_copy.seq;
      snap.pred_xyza = plan_copy.pred_xyza;
      snap.build_id = kBuildId;
      snap.runtime_ok = runtime_ok;
      {
        std::lock_guard<std::mutex> lock(view_mutex);
        latest_view = std::move(snap);
        view_ready = true;
        ++view_seq;
      }
      view_cv.notify_one();
    }

    if (enable_timing_log && tools::delta_time(loop_now, last_log) >= 1.0) {
      tools::logger()->info(
        "[timing] fps={:.1f} cap={:.1f} pose={:.1f} det={:.1f} trk={:.1f} ctrl={:.1f} draw={:.1f} "
        "e2e={:.1f}ms delay={:.0f}ms LB={} Armors={} Tgt={} px_err={:.1f} dx={:.1f} dy={:.1f} "
        "out={} reject(a/m/r/s/e/y/d/o/n)={}/{}/{}/{}/{}/{}/{}/{}/{} build={} async=1",
        fps, timing.capture_ms, timing.pose_ms, timing.detect_ms, timing.track_ms, timing.ctrl_ms,
        timing.draw_ms, timing.e2e_ms, delay_s * 1e3, detected.lightbars.size(), detected.armors.size(),
        targets.size(), px_err, px_dx, px_dy, tracker.take_outlier_rejects(), detected.rejects.angle,
        detected.rejects.middle, detected.rejects.ratio, detected.rejects.side, detected.rejects.rect,
        detected.rejects.ydiff, detected.rejects.dup, detected.rejects.overlap, detected.rejects.span,
        kBuildId);
      last_log = loop_now;
    }
  }

  quit = true;
  view_cv.notify_all();
  capture_queue.push(CapturedFrame{});
  detect_queue.push(DetectedFrame{});
  if (capture_thread.joinable()) capture_thread.join();
  if (detect_thread.joinable()) detect_thread.join();
  if (draw_thread.joinable()) draw_thread.join();
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  return 0;
}
