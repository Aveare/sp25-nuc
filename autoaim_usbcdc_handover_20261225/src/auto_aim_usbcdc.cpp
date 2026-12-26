#include <fmt/core.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <list>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/sp_usbcdc_protocol.h"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/usbcdc.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

struct PairRejectStats
{
  int angle = 0;
  int middle = 0;
  int ratio = 0;
  int side = 0;
  int rect = 0;
  int ydiff = 0;
  int dup = 0;
};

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
  double fps = 0;
  double px_dx = 0;
  double px_dy = 0;
  TimingStats timing;
  PairRejectStats rejects;
  bool use_lightbar_only = true;
  uint64_t seq = 0;
};

static auto_aim::Color get_lb_color(const cv::Mat & bgr_img, const std::vector<cv::Point> & contour)
{
  int red_sum = 0, blue_sum = 0;
  for (const auto & p : contour) {
    const auto & pix = bgr_img.at<cv::Vec3b>(p);
    blue_sum += pix[0];
    red_sum += pix[2];
  }
  return blue_sum > red_sum ? auto_aim::Color::blue : auto_aim::Color::red;
}

static bool try_make_armor(
  const auto_aim::Lightbar & left, const auto_aim::Lightbar & right, double max_ar, double max_sr,
  double max_ang_diff, double max_re, PairRejectStats & stats, auto_aim::Armor & armor,
  double & score)
{
  double angle_diff = std::abs(left.angle - right.angle);
  if (angle_diff >= max_ang_diff) {
    stats.angle++;
    return false;
  }

  armor = auto_aim::Armor(left, right);
  if (armor.ratio <= 0.45 || armor.ratio >= max_ar) {
    stats.ratio++;
    return false;
  }
  if (armor.side_ratio >= max_sr) {
    stats.side++;
    return false;
  }
  if (armor.rectangular_error >= max_re) {
    stats.rect++;
    return false;
  }

  score = armor.rectangular_error * 4.0 + angle_diff * 4.0 + std::abs(armor.side_ratio - 1.0) * 2.0 +
          std::abs(armor.ratio - 2.3) * 0.4;
  return true;
}

static std::list<auto_aim::Armor> detect_lightbar_pairs(
  const cv::Mat & img, const cv::Mat & morph_kernel, auto_aim::Color enemy_color, double threshold,
  double min_lb_len, double max_ar, double max_sr, double max_ang_diff_deg, double max_re_deg,
  std::vector<auto_aim::Lightbar> & out_lightbars, PairRejectStats & stats)
{
  out_lightbars.clear();
  stats = {};

  std::vector<cv::Mat> bgr_ch(3);
  cv::split(img, bgr_ch);
  cv::Mat gray_img, binary_img;
  cv::max(cv::max(bgr_ch[0], bgr_ch[1]), bgr_ch[2], gray_img);
  cv::threshold(gray_img, binary_img, threshold, 255, cv::THRESH_BINARY);
  cv::morphologyEx(binary_img, binary_img, cv::MORPH_OPEN, morph_kernel);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  const double max_angle_error = 45.0 * CV_PI / 180.0;
  const double max_angle_diff = max_ang_diff_deg * CV_PI / 180.0;
  const double max_re = max_re_deg * CV_PI / 180.0;

  std::size_t lb_id = 0;
  for (const auto & contour : contours) {
    auto lb = auto_aim::Lightbar(cv::minAreaRect(contour), lb_id);
    if (lb.angle_error >= max_angle_error) continue;
    if (lb.ratio <= 1.5 || lb.ratio >= 20.0) continue;
    if (lb.length <= min_lb_len) continue;
    lb.color = get_lb_color(img, contour);
    if (lb.color != enemy_color) continue;
    out_lightbars.emplace_back(lb);
    ++lb_id;
  }

  std::sort(out_lightbars.begin(), out_lightbars.end(), [](const auto & a, const auto & b) {
    return a.length > b.length;
  });
  std::vector<auto_aim::Lightbar> deduped;
  for (const auto & lb : out_lightbars) {
    bool duplicated = false;
    for (const auto & kept : deduped) {
      double dist = cv::norm(lb.center - kept.center);
      if (dist < 0.45 * std::max(lb.length, kept.length) && std::abs(lb.center.x - kept.center.x) < 18.0) {
        duplicated = true;
        stats.dup++;
        break;
      }
    }
    if (!duplicated) deduped.push_back(lb);
  }
  std::vector<auto_aim::Lightbar> filtered;
  for (const auto & lb : deduped) {
    bool fragment = false;
    for (const auto & other : deduped) {
      if (other.length <= lb.length) continue;
      if (
        lb.length < 0.55 * other.length && std::abs(lb.center.x - other.center.x) < 28.0 &&
        std::abs(lb.center.y - other.center.y) < other.length) {
        fragment = true;
        stats.dup++;
        break;
      }
    }
    if (!fragment) filtered.push_back(lb);
  }
  out_lightbars.swap(filtered);
  for (std::size_t i = 0; i < out_lightbars.size(); ++i) out_lightbars[i].id = i;

  std::sort(out_lightbars.begin(), out_lightbars.end(), [](const auto & a, const auto & b) {
    return a.center.x < b.center.x;
  });

  struct Candidate
  {
    std::size_t l, r;
    double score;
    auto_aim::Armor armor;
  };
  std::vector<Candidate> cands;

  auto consider_pair = [&](std::size_t i, std::size_t j, bool check_middle) {
    const auto & left = out_lightbars[i];
    const auto & right = out_lightbars[j];
    double avg_len = 0.5 * (left.length + right.length);
    if (std::abs(left.center.y - right.center.y) > 0.90 * avg_len) {
      stats.ydiff++;
      return;
    }
    if (check_middle) {
      for (std::size_t k = i + 1; k < j; ++k) {
        double y_min = std::min(left.center.y, right.center.y) - 0.6 * avg_len;
        double y_max = std::max(left.center.y, right.center.y) + 0.6 * avg_len;
        if (out_lightbars[k].center.y >= y_min && out_lightbars[k].center.y <= y_max &&
            out_lightbars[k].length >= 0.60 * avg_len) {
          stats.middle++;
          return;
        }
      }
    }
    auto_aim::Armor armor(left, right);
    double score = 0;
    if (!try_make_armor(left, right, max_ar, max_sr, max_angle_diff, max_re, stats, armor, score))
      return;
    score += std::abs(left.center.y - right.center.y) * 0.05;
    cands.push_back({i, j, score, armor});
  };

  // Prefer adjacent lightbars first so two visible plates are less likely to steal each other's bars.
  for (std::size_t i = 0; i + 1 < out_lightbars.size(); ++i) consider_pair(i, i + 1, false);
  for (std::size_t i = 0; i < out_lightbars.size(); ++i) {
    for (std::size_t j = i + 2; j < out_lightbars.size(); ++j) consider_pair(i, j, true);
  }

  std::sort(cands.begin(), cands.end(), [](const Candidate & a, const Candidate & b) {
    return a.score < b.score;
  });

  std::vector<bool> used(out_lightbars.size(), false);
  std::list<auto_aim::Armor> armors;
  for (auto & c : cands) {
    if (used[c.l] || used[c.r]) continue;
    used[c.l] = used[c.r] = true;
    auto & a = c.armor;
    a.type = auto_aim::ArmorType::small;
    a.name = auto_aim::ArmorName::three;
    a.priority = auto_aim::ArmorPriority::first;
    a.confidence = 1.0;
    a.center_norm = cv::Point2f(a.center.x / img.cols, a.center.y / img.rows);
    armors.emplace_back(std::move(a));
  }
  return armors;
}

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
    auto label = snap.use_lightbar_only
                   ? fmt::format("{} pair", auto_aim::COLORS[armor.color])
                   : fmt::format(
                       "{} {} {:.2f}", auto_aim::COLORS[armor.color],
                       auto_aim::ARMOR_NAMES[armor.name], armor.confidence);
    tools::draw_text(
      show, label, cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10),
      cv::Scalar(0, 255, 0), 0.6, 2);
  }

  auto line1 = fmt::format(
    "FPS: {:.1f} | {} | LB:{} Armors:{} Tgt:{} | {} | fire=LOCKED", snap.fps, mode_str,
    snap.lightbars.size(), snap.armors.size(), snap.targets.size(),
    snap.use_lightbar_only ? "LIGHTBAR_1TO1" : "YOLO");
  auto line2 = fmt::format(
    "RX yaw={:.3f} pitch={:.3f} bspd={:.1f} | TX mode={} yaw={:.3f} pitch={:.3f}", snap.gs.yaw,
    snap.gs.pitch, snap.gs.bullet_speed, snap.tx_mode, snap.cmd_yaw, snap.cmd_pitch);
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
      "EKF r={:.3f}m l={:.3f}m h={:.3f}m z={:.3f}m w={:.2f}rad/s | last_id={} dx={:.1f} dy={:.1f}",
      ekf_x[8], ekf_x[9], ekf_x[10], ekf_x[4], ekf_x[7], tgt.last_id, snap.px_dx, snap.px_dy);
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
      cv::Scalar box_color = (static_cast<int>(idx) == tgt.last_id) ? cv::Scalar(0, 255, 255)
                                                                   : cv::Scalar(255, 200, 0);
      cv::polylines(show, pts, true, box_color, 2);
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

  tools::Exiter exiter;
  tools::Plotter plotter;
  std::unique_ptr<tools::Recorder> recorder;
  if (enable_record) recorder = std::make_unique<tools::Recorder>();

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  std::unique_ptr<auto_aim::YOLO> yolo;
  if (!use_lightbar_only) yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  cv::Mat morph_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  std::atomic<bool> quit = false;
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};
  std::atomic<uint8_t> last_tx_mode{SP_CMD_IDLE};
  std::atomic<float> last_cmd_yaw{0.0f};
  std::atomic<float> last_cmd_pitch{0.0f};
  std::atomic<double> applied_delay_s{0.0};
  std::atomic<double> last_e2e_ms{0.0};
  std::atomic<int64_t> last_image_ns{0};

  double last_draw_ms = 0.0;

  tools::logger()->info(
    "[USB-CDC] small_yaw_only={} use_lightbar_only={} debug_view={} auto_delay={} enemy={} "
    "(thr={:.0f}, minL={:.0f}, ar<{:.1f}, sr<{:.2f}, ad<{:.0f}, re<{:.0f})",
    small_yaw_only, use_lightbar_only, enable_debug_view, enable_auto_delay, enemy_str, lb_threshold,
    lb_min_len, lb_max_ar, lb_max_sr, lb_max_ad, lb_max_re);

  auto plan_thread = std::thread([&]() {
    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        double delay = applied_delay_s.load();
        planner.set_delay_times(delay, delay);

        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = planner.plan(target, gs.bullet_speed);

        io::VisionToGimbal cmd{};
        cmd.head[0] = 'S';
        cmd.head[1] = 'P';
        bool fire = false;
        if (!plan.control) {
          cmd.mode = SP_CMD_IDLE;
        } else if (small_yaw_only) {
          cmd.mode = fire ? SP_CMD_SMALL_YAW_FIRE : SP_CMD_SMALL_YAW_ONLY;
        } else {
          cmd.mode = fire ? SP_CMD_CTRL_FIRE : SP_CMD_CTRL_NO_FIRE;
        }
        cmd.yaw = plan.yaw;
        cmd.yaw_vel = plan.yaw_vel;
        cmd.yaw_acc = plan.yaw_acc;
        static double sent_pitch = 0.0;
        static bool have_sent_pitch = false;
        double pitch_cmd = plan.pitch;
        if (have_sent_pitch) {
          const double max_step = 0.035;
          pitch_cmd = sent_pitch + std::clamp(pitch_cmd - sent_pitch, -max_step, max_step);
        }
        sent_pitch = pitch_cmd;
        have_sent_pitch = true;
        cmd.pitch = static_cast<float>(pitch_cmd);
        cmd.pitch_vel = plan.pitch_vel;
        cmd.pitch_acc = plan.pitch_acc;
        gimbal.send(cmd);

        last_tx_mode.store(cmd.mode);
        last_cmd_yaw.store(plan.yaw);
        last_cmd_pitch.store(static_cast<float>(pitch_cmd));

        auto image_ns = last_image_ns.load();
        if (image_ns > 0) {
          auto image_tp = std::chrono::steady_clock::time_point(std::chrono::nanoseconds(image_ns));
          last_e2e_ms.store(tools::delta_time(std::chrono::steady_clock::now(), image_tp) * 1e3);
        }

        std::this_thread::sleep_for(10ms);
      } else {
        last_tx_mode.store(SP_CMD_IDLE);
        std::this_thread::sleep_for(200ms);
      }
    }
  });

  double fps = 0.0;
  double smooth_e2e_ms = 0.0;
  double last_px_err = -1.0;
  double last_px_dx = 0.0;
  double last_px_dy = 0.0;
  int frame_index = 0;
  auto last_loop = std::chrono::steady_clock::now();
  auto last_log = last_loop;

  while (!quit && !exiter.exit()) {
    auto loop_start = std::chrono::steady_clock::now();
    mode = gimbal.mode();
    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    camera.read(img, t);
    if (img.empty()) continue;
    auto after_capture = std::chrono::steady_clock::now();
    last_image_ns.store(
      std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());

    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    auto after_pose = std::chrono::steady_clock::now();
    if (recorder) recorder->record(img, q, t);
    solver.set_R_gimbal2world(q);

    std::vector<auto_aim::Lightbar> lightbars;
    std::list<auto_aim::Armor> armors;
    std::list<auto_aim::Target> targets;
    PairRejectStats rejects;

    if (use_lightbar_only) {
      armors = detect_lightbar_pairs(
        img, morph_kernel, enemy_color, lb_threshold, lb_min_len, lb_max_ar, lb_max_sr, lb_max_ad,
        lb_max_re, lightbars, rejects);
    } else {
      armors = yolo->detect(img);
    }
    auto after_detect = std::chrono::steady_clock::now();

    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      targets = tracker.track(armors, t);
      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);
    } else {
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }
    auto after_track = std::chrono::steady_clock::now();

    double px_err = last_px_err;
    double px_dx = last_px_dx;
    double px_dy = last_px_dy;
    frame_index++;
    if (frame_index % 5 == 0) {
      px_err = -1.0;
      px_dx = 0.0;
      px_dy = 0.0;
      if (!targets.empty() && !armors.empty()) {
        auto xyza_list = targets.front().armor_xyza_list();
        double sum = 0.0;
        double sum_dx = 0.0;
        double sum_dy = 0.0;
        int n = 0;
        for (const auto & armor : armors) {
          double best = 1e9;
          cv::Point2f best_c(0.f, 0.f);
          for (const auto & xyza : xyza_list) {
            auto pts = solver.reproject_armor(
              xyza.head<3>(), xyza[3], targets.front().armor_type, targets.front().name);
            if (pts.size() != 4) continue;
            cv::Point2f model_c(0.f, 0.f);
            for (const auto & p : pts) model_c += p;
            model_c *= 0.25f;
            double dist = cv::norm(armor.center - model_c);
            if (dist < best) {
              best = dist;
              best_c = model_c;
            }
          }
          if (best < 1e8) {
            sum += best;
            sum_dx += best_c.x - armor.center.x;
            sum_dy += best_c.y - armor.center.y;
            n++;
          }
        }
        if (n > 0) {
          px_err = sum / n;
          px_dx = sum_dx / n;
          px_dy = sum_dy / n;
        }
      }
      last_px_err = px_err;
      last_px_dx = px_dx;
      last_px_dy = px_dy;
    } else if (targets.empty() || armors.empty()) {
      px_err = -1.0;
      px_dx = 0.0;
      px_dy = 0.0;
      last_px_err = px_err;
      last_px_dx = px_dx;
      last_px_dy = px_dy;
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

    TimingStats timing;
    timing.capture_ms = tools::delta_time(after_capture, loop_start) * 1e3;
    timing.pose_ms = tools::delta_time(after_pose, after_capture) * 1e3;
    timing.detect_ms = tools::delta_time(after_detect, after_pose) * 1e3;
    timing.track_ms = tools::delta_time(after_track, after_detect) * 1e3;
    timing.ctrl_ms = tools::delta_time(after_track, loop_start) * 1e3;
    timing.draw_ms = last_draw_ms;
    timing.e2e_ms = e2e_ms;
    timing.delay_s = delay_s;

    if (enable_debug_view) {
      auto draw_start = std::chrono::steady_clock::now();
      ViewSnapshot snap;
      snap.img = img;
      snap.lightbars = lightbars;
      snap.armors = armors;
      snap.targets = targets;
      snap.q = q;
      snap.gs = gs;
      snap.mode = mode.load();
      snap.fps = fps;
      snap.timing = timing;
      snap.rejects = rejects;
      snap.use_lightbar_only = use_lightbar_only;
      snap.tx_mode = last_tx_mode.load();
      snap.cmd_yaw = last_cmd_yaw.load();
      snap.cmd_pitch = last_cmd_pitch.load();
      snap.px_dx = px_dx;
      snap.px_dy = px_dy;
      draw_debug_view(snap, solver, gimbal.str(snap.mode));
      last_draw_ms = tools::delta_time(std::chrono::steady_clock::now(), draw_start) * 1e3;
      if (cv::waitKey(1) == 'q') break;
    }

    loop_now = std::chrono::steady_clock::now();
    double loop_dt = tools::delta_time(loop_now, last_loop);
    last_loop = loop_now;
    if (loop_dt > 0.0) {
      double inst_fps = 1.0 / loop_dt;
      fps = (fps == 0.0) ? inst_fps : 0.9 * fps + 0.1 * inst_fps;
    }

    if (enable_timing_log && tools::delta_time(loop_now, last_log) >= 1.0) {
      tools::logger()->info(
        "[timing] fps={:.1f} cap={:.1f} pose={:.1f} det={:.1f} trk={:.1f} ctrl={:.1f} draw={:.1f} "
        "e2e={:.1f}ms delay={:.0f}ms LB={} Armors={} Tgt={} px_err={:.1f} dx={:.1f} dy={:.1f} "
        "out={} reject(a/m/r/s/e/y/d)={}/{}/{}/{}/{}/{}/{}",
        fps, timing.capture_ms, timing.pose_ms, timing.detect_ms, timing.track_ms, timing.ctrl_ms,
        last_draw_ms, timing.e2e_ms, delay_s * 1e3, lightbars.size(), armors.size(), targets.size(),
        px_err, px_dx, px_dy, tracker.take_outlier_rejects(), rejects.angle, rejects.middle,
        rejects.ratio, rejects.side, rejects.rect, rejects.ydiff, rejects.dup);
      last_log = loop_now;
    }
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  return 0;
}
