#include <fmt/core.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <list>
#include <opencv2/opencv.hpp>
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

static std::list<auto_aim::Armor> detect_lightbar_pairs(
  const cv::Mat & img, const cv::Mat & morph_kernel, auto_aim::Color enemy_color,
  double threshold, double min_lb_len, double max_ar, double max_sr, double max_ang_diff_deg,
  double max_re_deg, std::vector<auto_aim::Lightbar> & out_lightbars)
{
  out_lightbars.clear();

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
    return a.center.x < b.center.x;
  });

  struct Candidate
  {
    std::size_t l, r;
    double score;
    auto_aim::Armor armor;
  };
  std::vector<Candidate> cands;
  for (std::size_t i = 0; i < out_lightbars.size(); ++i) {
    for (std::size_t j = i + 1; j < out_lightbars.size(); ++j) {
      double angle_diff = std::abs(out_lightbars[i].angle - out_lightbars[j].angle);
      if (angle_diff >= max_angle_diff) continue;

      bool has_middle = false;
      for (std::size_t k = i + 1; k < j; ++k) {
        double y_min = std::min(out_lightbars[i].center.y, out_lightbars[j].center.y) - 60.0;
        double y_max = std::max(out_lightbars[i].center.y, out_lightbars[j].center.y) + 60.0;
        if (out_lightbars[k].center.y >= y_min && out_lightbars[k].center.y <= y_max) {
          has_middle = true;
          break;
        }
      }
      if (has_middle) continue;

      auto armor = auto_aim::Armor(out_lightbars[i], out_lightbars[j]);
      if (armor.ratio <= 1.0 || armor.ratio >= max_ar) continue;
      if (armor.side_ratio >= max_sr) continue;
      if (armor.rectangular_error >= max_re) continue;

      double score = armor.rectangular_error * 4.0 + angle_diff * 4.0 +
                     std::abs(armor.side_ratio - 1.0) * 2.0 +
                     std::abs(armor.ratio - 2.3) * 0.4;
      cands.push_back({i, j, score, armor});
    }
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
  std::string enemy_str = yaml["enemy_color"].as<std::string>("blue");
  auto enemy_color = (enemy_str == "red") ? auto_aim::Color::red : auto_aim::Color::blue;

  double lb_threshold = yaml["lightbar_threshold"].as<double>(210);
  double lb_min_len = yaml["lightbar_min_length"].as<double>(45);
  double lb_max_ar = yaml["lightbar_max_armor_ratio"].as<double>(2.8);
  double lb_max_sr = yaml["lightbar_max_side_ratio"].as<double>(1.25);
  double lb_max_ad = yaml["lightbar_max_angle_diff"].as<double>(12.0);
  double lb_max_re = yaml["lightbar_max_rect_err"].as<double>(18.0);

  tools::Exiter exiter;
  tools::Plotter plotter;
  std::unique_ptr<tools::Recorder> recorder;
  if (enable_record) {
    recorder = std::make_unique<tools::Recorder>();
  }

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  std::unique_ptr<auto_aim::YOLO> yolo;
  if (!use_lightbar_only) {
    yolo = std::make_unique<auto_aim::YOLO>(config_path, false);
  }
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  cv::Mat morph_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  std::atomic<bool> quit = false;
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};

  std::atomic<uint8_t> last_tx_mode{SP_CMD_IDLE};
  std::atomic<float> last_cmd_yaw{0.0f};
  std::atomic<float> last_cmd_pitch{0.0f};

  tools::logger()->info(
    "[USB-CDC] small_yaw_only={} use_lightbar_only={} enemy={} (thr={:.0f}, minL={:.0f}, ar<{:.1f}, sr<{:.2f}, ad<{:.0f})",
    small_yaw_only, use_lightbar_only, enemy_str, lb_threshold, lb_min_len, lb_max_ar, lb_max_sr,
    lb_max_ad);

  auto plan_thread = std::thread([&]() {
    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = planner.plan(target, gs.bullet_speed);

        io::VisionToGimbal cmd{};
        cmd.head[0] = 'S';
        cmd.head[1] = 'P';
        bool fire = false;  // Safety: keep fire locked off during initial small-yaw takeover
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
        cmd.pitch = plan.pitch;
        cmd.pitch_vel = plan.pitch_vel;
        cmd.pitch_acc = plan.pitch_acc;
        gimbal.send(cmd);

        last_tx_mode.store(cmd.mode);
        last_cmd_yaw.store(plan.yaw);
        last_cmd_pitch.store(plan.pitch);

        std::this_thread::sleep_for(10ms);
      } else {
        last_tx_mode.store(SP_CMD_IDLE);
        std::this_thread::sleep_for(200ms);
      }
    }
  });

  double fps = 0.0;
  auto last_loop = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    mode = gimbal.mode();

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    camera.read(img, t);
    if (img.empty()) continue;

    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    if (recorder) recorder->record(img, q, t);
    solver.set_R_gimbal2world(q);

    std::vector<auto_aim::Lightbar> lightbars;
    std::list<auto_aim::Armor> armors;
    std::list<auto_aim::Target> targets;

    if (use_lightbar_only) {
      armors = detect_lightbar_pairs(
        img, morph_kernel, enemy_color, lb_threshold, lb_min_len, lb_max_ar, lb_max_sr, lb_max_ad,
        lb_max_re, lightbars);
    } else {
      armors = yolo->detect(img);
    }

    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      targets = tracker.track(armors, t);
      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);
    } else {
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }

    auto loop_now = std::chrono::steady_clock::now();
    double loop_dt = std::chrono::duration<double>(loop_now - last_loop).count();
    last_loop = loop_now;
    if (loop_dt > 0.0) {
      double inst_fps = 1.0 / loop_dt;
      fps = (fps == 0.0) ? inst_fps : 0.9 * fps + 0.1 * inst_fps;
    }

    cv::Mat show = img.clone();
    for (const auto & lb : lightbars) {
      cv::Scalar c =
        (lb.color == auto_aim::Color::blue) ? cv::Scalar(255, 200, 0) : cv::Scalar(0, 100, 255);
      cv::line(show, lb.top, lb.bottom, c, 3);
      cv::circle(show, lb.center, 4, cv::Scalar(0, 255, 255), -1);
    }
    for (const auto & armor : armors) {
      std::vector<cv::Point> pts;
      for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
      auto label = use_lightbar_only
                     ? fmt::format("{} pair", auto_aim::COLORS[armor.color])
                     : fmt::format(
                         "{} {} {:.2f}", auto_aim::COLORS[armor.color],
                         auto_aim::ARMOR_NAMES[armor.name], armor.confidence);
      tools::draw_text(
        show, label, cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10),
        cv::Scalar(0, 255, 0), 0.6, 2);
    }

    auto mode_str = gimbal.str(mode.load());
    auto line1 = fmt::format(
      "FPS: {:.1f} | {} | LB:{} Armors:{} Tgt:{} | {} | fire=LOCKED", fps, mode_str,
      lightbars.size(), armors.size(), targets.size(),
      use_lightbar_only ? "LIGHTBAR_1TO1" : "YOLO");
    auto line2 = fmt::format(
      "RX yaw={:.3f} pitch={:.3f} bspd={:.1f} | TX mode={} yaw={:.3f} pitch={:.3f}", gs.yaw,
      gs.pitch, gs.bullet_speed, last_tx_mode.load(), last_cmd_yaw.load(), last_cmd_pitch.load());
    tools::draw_text(show, line1, cv::Point(10, 30), cv::Scalar(0, 255, 255), 0.68, 2);
    tools::draw_text(show, line2, cv::Point(10, 62), cv::Scalar(0, 255, 0), 0.65, 2);

    // Draw 4-armor whole-vehicle EKF model projection
    if (!targets.empty()) {
      const auto & tgt = targets.front();
      auto ekf_x = tgt.ekf_x();
      auto line3 = fmt::format(
        "EKF r={:.3f}m l={:.3f}m h={:.3f}m w={:.2f}rad/s | last_id={}",
        ekf_x[8], ekf_x[9], ekf_x[10], ekf_x[7], tgt.last_id);
      tools::draw_text(show, line3, cv::Point(10, 94), cv::Scalar(255, 255, 0), 0.65, 2);

      // Project rotation center
      std::vector<cv::Point3f> center_w{{
        static_cast<float>(ekf_x[0]),
        static_cast<float>(ekf_x[2]),
        static_cast<float>(ekf_x[4])}};
      auto center_px = solver.world2pixel(center_w);
      if (!center_px.empty() && center_px[0].x >= 0 && center_px[0].x < show.cols &&
          center_px[0].y >= 0 && center_px[0].y < show.rows) {
        cv::drawMarker(
          show, center_px[0], cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 20, 2);
        tools::draw_text(
          show, "C", cv::Point(cvRound(center_px[0].x) + 8, cvRound(center_px[0].y) - 8),
          cv::Scalar(255, 0, 255), 0.6, 2);
      }

      // Project all modeled armor plates (0..3)
      auto xyza_list = tgt.armor_xyza_list();
      for (std::size_t idx = 0; idx < xyza_list.size(); ++idx) {
        const auto & xyza = xyza_list[idx];
        auto pts_f = solver.reproject_armor(
          xyza.head<3>(), xyza[3], tgt.armor_type, tgt.name);
        if (pts_f.size() != 4) continue;
        std::vector<cv::Point> pts;
        bool in_view = false;
        for (const auto & p : pts_f) {
          pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
          if (p.x >= -200 && p.x < show.cols + 200 && p.y >= -200 && p.y < show.rows + 200)
            in_view = true;
        }
        if (!in_view) continue;
        cv::Scalar box_color = (static_cast<int>(idx) == tgt.last_id)
                                 ? cv::Scalar(0, 255, 255)   // active matched plate: yellow
                                 : cv::Scalar(255, 200, 0);  // other modeled plates: cyan
        cv::polylines(show, pts, true, box_color, 2);
        tools::draw_text(
          show, fmt::format("#{}", idx),
          cv::Point(pts[0].x, std::max(20, pts[0].y - 6)), box_color, 0.6, 2);
      }
    }

    // Project gun barrel reticle (along current RX yaw/pitch) and predicted aim point (along TX yaw/pitch)
    double proj_dist = 2.0;
    if (!targets.empty()) {
      auto ekf_x = targets.front().ekf_x();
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
      // Current gun-barrel direction (white crosshair)
      std::vector<cv::Point3f> bore_w{yaw_pitch_to_world(gs.yaw, gs.pitch, proj_dist)};
      auto bore_px = solver.world2pixel(bore_w);
      if (!bore_px.empty() && bore_px[0].x >= 0 && bore_px[0].x < show.cols &&
          bore_px[0].y >= 0 && bore_px[0].y < show.rows) {
        cv::drawMarker(
          show, bore_px[0], cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 36, 2);
        cv::circle(show, bore_px[0], 6, cv::Scalar(255, 255, 255), 1);
        tools::draw_text(
          show, "GUN", cv::Point(cvRound(bore_px[0].x) + 12, cvRound(bore_px[0].y) + 18),
          cv::Scalar(255, 255, 255), 0.55, 2);
      }

      // Commanded auto-aim direction (bright red ring + dot)
      if (last_tx_mode.load() != SP_CMD_IDLE) {
        std::vector<cv::Point3f> aim_w{
          yaw_pitch_to_world(last_cmd_yaw.load(), last_cmd_pitch.load(), proj_dist)};
        auto aim_px = solver.world2pixel(aim_w);
        if (!aim_px.empty() && aim_px[0].x >= 0 && aim_px[0].x < show.cols &&
            aim_px[0].y >= 0 && aim_px[0].y < show.rows) {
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
    if (cv::waitKey(1) == 'q') break;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
