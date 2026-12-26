#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <list>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/sp_usbcdc_protocol.h"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/usbcdc.yaml | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = tools::load(config_path);
  bool small_yaw_only = yaml["small_yaw_only"].as<bool>(true);

  tools::Exiter exiter;

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::multithread::MultiThreadDetector detector(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit{false};
  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};

  std::atomic<uint8_t> last_tx_mode{SP_CMD_IDLE};
  std::atomic<float> last_cmd_yaw{0.0f};
  std::atomic<float> last_cmd_pitch{0.0f};

  // Limit in-flight async GPU requests to 2 (double-buffered, prevents 16-slot queue stall & jitter)
  constexpr int kMaxInflight = 2;
  std::atomic<int> inflight{0};
  std::mutex inflight_mtx;
  std::condition_variable inflight_cv;

  tools::logger()->info(
    "[ASYNC-MT] started! max_inflight={} recorder=OFF small_yaw_only={} (TX mode {} / {}), fire=LOCKED",
    kMaxInflight, small_yaw_only, small_yaw_only ? SP_CMD_SMALL_YAW_ONLY : SP_CMD_CTRL_NO_FIRE,
    small_yaw_only ? SP_CMD_SMALL_YAW_FIRE : SP_CMD_CTRL_FIRE);

  // Thread 1: Camera capture + backpressured async OpenVINO GPU push
  auto capture_thread = std::thread([&]() {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    while (!quit && !exiter.exit()) {
      {
        std::unique_lock<std::mutex> lk(inflight_mtx);
        inflight_cv.wait(lk, [&] { return quit || exiter.exit() || inflight.load() < kMaxInflight; });
        if (quit || exiter.exit()) break;
      }
      camera.read(img, t);
      if (img.empty()) continue;
      inflight.fetch_add(1);
      detector.push(img, t);
    }
    quit = true;
    inflight_cv.notify_all();
  });

  // Thread 2: 100 Hz MPC planner + USB-CDC sender
  auto plan_thread = std::thread([&]() {
    while (!quit && !exiter.exit()) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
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
        std::this_thread::sleep_for(50ms);
      }
    }
  });

  // Main thread: Async infer pop + pose sync + track + lightweight preview
  double fps = 0.0;
  auto last_loop = std::chrono::steady_clock::now();

  while (!quit && !exiter.exit()) {
    mode = gimbal.mode();
    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    auto [img, armors, t] = detector.debug_pop();
    {
      std::lock_guard<std::mutex> lk(inflight_mtx);
      inflight.fetch_sub(1);
    }
    inflight_cv.notify_one();

    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    solver.set_R_gimbal2world(q);

    std::list<auto_aim::Target> targets;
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

    // Draw on original coords, then downscale to 960x720 for smooth NoMachine display
    cv::Mat show = img.clone();
    for (const auto & armor : armors) {
      std::vector<cv::Point> pts;
      for (const auto & p : armor.points) pts.emplace_back(cv::Point(cvRound(p.x), cvRound(p.y)));
      cv::polylines(show, pts, true, cv::Scalar(0, 255, 0), 2);
      auto label = fmt::format(
        "{} {} {:.2f}", auto_aim::COLORS[armor.color], auto_aim::ARMOR_NAMES[armor.name],
        armor.confidence);
      tools::draw_text(
        show, label, cv::Point(cvRound(armor.points[0].x), cvRound(armor.points[0].y) - 10),
        cv::Scalar(0, 255, 0), 0.7, 2);
    }

    cv::Mat view;
    cv::resize(show, view, cv::Size(960, 720));

    auto mode_str = gimbal.str(mode.load());
    auto line1 = fmt::format(
      "FPS: {:.1f} | {} | Armors:{} Tgt:{} | ASYNC_MT(2) | {} | fire=LOCKED", fps, mode_str,
      armors.size(), targets.size(), small_yaw_only ? "SMALL_YAW" : "FULL");
    auto line2 = fmt::format(
      "RX yaw={:.3f} pitch={:.3f} bspd={:.1f} | TX mode={} yaw={:.3f} pitch={:.3f}", gs.yaw,
      gs.pitch, gs.bullet_speed, last_tx_mode.load(), last_cmd_yaw.load(), last_cmd_pitch.load());
    tools::draw_text(view, line1, cv::Point(10, 28), cv::Scalar(0, 255, 255), 0.62, 2);
    tools::draw_text(view, line2, cv::Point(10, 56), cv::Scalar(0, 255, 0), 0.58, 2);

    cv::imshow("sp25_mt_view", view);
    if (cv::waitKey(1) == 'q') break;
  }

  quit = true;
  inflight_cv.notify_all();
  if (capture_thread.joinable()) capture_thread.join();
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
