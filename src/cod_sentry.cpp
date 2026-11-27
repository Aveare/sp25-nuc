#include <chrono>
#include <cmath>
#include <memory>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <thread>

#include "io/camera.hpp"
#include "io/ros2/cod_bridge.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);

  rclcpp::init(argc, argv);
  auto bridge = std::make_shared<io::CodBridge>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  std::thread spin_thread([&executor]() { executor.spin(); });

  int result = 0;
  try {
    tools::Exiter exiter;
    io::Camera camera(config_path);
    auto_aim::YOLO yolo(config_path, false);
    auto_aim::Solver solver(config_path);
    auto_aim::Tracker tracker(config_path, solver);
    auto_aim::Aimer aimer(config_path);
    auto_aim::Shooter shooter(config_path);
    omniperception::Decider decider(config_path);

    if (!bridge->wait_for_pose(5s)) {
      throw std::runtime_error("Timed out waiting for COD /autoaim/pose");
    }

    cv::Mat image;
    std::chrono::steady_clock::time_point image_time;
    auto last_pose_warning = std::chrono::steady_clock::now() - 2s;
    while (rclcpp::ok() && !exiter.exit()) {
      camera.read(image, image_time);
      if (!bridge->pose_fresh()) {
        bridge->send_no_target();
        const auto now = std::chrono::steady_clock::now();
        if (now - last_pose_warning >= 1s) {
          tools::logger()->warn("[COD] /autoaim/pose timeout; suppressing target command");
          last_pose_warning = now;
        }
        std::this_thread::sleep_for(10ms);
        continue;
      }

      if (!bridge->full_pose_fresh()) {
        bridge->send_no_target();
        const auto now = std::chrono::steady_clock::now();
        if (now - last_pose_warning >= 1s) {
          tools::logger()->warn("[COD] waiting for complete 0x1022 gun pose");
          last_pose_warning = now;
        }
        std::this_thread::sleep_for(10ms);
        continue;
      }

      const Eigen::Quaterniond q = bridge->imu_at(image_time - 1ms);
      solver.set_R_gimbal2world(q);
      auto armors = yolo.detect(image);

      decider.get_invincible_armor(bridge->invincible_enemy_ids());
      decider.armor_filter(armors);
      decider.get_auto_aim_target(armors, bridge->priority_target_ids());
      decider.set_priority(armors);

      auto targets = tracker.track(armors, image_time);
      io::Command command{false, false, 0.0, 0.0};
      if (!targets.empty()) {
        command = aimer.aim(targets, image_time, bridge->bullet_speed());
        const Eigen::Vector3d gimbal_position = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
        command.shoot = shooter.shoot(command, aimer, targets, gimbal_position);
      }

      const auto target_info = decider.get_target_info(armors, targets);
      uint8_t target_id = 0;
      double distance = 0.0;
      if (command.control && !targets.empty() && aimer.debug_aim_point.valid) {
        const auto raw_id = static_cast<int>(targets.front().name) + 1;
        if (raw_id >= 1 && raw_id <= 9) target_id = static_cast<uint8_t>(raw_id);
        distance = aimer.debug_aim_point.xyza.head<3>().norm();
      }
      bridge->send_target(command, target_id, distance, target_info);
    }
  } catch (const std::exception & error) {
    bridge->send_no_target();
    tools::logger()->error("[COD] {}", error.what());
    result = 1;
  }

  executor.cancel();
  if (spin_thread.joinable()) spin_thread.join();
  executor.remove_node(bridge);
  bridge.reset();
  rclcpp::shutdown();
  return result;
}
