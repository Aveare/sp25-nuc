#ifndef IO__ROS2__COD_BRIDGE_HPP
#define IO__ROS2__COD_BRIDGE_HPP

#include <Eigen/Geometry>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_interfaces/msg/auto_aim_pose.hpp"
#include "rm_interfaces/msg/auto_aim_target.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace io
{

/**
 * ROS-only adapter between SP25 and COD.
 *
 * The COD sentry_usb_bridge remains the sole owner of the STM32 USB CDC port.
 * This node consumes timestamped MCU poses and publishes aim decisions; it never
 * opens a serial or CAN device.
 */
class CodBridge : public rclcpp::Node
{
public:
  struct GunKinematics
  {
    Eigen::Vector3d small_yaw_axis = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d pitch_axis = Eigen::Vector3d::UnitY();
    double small_yaw_sign = 1.0;
    double pitch_sign = 1.0;
    double small_yaw_zero_rad = 0.0;
    double pitch_zero_rad = 0.0;
    Eigen::Quaterniond q_big_imu_to_small_zero = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond q_small_to_pitch_zero = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond q_pitch_to_gun = Eigen::Quaterniond::Identity();

    Eigen::Quaterniond compose(
      const Eigen::Quaterniond & q_world_big_imu, double small_yaw_rad,
      double pitch_rad) const;
  };

  CodBridge();

  bool wait_for_pose(std::chrono::milliseconds timeout);
  bool pose_fresh(std::chrono::milliseconds max_age = std::chrono::milliseconds(200)) const;
  bool full_pose_fresh(std::chrono::milliseconds max_age = std::chrono::milliseconds(200)) const;
  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

  double bullet_speed() const;
  uint8_t mode() const;
  uint8_t robot_id() const;

  std::vector<int8_t> invincible_enemy_ids() const;
  std::vector<int8_t> priority_target_ids() const;

  void send_target(
    const Command & command, uint8_t target_id, double distance,
    const Eigen::Vector4d & target_info);
  void send_no_target();

  static Eigen::Quaterniond quaternion_from_zxy_degrees(
    double yaw_deg, double pitch_deg, double roll_deg);

private:
  struct PoseSample
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
    bool full_pose = false;
  };

  struct TargetMotion
  {
    bool valid = false;
    uint8_t target_id = 0;
    double yaw = 0.0;
    double pitch = 0.0;
    double yaw_speed = 0.0;
    double pitch_speed = 0.0;
    std::chrono::steady_clock::time_point timestamp;
  };

  void pose_callback(const rm_interfaces::msg::AutoAimPose::SharedPtr msg);
  void invincible_callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
  void priority_callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg);
  static std::vector<int8_t> sanitize_ids(const std::vector<uint8_t> & ids);
  static double wrap_radians(double angle);
  void reset_target_motion();

  rclcpp::Subscription<rm_interfaces::msg::AutoAimPose>::SharedPtr pose_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr invincible_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr priority_subscription_;
  rclcpp::Publisher<rm_interfaces::msg::AutoAimTarget>::SharedPtr target_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr target_info_publisher_;

  mutable std::mutex mutex_;
  std::condition_variable pose_condition_;
  std::deque<PoseSample> poses_;
  std::chrono::steady_clock::time_point last_pose_received_{};
  double bullet_speed_ = 0.0;
  uint8_t mode_ = 0;
  uint8_t robot_id_ = 0;
  std::vector<int8_t> invincible_enemy_ids_;
  std::vector<int8_t> priority_target_ids_;
  TargetMotion target_motion_;
  GunKinematics gun_kinematics_;
  bool last_pose_full_ = false;
};

}  // namespace io

#endif  // IO__ROS2__COD_BRIDGE_HPP
