#include "cod_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace io
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesPerRadian = 180.0 / kPi;
constexpr double kMaxAngularRate = 8.0;          // rad/s; below the MCU's 500 deg/s gate
constexpr double kMaxAngularAcceleration = 100.0;  // rad/s^2
constexpr size_t kMaxPoseSamples = 256;
}  // namespace

CodBridge::CodBridge() : Node("sp25_cod_bridge")
{
  target_publisher_ =
    create_publisher<rm_interfaces::msg::AutoAimTarget>("/autoaim/target", rclcpp::QoS(10).reliable());
  target_info_publisher_ =
    create_publisher<std_msgs::msg::String>("/auto_aim_target_pos", rclcpp::QoS(10).reliable());
  pose_subscription_ = create_subscription<rm_interfaces::msg::AutoAimPose>(
    "/autoaim/pose", rclcpp::SensorDataQoS(),
    std::bind(&CodBridge::pose_callback, this, std::placeholders::_1));
  invincible_subscription_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
    "/autoaim/invincible_ids", 10,
    std::bind(&CodBridge::invincible_callback, this, std::placeholders::_1));
  priority_subscription_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
    "/autoaim/priority_ids", 10,
    std::bind(&CodBridge::priority_callback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "COD bridge ready: /autoaim/pose -> SP25 -> /autoaim/target (no serial ownership)");
}

Eigen::Quaterniond CodBridge::quaternion_from_zxy_degrees(
  double yaw_deg, double pitch_deg, double roll_deg)
{
  const double yaw = yaw_deg / kDegreesPerRadian;
  const double pitch = pitch_deg / kDegreesPerRadian;
  const double roll = roll_deg / kDegreesPerRadian;
  Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
                         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY());
  return q.normalized();
}

void CodBridge::pose_callback(const rm_interfaces::msg::AutoAimPose::SharedPtr msg)
{
  if (!std::isfinite(msg->yaw) || !std::isfinite(msg->pitch) || !std::isfinite(msg->roll) ||
      !std::isfinite(msg->projectile_speed)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rejected non-finite auto-aim pose");
    return;
  }

  const auto steady_now = std::chrono::steady_clock::now();
  const auto ros_now = get_clock()->now();
  const rclcpp::Time sample_ros_time(msg->header.stamp, ros_now.get_clock_type());
  double sample_age = (ros_now - sample_ros_time).seconds();
  if (!std::isfinite(sample_age) || sample_age < -0.05 || sample_age > 1.0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Pose timestamp is outside the alignment window; using receipt time");
    sample_age = 0.0;
  }
  const auto sample_time = steady_now -
                           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<double>(sample_age));
  PoseSample sample{
    quaternion_from_zxy_degrees(msg->yaw, msg->pitch, msg->roll), sample_time};

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!poses_.empty() && sample.timestamp <= poses_.back().timestamp) {
      // Clock resync or an out-of-order sample invalidates interpolation history.
      poses_.clear();
    }
    poses_.push_back(sample);
    while (poses_.size() > kMaxPoseSamples) poses_.pop_front();
    last_pose_received_ = steady_now;
    bullet_speed_ = msg->projectile_speed;
    mode_ = msg->mode;
    robot_id_ = msg->robot_id;
  }
  pose_condition_.notify_all();
}

bool CodBridge::wait_for_pose(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(mutex_);
  return pose_condition_.wait_for(lock, timeout, [this]() { return !poses_.empty(); });
}

bool CodBridge::pose_fresh(std::chrono::milliseconds max_age) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !poses_.empty() && std::chrono::steady_clock::now() - last_pose_received_ <= max_age;
}

Eigen::Quaterniond CodBridge::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  std::unique_lock<std::mutex> lock(mutex_);
  pose_condition_.wait_for(lock, std::chrono::milliseconds(100), [this, timestamp]() {
    return !poses_.empty() && poses_.back().timestamp >= timestamp;
  });
  if (poses_.empty()) throw std::runtime_error("No /autoaim/pose sample available");

  while (poses_.size() >= 3 && poses_[1].timestamp <= timestamp) poses_.pop_front();
  if (timestamp <= poses_.front().timestamp || poses_.size() == 1) return poses_.front().q;
  if (timestamp >= poses_.back().timestamp) return poses_.back().q;

  auto upper = std::upper_bound(
    poses_.begin(), poses_.end(), timestamp,
    [](const auto & time, const PoseSample & sample) { return time < sample.timestamp; });
  if (upper == poses_.begin() || upper == poses_.end()) return poses_.back().q;
  const auto lower = std::prev(upper);
  const std::chrono::duration<double> span = upper->timestamp - lower->timestamp;
  const std::chrono::duration<double> offset = timestamp - lower->timestamp;
  if (span.count() <= std::numeric_limits<double>::epsilon()) return upper->q;
  const double ratio = std::clamp(offset.count() / span.count(), 0.0, 1.0);
  return lower->q.slerp(ratio, upper->q).normalized();
}

double CodBridge::bullet_speed() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return bullet_speed_;
}

uint8_t CodBridge::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

uint8_t CodBridge::robot_id() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return robot_id_;
}

std::vector<int8_t> CodBridge::sanitize_ids(const std::vector<uint8_t> & ids)
{
  std::vector<int8_t> output;
  output.reserve(ids.size());
  for (const auto id : ids) {
    if (id >= 1 && id <= 9) output.push_back(static_cast<int8_t>(id));
  }
  return output;
}

void CodBridge::invincible_callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  invincible_enemy_ids_ = sanitize_ids(msg->data);
}

void CodBridge::priority_callback(const std_msgs::msg::UInt8MultiArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  priority_target_ids_ = sanitize_ids(msg->data);
}

std::vector<int8_t> CodBridge::invincible_enemy_ids() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return invincible_enemy_ids_;
}

std::vector<int8_t> CodBridge::priority_target_ids() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return priority_target_ids_;
}

double CodBridge::wrap_radians(double angle)
{
  return std::remainder(angle, 2.0 * kPi);
}

void CodBridge::reset_target_motion()
{
  target_motion_ = TargetMotion{};
}

void CodBridge::send_target(
  const Command & command, uint8_t target_id, double distance,
  const Eigen::Vector4d & target_info)
{
  rm_interfaces::msg::AutoAimTarget msg;
  msg.header.stamp = get_clock()->now();
  msg.header.frame_id = "gimbal_imu";

  const auto now = std::chrono::steady_clock::now();
  const bool valid = command.control && target_id >= 1 && target_id <= 9 &&
                     std::isfinite(command.yaw) && std::isfinite(command.pitch) &&
                     std::isfinite(distance) && pose_fresh();
  if (valid) {
    double yaw_speed = 0.0;
    double pitch_speed = 0.0;
    double yaw_acc = 0.0;
    double pitch_acc = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (target_motion_.valid && target_motion_.target_id == target_id) {
        const std::chrono::duration<double> elapsed = now - target_motion_.timestamp;
        const double dt = elapsed.count();
        if (dt >= 0.002 && dt <= 0.2) {
          const double raw_yaw_speed = wrap_radians(command.yaw - target_motion_.yaw) / dt;
          const double raw_pitch_speed = (command.pitch - target_motion_.pitch) / dt;
          yaw_speed = std::clamp(raw_yaw_speed, -kMaxAngularRate, kMaxAngularRate);
          pitch_speed = std::clamp(raw_pitch_speed, -kMaxAngularRate, kMaxAngularRate);
          yaw_acc = std::clamp(
            (yaw_speed - target_motion_.yaw_speed) / dt, -kMaxAngularAcceleration,
            kMaxAngularAcceleration);
          pitch_acc = std::clamp(
            (pitch_speed - target_motion_.pitch_speed) / dt, -kMaxAngularAcceleration,
            kMaxAngularAcceleration);
        }
      }
      target_motion_ =
        TargetMotion{true, target_id, command.yaw, command.pitch, yaw_speed, pitch_speed, now};
    }

    msg.yaw = static_cast<float>(command.yaw * kDegreesPerRadian);
    msg.pitch = static_cast<float>(command.pitch * kDegreesPerRadian);
    msg.yaw_speed = static_cast<float>(yaw_speed);
    msg.pitch_speed = static_cast<float>(pitch_speed);
    msg.yaw_acc = static_cast<float>(yaw_acc);
    msg.pitch_acc = static_cast<float>(pitch_acc);
    msg.distance = static_cast<float>(std::max(0.0, distance));
    msg.shoot = command.shoot ? 1 : 0;
    msg.target_id = target_id;
  } else {
    std::lock_guard<std::mutex> lock(mutex_);
    reset_target_motion();
  }
  target_publisher_->publish(msg);

  std_msgs::msg::String info;
  std::ostringstream stream;
  stream << target_info[0] << ',' << target_info[1] << ',' << (valid ? 1 : 0) << ','
         << (valid ? static_cast<unsigned>(target_id) : 0);
  info.data = stream.str();
  target_info_publisher_->publish(info);
}

void CodBridge::send_no_target()
{
  send_target(Command{false, false, 0.0, 0.0}, 0, 0.0, Eigen::Vector4d::Zero());
}

}  // namespace io
