#include <Eigen/Geometry>
#include <cassert>
#include <cmath>

#include "io/ros2/cod_bridge.hpp"

namespace
{
bool near(const Eigen::Vector3d & lhs, const Eigen::Vector3d & rhs)
{
  return (lhs - rhs).norm() < 1e-9;
}
}  // namespace

int main()
{
  constexpr double pi = 3.14159265358979323846;
  const auto identity = io::CodBridge::quaternion_from_zxy_degrees(0.0, 0.0, 0.0);
  assert(std::abs(identity.w() - 1.0) < 1e-12);
  assert(near(identity * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitX()));

  const auto yaw = io::CodBridge::quaternion_from_zxy_degrees(90.0, 0.0, 0.0);
  assert(near(yaw * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY()));

  const auto pitch = io::CodBridge::quaternion_from_zxy_degrees(0.0, 90.0, 0.0);
  assert(near(pitch * Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()));

  const auto roll = io::CodBridge::quaternion_from_zxy_degrees(0.0, 0.0, 90.0);
  assert(near(roll * Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX()));

  io::CodBridge::GunKinematics gun;
  const auto small_yaw = gun.compose(identity, pi / 2.0, 0.0);
  assert(near(small_yaw * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY()));
  const auto barrel_pitch = gun.compose(identity, 0.0, pi / 2.0);
  assert(near(barrel_pitch * Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX()));

  gun.small_yaw_sign = -1.0;
  gun.pitch_zero_rad = pi / 4.0;
  const auto configured = gun.compose(identity, pi / 2.0, pi / 4.0);
  assert(near(configured * Eigen::Vector3d::UnitX(), -Eigen::Vector3d::UnitY()));
  return 0;
}
