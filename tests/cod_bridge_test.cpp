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
  const auto identity = io::CodBridge::quaternion_from_zxy_degrees(0.0, 0.0, 0.0);
  assert(std::abs(identity.w() - 1.0) < 1e-12);
  assert(near(identity * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitX()));

  const auto yaw = io::CodBridge::quaternion_from_zxy_degrees(90.0, 0.0, 0.0);
  assert(near(yaw * Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY()));

  const auto pitch = io::CodBridge::quaternion_from_zxy_degrees(0.0, 90.0, 0.0);
  assert(near(pitch * Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()));

  const auto roll = io::CodBridge::quaternion_from_zxy_degrees(0.0, 0.0, 90.0);
  assert(near(roll * Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX()));
  return 0;
}
