#pragma once

#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <functional>
#include <string_view>

namespace panda_manipulation_cpp
{
using DescentJacobian = Eigen::Matrix<double, 6, 7>;
using DescentJoints = Eigen::Matrix<double, 7, 1>;
using DescentTwist = Eigen::Matrix<double, 6, 1>;
using DescentClearance = std::function<double(const moveit::core::RobotState &)>;

constexpr bool descent_source_allowed(std::string_view phase, bool continuous)
{
  return phase == "ATTACHED_DESCENT" ||
    (continuous ? phase == "APPROACH_WORLD" : phase == "ATTACHED_TRANSFER");
}

DescentJoints velocity_minimax(const DescentJacobian & jacobian, const DescentJoints & caps,
  const DescentTwist & twist);

void append_velocity_limited_descent(robot_trajectory::RobotTrajectory & trajectory,
  moveit::core::RobotState start, const moveit::core::LinkModel * hand,
  const Eigen::Isometry3d & target, double max_step,
  const std::function<bool(moveit::core::RobotState &)> & check, bool try_nullspace = false,
  const DescentClearance & clearance = {}, double bias = 0., DescentJoints * bias_direction = nullptr);

// Returns normalized progress only if the sample stays on the commanded pose segment.
double velocity_limited_descent_progress(const Eigen::Isometry3d & start,
  const Eigen::Isometry3d & target, const Eigen::Isometry3d & sample);
}  // namespace panda_manipulation_cpp
