#pragma once

#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <array>
#include <cstdint>
#include <functional>

namespace panda_manipulation_cpp
{
inline constexpr const char * transfer_spline_guard_policy = "flat_loaded_transfer_spline_guard_v1";
inline constexpr const char * transfer_spline_guard_passed = "transfer spline limits and sampled scene verified; not executed";
using TransferSplinePosition = std::array<double, 7>;

struct TransferSplineLimits
{
  double min_position;
  double max_position;
  double max_velocity;
  double max_acceleration;
  double max_jerk;
};

std::int64_t transfer_spline_time_ns(const trajectory_msgs::msg::JointTrajectoryPoint & point);

// Certifies the modeled quintic position/velocity/acceleration/jerk envelopes, not physical tracking.
void verify_transfer_spline(const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::array<TransferSplineLimits, 7> & limits, const std::function<void()> & check_deadline);

TransferSplinePosition transfer_spline_midpoint(const trajectory_msgs::msg::JointTrajectoryPoint & start,
  const trajectory_msgs::msg::JointTrajectoryPoint & end);
}  // namespace panda_manipulation_cpp
