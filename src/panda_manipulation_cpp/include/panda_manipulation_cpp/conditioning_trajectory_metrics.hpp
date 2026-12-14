#pragma once

#include "panda_manipulation_cpp/conditioning_policy.hpp"
#include "panda_manipulation_cpp/conditioning_robot_state.hpp"
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <string>

namespace panda_manipulation_cpp
{
struct ConditioningTrajectoryMetrics
{
  bool valid{false};
  std::string reason;
  std::size_t samples{0};
  double min_sigma{0};
  double max_condition{0};
  double min_joint_margin{0};
  double max_joint_step{0};
  double joint_path_length_l2{0};
  double integrated_cost{0};
};

inline ConditioningTrajectoryMetrics conditioning_trajectory_metrics(
  const robot_trajectory::RobotTrajectory & trajectory, const std::string & tip_name,
  const ConditioningPolicy & policy = {}, double sample_step_rad = 0.01,
  std::size_t sample_budget = 50000)
{
  ConditioningTrajectoryMetrics result;
  policy.validate();
  const auto * group = trajectory.getGroup();
  const auto * tip = trajectory.getRobotModel()->getLinkModel(tip_name);
  if (!group || !group->isChain() || !tip || trajectory.getWayPointCount() == 0 ||
      !std::isfinite(sample_step_rad) || sample_step_rad <= 0 || sample_budget == 0) {
    result.reason = "missing trajectory/group/tip or invalid sample budget";
    return result;
  }
  const auto & links = group->getLinkModelNames();
  if (std::find(links.begin(), links.end(), tip_name) == links.end()) {
    result.reason = "tip is outside the planning group";
    return result;
  }
  std::vector<double> lower, upper;
  for (const auto & name : group->getVariableNames()) {
    const auto & bounds = trajectory.getRobotModel()->getVariableBounds(name);
    if (!bounds.position_bounded_) {
      result.reason = "unbounded joint is unsupported";
      return result;
    }
    lower.push_back(bounds.min_position_);
    upper.push_back(bounds.max_position_);
  }
  result.min_sigma = 1e12;
  result.min_joint_margin = 0.5;
  for (std::size_t waypoint = 0; waypoint < trajectory.getWayPointCount(); ++waypoint) {
    const auto & current = trajectory.getWayPoint(waypoint);
    const auto & previous = trajectory.getWayPoint(waypoint == 0 ? 0 : waypoint - 1);
    std::vector<double> q, p;
    current.copyJointGroupPositions(group, q);
    previous.copyJointGroupPositions(group, p);
    double max_step = 0, squared_length = 0;
    for (std::size_t joint = 0; joint < q.size(); ++joint) {
      const double delta = q[joint] - p[joint];
      if (!std::isfinite(delta)) {
        result.reason = "nonfinite joint position";
        return result;
      }
      max_step = std::max(max_step, std::abs(delta));
      squared_length += delta * delta;
    }
    if (max_step > 1.5 || !std::isfinite(squared_length)) {
      result.reason = "excessive joint jump";
      return result;
    }
    result.max_joint_step = std::max(result.max_joint_step, max_step);
    const double interval_count = std::max(1.0, std::ceil(max_step / sample_step_rad));
    if (!std::isfinite(interval_count) || interval_count > static_cast<double>(sample_budget)) {
      result.reason = "sample budget exceeded";
      return result;
    }
    const auto intervals = static_cast<std::size_t>(interval_count);
    double density_sum = 0;
    for (std::size_t step = 0; step <= intervals; ++step) {
      if (result.samples >= sample_budget) {
        result.reason = "sample budget exceeded";
        return result;
      }
      ++result.samples;
      auto sample = previous;
      previous.interpolate(current, static_cast<double>(step) / intervals, sample);
      const auto evaluated = evaluate_local_conditioning_state(sample, group, tip, lower, upper, policy);
      if (!evaluated.jacobian_available) {
        result.reason = "Jacobian unavailable";
        return result;
      }
      const auto & metrics = evaluated.metrics;
      if (!conditioning_allowed(metrics, policy)) {
        result.reason = "nonfinite evidence, bounds or conditioning rejection";
        return result;
      }
      result.min_sigma = std::min(result.min_sigma, metrics.sigma_min);
      result.max_condition = std::max(result.max_condition, metrics.condition);
      result.min_joint_margin = std::min(result.min_joint_margin, metrics.joint_margin);
      density_sum += metrics.density * (step == 0 || step == intervals ? 0.5 : 1.0);
    }
    const double length = std::sqrt(squared_length);
    result.joint_path_length_l2 += length;
    result.integrated_cost += length * density_sum / intervals;
  }
  result.valid = std::isfinite(result.integrated_cost) && std::isfinite(result.joint_path_length_l2);
  if (!result.valid) {result.reason = "nonfinite trajectory aggregate";}
  return result;
}
}  // namespace panda_manipulation_cpp
