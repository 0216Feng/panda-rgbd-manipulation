#pragma once

#include "panda_manipulation_cpp/conditioning_policy.hpp"
#include <moveit/robot_state/robot_state.hpp>

namespace panda_manipulation_cpp
{
struct RobotConditioningSample
{
  bool jacobian_available{false};
  ConditioningMetrics metrics;
};

// The caller owns this state; only its lazy transform caches are updated.
inline RobotConditioningSample evaluate_local_conditioning_state(
  moveit::core::RobotState & state, const moveit::core::JointModelGroup * group,
  const moveit::core::LinkModel * link, const std::vector<double> & lower,
  const std::vector<double> & upper, const ConditioningPolicy & policy)
{
  RobotConditioningSample result;
  if (!group || !link) {return result;}
  state.update();
  Eigen::MatrixXd jacobian;
  std::vector<double> positions;
  state.copyJointGroupPositions(group, positions);
  if (!state.getJacobian(group, link, Eigen::Vector3d::Zero(), jacobian) || jacobian.rows() != 6) {
    return result;
  }
  result.jacobian_available = true;
  result.metrics = evaluate_conditioning(jacobian.topRows(3), positions, lower, upper, policy);
  return result;
}

inline bool conditioning_metrics_equal(const ConditioningMetrics & a, const ConditioningMetrics & b)
{
  return a.finite == b.finite && a.sigma_min == b.sigma_min && a.condition == b.condition &&
         a.joint_margin == b.joint_margin && a.density == b.density;
}
}  // namespace panda_manipulation_cpp
