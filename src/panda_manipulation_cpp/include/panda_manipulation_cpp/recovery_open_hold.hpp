#pragma once

#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <cmath>
#include <stdexcept>

namespace panda_manipulation_cpp
{
// Preserve an already-open recovery stage instead of omitting its controller action.
inline bool expand_recovery_open_hold(robot_trajectory::RobotTrajectory & trajectory,
  const moveit::core::RobotState & from, const moveit::core::RobotState & to)
{
  if (trajectory.getWayPointCount() != 1) {return false;}
  if (trajectory.getGroupName() != "hand")
  {throw std::runtime_error("singleton recovery open must use the hand group");}
  for (const auto & name : from.getRobotModel()->getVariableNames()) {
    const double a = from.getVariablePosition(name), b = to.getVariablePosition(name);
    const double p = trajectory.getFirstWayPoint().getVariablePosition(name);
    const bool finger = name == "panda_finger_joint1" || name == "panda_finger_joint2";
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(p) ||
      std::abs(a - b) > (finger ? .0001 : 1e-12) ||
      std::abs(p - a) > (finger ? .0001 : 1e-12) ||
      (finger && (std::abs(a - .035) > .0001 || std::abs(b - .035) > .0001)))
    {throw std::runtime_error("singleton recovery open is not an already-open hand hold");}
  }
  auto start = from, end = to;
  start.zeroVelocities();
  start.zeroAccelerations();
  end.zeroVelocities();
  end.zeroAccelerations();
  start.update();
  end.update();
  trajectory.clear();
  trajectory.addSuffixWayPoint(start, 0.);
  trajectory.addSuffixWayPoint(end, 3.);
  return true;
}
}
