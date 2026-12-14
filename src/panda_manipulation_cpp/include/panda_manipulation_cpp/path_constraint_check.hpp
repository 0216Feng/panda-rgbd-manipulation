#pragma once
#include <moveit/kinematic_constraints/kinematic_constraint.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <stdexcept>
#include <cmath>

namespace panda_manipulation_cpp
{
class PathConstraintCheck
{
public:
  PathConstraintCheck(const planning_scene::PlanningScene & scene,const moveit_msgs::msg::Constraints & request)
  :constraints_(scene.getRobotModel()),active_(!request.joint_constraints.empty() ||
      !request.position_constraints.empty() || !request.orientation_constraints.empty() || !request.visibility_constraints.empty())
  {
    for (const auto & orientation : request.orientation_constraints) {
      const auto & q=orientation.orientation;
      const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
      if (!std::isfinite(norm) || std::abs(norm-1.)>1e-6 || !std::isfinite(orientation.weight) || orientation.weight<=0.) {
        throw std::invalid_argument("path orientation must be a finite unit quaternion with positive weight");
      }
      for (double tolerance : {orientation.absolute_x_axis_tolerance,orientation.absolute_y_axis_tolerance,
          orientation.absolute_z_axis_tolerance}) {
        if (!std::isfinite(tolerance) || tolerance<0.) {throw std::invalid_argument("invalid orientation path tolerance");}
      }
    }
    if (active_ && (!constraints_.add(request,scene.getTransforms()) || constraints_.empty())) {
      throw std::invalid_argument("requested path constraints could not be configured");
    }
  }
  bool active() const {return active_;}
  bool satisfied(const moveit::core::RobotState & state) const
  {return !active_ || constraints_.decide(state).satisfied;}
private:
  kinematic_constraints::KinematicConstraintSet constraints_;
  bool active_;
};
}
