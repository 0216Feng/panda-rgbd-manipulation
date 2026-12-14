#pragma once
#include "panda_manipulation_cpp/audited_mtc_pipeline_planner.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace panda_manipulation_cpp
{
inline constexpr const char * numeric_limits_policy="shared_planning_numeric_limits_v1";
inline double bounded_numeric_timeout(double incoming,double remaining)
{
  if (!std::isfinite(incoming) || !std::isfinite(remaining) || incoming<=0. || remaining<=0.) {
    throw std::runtime_error("numeric planner allowance is missing/nonfinite/exhausted");
  }
  return std::min({5.,incoming,remaining});
}

class NumericPipelinePlanner : public AuditedMtcPipelinePlanner
{
  using Base=AuditedMtcPipelinePlanner;
public:
  using Remaining=std::function<double()>;
  using Record=std::function<void(double,double,unsigned,double,double)>;
  NumericPipelinePlanner(const rclcpp::Node::SharedPtr & node,const std::string & planner,Remaining remaining,
    Record record,Audit audit={})
  :Base(node,planner,std::move(audit)),remaining_(std::move(remaining)),record_(std::move(record))
  {setProperty("num_planning_attempts",1u);setTimeout(5.);}

  Result plan(const planning_scene::PlanningSceneConstPtr & from,const planning_scene::PlanningSceneConstPtr & to,
    const moveit::core::JointModelGroup * group,double timeout,robot_trajectory::RobotTrajectoryPtr & result,
    const moveit_msgs::msg::Constraints & constraints=moveit_msgs::msg::Constraints()) override
  {
    const auto limit=admit(timeout);return Base::plan(from,to,group,limit,result,constraints);
  }
  Result plan(const planning_scene::PlanningSceneConstPtr & from,const moveit::core::LinkModel & link,
    const Eigen::Isometry3d & offset,const Eigen::Isometry3d & target,const moveit::core::JointModelGroup * group,
    double timeout,robot_trajectory::RobotTrajectoryPtr & result,
    const moveit_msgs::msg::Constraints & constraints=moveit_msgs::msg::Constraints()) override
  {
    const auto limit=admit(timeout);return Base::plan(from,link,offset,target,group,limit,result,constraints);
  }
private:
  double admit(double incoming)
  {
    const double remaining=remaining_(),limit=bounded_numeric_timeout(incoming,remaining);
    const auto attempts=properties().get<unsigned>("num_planning_attempts");
    if (attempts!=1u) {throw std::runtime_error("numeric planner effective attempt count changed");}
    const double velocity=properties().get<double>("max_velocity_scaling_factor");
    const double acceleration=properties().get<double>("max_acceleration_scaling_factor");
    if (velocity!=.15 || acceleration!=.15) {throw std::runtime_error("numeric planner effective scales changed");}
    record_(limit,remaining,attempts,velocity,acceleration);return limit;
  }
  Remaining remaining_;Record record_;
};
}
