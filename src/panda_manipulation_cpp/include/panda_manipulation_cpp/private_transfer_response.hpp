#pragma once

#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * private_sparse_transfer_parameter="private_sparse_transfer_response";
inline constexpr const char * private_corridor_sampling_parameter="private_corridor_sampling";
inline constexpr const char * private_bounded_joint_parameter="private_bounded_joint_search";
inline constexpr const char * private_bounded_clearance_parameter="private_bounded_joint_clearance_screen";
inline constexpr double private_bounded_clearance_floor_m=.006731313470075433;
inline constexpr std::size_t private_bounded_clearance_query_limit=16384;
inline constexpr std::size_t private_bounded_portfolio_limit=3;
inline constexpr const char * stock_ompl_plugin="ompl_interface/OMPLPlanner";
inline constexpr const char * private_corridor_plugin="panda_manipulation_cpp/PrivateCorridorOMPL";
inline constexpr const char * private_bounded_joint_plugin="panda_manipulation_cpp/PrivateBoundedJointOMPL";
inline constexpr const char * sparse_transfer_planner="RRTConnectPrivateSparseResponse";
inline constexpr const char * sparse_transfer_configuration="panda_arm[RRTConnectPrivateSparseResponse]";
inline constexpr const char * sparse_transfer_baseline="panda_arm[RRTConnectkConfigDefault]";
inline constexpr std::size_t private_path_validation_sample_limit=4096;
inline constexpr const char * transfer_path_capacity_stage="path_validation_capacity";
inline constexpr const char * transfer_path_capacity_reason="private transfer path validation sample capacity exceeded";

inline double private_shortening_allowance(double length,double remaining_s)
{
  if (!std::isfinite(length) || !std::isfinite(remaining_s) || length<=4.5 || remaining_s<=.15) {return 0.;}
  return std::min(.60,remaining_s-.15);
}

inline bool private_path_is_shorter(double candidate,double original)
{
  return std::isfinite(candidate) && std::isfinite(original) && candidate>0. && candidate<original-1e-8;
}

// A ranking proxy for a piecewise joint path, not a certified execution time.
inline double private_joint_segment_time_proxy(const double * from,const double * to,
  const std::array<double,7> & speed)
{
  double result=0.;
  for (std::size_t i=0;i<speed.size();++i) {
    if (!std::isfinite(from[i]) || !std::isfinite(to[i]) || !std::isfinite(speed[i]) || speed[i]<=0.) {
      throw std::invalid_argument("invalid joint segment time proxy inputs");
    }
    result=std::max(result,std::abs(to[i]-from[i])/speed[i]);
  }
  return result;
}

enum class PrivatePathLimit {none, budget, transfer_samples};
inline PrivatePathLimit private_path_limit(std::size_t samples,bool wall_expired,bool transfer_plan)
{
  if (wall_expired) {return PrivatePathLimit::budget;}
  if (samples<=private_path_validation_sample_limit) {return PrivatePathLimit::none;}
  return transfer_plan?PrivatePathLimit::transfer_samples:PrivatePathLimit::budget;
}

inline void require_private_corridor_opt_in(bool sparse,const std::vector<std::string> & plugins)
{
  if (!sparse || plugins!=std::vector<std::string>{stock_ompl_plugin}) {
    throw std::invalid_argument("private corridor sampling requires the sparse route and stock OMPL");
  }
}

inline const char * private_transfer_search_plugin(bool sparse,bool corridor,bool bounded,
  const std::vector<std::string> & plugins)
{
  if (corridor==bounded) {throw std::invalid_argument("select exactly one private transfer search option");}
  require_private_corridor_opt_in(sparse,plugins);
  return bounded?private_bounded_joint_plugin:private_corridor_plugin;
}

inline bool use_sparse_transfer_response(bool enabled, const std::string & phase,
  const moveit_msgs::msg::MotionPlanRequest & plan)
{
  if (!enabled || phase!="ATTACHED_TRANSFER" || plan.group_name!="panda_arm" ||
      plan.planner_id!="RRTConnectkConfigDefault" || plan.goal_constraints.size()!=1) {return false;}
  const auto & path=plan.path_constraints;
  const auto & goal=plan.goal_constraints.front();
  if (path.name!="gravity_preserving_loaded_transfer_v1" || path.orientation_constraints.size()!=1 ||
      !path.joint_constraints.empty() || !path.position_constraints.empty() || !path.visibility_constraints.empty() ||
      goal.joint_constraints.size()!=7 || !goal.position_constraints.empty() ||
      !goal.orientation_constraints.empty() || !goal.visibility_constraints.empty()) {return false;}
  for (std::size_t i=0;i<7;++i) {
    if (goal.joint_constraints[i].joint_name!="panda_joint"+std::to_string(i+1)) {return false;}
  }
  const auto & orientation=path.orientation_constraints.front();
  return orientation.header.frame_id=="panda_link0" && orientation.link_name=="panda_hand" &&
    orientation.parameterization==moveit_msgs::msg::OrientationConstraint::ROTATION_VECTOR;
}

inline std::map<std::string,std::string> sparse_transfer_settings(const std::map<std::string,std::string> & baseline)
{
  if (baseline.at("type")!="geometric::RRTConnect") {throw std::invalid_argument("sparse transfer needs stock RRTConnect");}
  auto result=baseline;
  result["interpolate"]="0";
  return result;
}
}  // namespace panda_manipulation_cpp
