#pragma once

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <cmath>
#include <string>

namespace panda_manipulation_cpp
{
inline constexpr const char * nominal_timing_retry_parameter="private_nominal_timing_retry";
inline constexpr const char * typed_totg_adapter="panda_manipulation_cpp/TypedAddTimeOptimalParameterization";
inline constexpr const char * nominal_timing_failure_source="panda_private_nominal_totg_v1";

inline void tag_timing_failure(moveit_msgs::msg::MoveItErrorCodes & error,bool had_path)
{
  if (had_path && error.val==moveit_msgs::msg::MoveItErrorCodes::FAILURE) {
    error.source=nominal_timing_failure_source;
  }
}

inline double nominal_timing_retry_budget(bool enabled,const std::string & source_phase,
  const std::string & phase,bool sparse_route,const moveit_msgs::msg::MoveItErrorCodes & error,double remaining)
{
  if (!enabled || source_phase!="APPROACH_WORLD" || phase!="ATTACHED_TRANSFER" || !sparse_route ||
      error.val!=moveit_msgs::msg::MoveItErrorCodes::FAILURE || error.source!=nominal_timing_failure_source ||
      !std::isfinite(remaining) || remaining<=.15 || remaining>5.) {return 0.;}
  return remaining;
}
}  // namespace panda_manipulation_cpp
