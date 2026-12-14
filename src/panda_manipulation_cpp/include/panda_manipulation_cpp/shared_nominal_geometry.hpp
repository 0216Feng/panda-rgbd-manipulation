#pragma once

#include <stdexcept>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * nominal_geometry_policy = "shared_nominal_geometry_v1";
inline const char * nominal_geometry_spec_json()
{
  return R"({"schema_version":1,"policy":"shared_nominal_geometry_v1","scope":"nominal_waypoint_geometry_only","palm_offset_m":0.115,"approach_m":0.08,"probe_m":0.03,"lift_total_m":0.12,"lift_after_probe_m":0.09,"pre_place_height_m":0.12,"retreat_m":0.12,"approach_frame":"panda_hand","lift_frame":"panda_link0","retreat_frame":"panda_link0","cartesian_step_m":0.005,"cartesian_min_fraction":1.0})";
}
inline void validate_nominal_geometry(const std::vector<double> & values)
{
  if (values != std::vector<double>{.115, .08, .03, .12, .09, .12, .12, .005, 1.})
  {throw std::invalid_argument("shared nominal geometry values differ");}
}
}
