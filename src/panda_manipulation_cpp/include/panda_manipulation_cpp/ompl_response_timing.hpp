#pragma once
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * ompl_response_timing_policy="strict_ompl_geometry_timing_v2";
inline constexpr double ompl_edge_fraction_limit=0.0001;
inline const std::vector<std::string> strict_ompl_response_adapters{
  "default_planning_response_adapters/ValidateSolution",
  "default_planning_response_adapters/AddTimeOptimalParameterization",
  "default_planning_response_adapters/ValidateSolution"};

struct OmplResponseTiming {double path_tolerance,resample_dt,min_angle_change,edge_fraction;bool display;};

inline double verify_ompl_manager_edge_fraction(const std::string & text,double limit)
{
  std::size_t consumed=0;const double value=std::stod(text,&consumed);
  if (consumed!=text.size() || !std::isfinite(value) || value<=0. || value>limit) {
    throw std::invalid_argument("OMPL manager edge-check fraction differs from strict bound");
  }
  return value;
}

inline OmplResponseTiming verify_ompl_response_timing(const rclcpp::Node & node)
{
  const std::array<std::pair<const char *,double>,3> expected{{
    {"ompl.totg.path_tolerance",arm_timing_path_tolerance},
    {"ompl.totg.resample_dt",arm_timing_resample_dt},
    {"ompl.totg.min_angle_change",arm_timing_min_angle}}};
  std::array<double,3> values;
  for (std::size_t i=0;i<expected.size();++i) {
    const auto value=node.get_parameter(expected[i].first).as_double();
    if (!std::isfinite(value) || value!=expected[i].second) {
      throw std::invalid_argument("strict OMPL response timing parameter differs: "+std::string(expected[i].first));
    }
    values[i]=value;
  }
  auto adapters=node.get_parameter("ompl.response_adapters").as_string_array();
  const bool display=adapters.size()==4 && adapters.back()=="default_planning_response_adapters/DisplayMotionPath";
  if (display) {adapters.pop_back();}
  if (adapters!=strict_ompl_response_adapters) {
    throw std::invalid_argument("strict OMPL response timing requires collision validation before and after TOTG");
  }
  const double fraction=node.get_parameter("ompl.panda_arm.longest_valid_segment_fraction").as_double();
  if (!std::isfinite(fraction) || fraction<=0. || fraction>ompl_edge_fraction_limit) {
    throw std::invalid_argument("Panda OMPL edge-check fraction is missing or too coarse");
  }
  return {values[0],values[1],values[2],fraction,display};
}
} // namespace panda_manipulation_cpp
