#pragma once
#include <geometry_msgs/msg/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace panda_manipulation_cpp
{
inline constexpr const char * grasp_bias_policy="upright_cost_bias_v1";
inline constexpr double grasp_tilted_cost=1000.0;

struct GraspPoseBias {double tilt_from_down_deg; double cost;};

inline GraspPoseBias grasp_pose_bias(const geometry_msgs::msg::Quaternion & q)
{
  const double norm2=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w) ||
      !std::isfinite(norm2) || std::abs(std::sqrt(norm2)-1.)>1e-4) {
    throw std::invalid_argument("candidate orientation is malformed");
  }
  const double cosine=-(1.-2.*(q.x*q.x+q.y*q.y)/norm2);
  const double tilt=std::acos(std::clamp(cosine,-1.,1.))*180./3.14159265358979323846;
  if (std::abs(tilt)<=1e-4) {return {tilt,0.};}
  if (std::abs(tilt-20.)<=1e-4) {return {tilt,grasp_tilted_cost};}
  throw std::invalid_argument("bias requires frozen 0/20-degree shared candidate families");
}

inline void validate_grasp_bias_policy(const std::string & policy,double cost)
{
  if ((policy!="none" && policy!=grasp_bias_policy) || !std::isfinite(cost) || cost!=grasp_tilted_cost) {
    throw std::invalid_argument("grasp selection bias protocol differs");
  }
}
}  // namespace panda_manipulation_cpp
