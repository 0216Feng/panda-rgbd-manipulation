#pragma once
#include "panda_manipulation_cpp/measured_start_state.hpp"
#include <cstdint>

namespace panda_manipulation_cpp
{
inline constexpr const char * native_arm_cancel_reason="move to pick: development arm motion cancellation probe";
inline std::string native_arm_cancel_spec_json()
{return "{\"trigger\":\"measured_arm_motion_v1\",\"minimum_motion_rad\":0.01,\"wall_wait_s\":2.0,\"sample_period_s\":0.02}";}
struct ArmCancelMotion
{
  std::vector<double> positions,velocities,displacement;
  std::int64_t stamp_ns;
  double header_age_s,receipt_age_s,elapsed_s;
};
inline ArmCancelMotion validate_arm_cancel_motion(const sensor_msgs::msg::JointState & message,
  double now_s,double receipt_age_s,const std::vector<double> & start,std::int64_t start_stamp,double elapsed)
{
  const auto stamp=static_cast<std::int64_t>(message.header.stamp.sec)*1000000000+message.header.stamp.nanosec;
  if (start.size()!=9 || std::any_of(start.begin(),start.end(),[](double v){return !std::isfinite(v);}) ||
    !std::isfinite(now_s) || !std::isfinite(receipt_age_s) || receipt_age_s<0. || receipt_age_s>.5 ||
    !std::isfinite(elapsed) || elapsed<0. || elapsed>=2. || stamp<=start_stamp || start_stamp<=0 ||
    message.header.stamp.sec<0 || message.header.stamp.nanosec>=1000000000U ||
    now_s-stamp*1e-9<0. || now_s-stamp*1e-9>.5 ||
    message.name.size()!=message.position.size() || message.name.size()!=message.velocity.size()) {
    throw std::runtime_error("arm motion requires fresh advancing complete feedback and original start");
  }
  std::map<std::string,std::size_t> indices;
  for (std::size_t i=0;i<message.name.size();++i) {
    if (!indices.emplace(message.name[i],i).second || !std::isfinite(message.position[i]) || !std::isfinite(message.velocity[i])) {
      throw std::runtime_error("arm motion feedback malformed/nonfinite");
    }
  }
  ArmCancelMotion result{{},{},{},stamp,now_s-stamp*1e-9,receipt_age_s,elapsed};
  for (const auto & name:panda_start_joint_names()) {
    if (!indices.count(name)) {throw std::runtime_error("arm motion feedback joint missing");}
    const auto i=indices.at(name);result.positions.push_back(message.position[i]);result.velocities.push_back(message.velocity[i]);
  }
  for (std::size_t i=0;i<7;++i) {result.displacement.push_back(std::abs(result.positions[i]-start[i]));}
  if (*std::max_element(result.displacement.begin(),result.displacement.end())<.01) {throw std::runtime_error("arm has not reached measured motion trigger");}
  return result;
}
}
