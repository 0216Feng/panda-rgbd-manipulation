#pragma once

#include "panda_manipulation_cpp/measured_start_state.hpp"

namespace panda_manipulation_cpp
{
inline std::string native_hand_cancel_probe_spec_json()
{
  return "{\"trigger\":\"measured_motion_v1\",\"minimum_motion_m\":0.0005,"
         "\"wall_wait_s\":2.0,\"sample_period_s\":0.02}";
}

inline bool native_hand_cancel_probe_handled(bool enabled, const std::string & reason,
  bool acknowledged, bool terminal_confirmed, bool stop_unconfirmed)
{
  return enabled && reason == "open gripper: development hand cancellation probe" &&
    acknowledged && terminal_confirmed && !stop_unconfirmed;
}

struct HandCancelMotion
{
  std::vector<double> positions, velocities, start_fingers, displacement_m;
  double header_age_s, receipt_age_s, elapsed_s;
};

inline HandCancelMotion validate_hand_cancel_motion(const sensor_msgs::msg::JointState & message,
  double now_s, double receipt_age_s, const std::vector<double> & start, double elapsed_s)
{
  if (!std::isfinite(now_s) || now_s <= 0.0 || !std::isfinite(receipt_age_s) ||
    receipt_age_s < 0.0 || receipt_age_s > 0.5 || !std::isfinite(elapsed_s) ||
    elapsed_s < 0.0 || elapsed_s > 2.0 || start.size() != 2 ||
    std::any_of(start.begin(), start.end(), [](double value) {return !std::isfinite(value);}))
  {
    throw std::runtime_error("invalid motion probe clock, start or wall budget");
  }
  const double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
  if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U ||
    stamp <= 0.0 || now_s - stamp < 0.0 || now_s - stamp > 0.5 ||
    message.name.size() != message.position.size() || message.name.size() != message.velocity.size())
  {
    throw std::runtime_error("motion trigger requires fresh complete feedback");
  }
  std::map<std::string, std::size_t> indices;
  for (std::size_t index = 0; index < message.name.size(); ++index) {
    if (message.name[index].empty() || !indices.emplace(message.name[index], index).second ||
      !std::isfinite(message.position[index]) || !std::isfinite(message.velocity[index]))
    {
      throw std::runtime_error("motion trigger feedback is malformed or nonfinite");
    }
  }
  HandCancelMotion result{{}, {}, start, {}, now_s - stamp, receipt_age_s, elapsed_s};
  for (const auto & name : panda_start_joint_names()) {
    const auto found = indices.find(name);
    if (found == indices.end()) {throw std::runtime_error("motion trigger missing joint: " + name);}
    result.positions.push_back(message.position[found->second]);
    result.velocities.push_back(message.velocity[found->second]);
  }
  for (std::size_t index = 0; index < 2; ++index) {
    const double displacement = start[index] - result.positions[7 + index];
    if (displacement < 0.0005) {throw std::runtime_error("both fingers have not reached motion trigger");}
    result.displacement_m.push_back(displacement);
  }
  return result;
}
}  // namespace panda_manipulation_cpp
