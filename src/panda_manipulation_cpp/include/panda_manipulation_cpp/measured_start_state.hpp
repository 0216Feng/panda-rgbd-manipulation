#pragma once

#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline double bounded_measured_position(double value, double lower, double upper)
{
  if (!std::isfinite(value) || !std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
    throw std::runtime_error("invalid measured joint bounds");
  }
  const double bounded = std::max(lower, std::min(upper, value));
  if (std::abs(value - bounded) > 1e-6) {
    throw std::runtime_error("measured joint exceeds numeric bounds correction limit");
  }
  return bounded;
}

inline std::vector<std::string> panda_start_joint_names()
{
  std::vector<std::string> names;
  for (int index = 1; index <= 7; ++index) {
    names.push_back("panda_joint" + std::to_string(index));
  }
  names.insert(names.end(), {"panda_finger_joint1", "panda_finger_joint2"});
  return names;
}

struct MeasuredStartState
{
  std::vector<double> positions;
  std::vector<double> velocities;
  double header_age_s;
};

namespace detail
{
inline MeasuredStartState measured_joint_snapshot(
  const sensor_msgs::msg::JointState & message, double now_s, double max_age_s, bool stationary)
{
  if (!std::isfinite(now_s) || now_s <= 0.0 || !std::isfinite(max_age_s) ||
    max_age_s <= 0.0 || max_age_s > 1.0)
  {
    throw std::runtime_error("invalid measured-state clock or maximum age");
  }
  if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U) {
    throw std::runtime_error("invalid joint state timestamp");
  }
  const double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
  const double age = now_s - stamp;
  if (stamp <= 0.0 || age < 0.0 || age > max_age_s) {
    throw std::runtime_error("joint state timestamp is zero, future, or stale");
  }
  if (message.name.size() != message.position.size() ||
    message.name.size() != message.velocity.size())
  {
    throw std::runtime_error("joint state requires complete position and velocity arrays");
  }
  std::map<std::string, std::size_t> indices;
  for (std::size_t index = 0; index < message.name.size(); ++index) {
    if (message.name[index].empty() || !indices.emplace(message.name[index], index).second) {
      throw std::runtime_error("joint state contains empty or duplicate joint names");
    }
  }
  MeasuredStartState result{{}, {}, age};
  for (const auto & name : panda_start_joint_names()) {
    const auto found = indices.find(name);
    if (found == indices.end()) {
      throw std::runtime_error("joint state is missing " + name);
    }
    const auto index = found->second;
    const double position = message.position[index];
    const double velocity = message.velocity[index];
    const bool finger = name.find("finger") != std::string::npos;
    if (!std::isfinite(position) || !std::isfinite(velocity) ||
      (stationary && std::abs(velocity) > (finger ? 0.002 : 0.02)))
    {
      std::ostringstream reason;
      reason << std::setprecision(17) << std::boolalpha << "joint state is nonfinite or moving: " << name
        << ", position=" << position << ", velocity=" << velocity << ", speed_limit=" << (finger ? .002 : .02)
        << ", position_finite=" << std::isfinite(position) << ", velocity_finite=" << std::isfinite(velocity);
      throw std::runtime_error(reason.str());
    }
    result.positions.push_back(position);
    result.velocities.push_back(velocity);
  }
  if (std::abs(result.positions[7] - result.positions[8]) > 0.001) {
    throw std::runtime_error("measured finger positions are not symmetric");
  }
  return result;
}
}  // namespace detail

inline MeasuredStartState validate_measured_start_state(
  const sensor_msgs::msg::JointState & message, double now_s, double max_age_s)
{
  return detail::measured_joint_snapshot(message, now_s, max_age_s, true);
}

// Observation only: finite motion may reset admission, never authorize a command.
inline MeasuredStartState validate_settling_observation_state(
  const sensor_msgs::msg::JointState & message, double now_s, double max_age_s)
{
  return detail::measured_joint_snapshot(message, now_s, max_age_s, false);
}
}  // namespace panda_manipulation_cpp
