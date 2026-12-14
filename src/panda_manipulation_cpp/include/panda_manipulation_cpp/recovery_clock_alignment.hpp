#pragma once

#include "panda_manipulation_cpp/measured_start_state.hpp"

namespace panda_manipulation_cpp
{
struct RecoveryClockSample
{
  double stamp_s, initial_ros_s, accepted_ros_s, received_wall_s, accepted_wall_s, wait_wall_s;
};

namespace detail
{
// Alignment never changes the message/receipt; validation scope is explicit below.
template<class RosClock, class WallClock, class Sleep, class Validate>
RecoveryClockSample align_feedback_clock(const sensor_msgs::msg::JointState & message,
  double received, double maximum_wait, RosClock ros_clock, WallClock wall_clock, Sleep sleep, Validate validate)
{
  const double started = wall_clock();
  if (!std::isfinite(received) || !std::isfinite(started) || received > started ||
    started - received > .15 || !std::isfinite(maximum_wait) || maximum_wait < 0. || maximum_wait > .15)
  {throw std::runtime_error("recovery clock alignment receipt or wait invalid");}
  if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U)
  {throw std::runtime_error("invalid joint state timestamp");}
  const double stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9;
  if (stamp <= 0.) {throw std::runtime_error("joint state timestamp is zero, future, or stale");}
  const double deadline = std::min(started + maximum_wait, received + .15);
  const double initial = ros_clock();
  double clock = initial;
  while (std::isfinite(clock) && clock > 0. && clock < stamp) {
    if (wall_clock() >= deadline)
    {throw std::runtime_error("recovery feedback clock alignment timed out");}
    sleep();
    const double next = ros_clock();
    if (std::isfinite(next) && next < clock)
    {throw std::runtime_error("recovery feedback clock moved backwards");}
    clock = next;
  }
  const double accepted = wall_clock();
  if (accepted > deadline || accepted - received > .15)
  {throw std::runtime_error("recovery feedback clock alignment exceeded original receipt bound");}
  validate(message, clock, .15);
  return {stamp, initial, clock, received, accepted, accepted - started};
}
}  // namespace detail

template<class RosClock, class WallClock, class Sleep>
RecoveryClockSample align_recovery_clock(const sensor_msgs::msg::JointState & message,
  double received, double maximum_wait, RosClock ros_clock, WallClock wall_clock, Sleep sleep)
{
  return detail::align_feedback_clock(message, received, maximum_wait, ros_clock, wall_clock, sleep,
    validate_measured_start_state);
}

// Finite movement is observable, not executable. All clock bounds are shared.
template<class RosClock, class WallClock, class Sleep>
RecoveryClockSample align_settling_observation_clock(const sensor_msgs::msg::JointState & message,
  double received, double maximum_wait, RosClock ros_clock, WallClock wall_clock, Sleep sleep)
{
  return detail::align_feedback_clock(message, received, maximum_wait, ros_clock, wall_clock, sleep,
    validate_settling_observation_state);
}
}
