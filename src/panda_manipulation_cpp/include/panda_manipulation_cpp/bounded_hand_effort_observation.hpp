#pragma once

#include <control_msgs/msg/joint_trajectory_controller_state.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
// Read-only parity with hand_effort_observation.py. The runtime must separately
// verify the controller versions, interfaces, gains and reserved PID clamps.
struct BoundedHandEffortReceipt
{
  control_msgs::msg::JointTrajectoryControllerState state;
  int64_t observed_ros_ns;
  int64_t received_steady_ns;
  int64_t observed_steady_ns;
};

struct BoundedHandEffortObservation
{
  int64_t stamp_ns;
  std::array<double, 2> bounded_pid_n;
  std::array<double, 2> reconstructed_feedforward_n;
};

struct BoundedHandEffortTimingRejection : public std::runtime_error
{
  BoundedHandEffortTimingRejection(const char * reason, const BoundedHandEffortReceipt & receipt)
  : std::runtime_error("invalid, stale or future hand effort receipt"),
    cause(reason), header_sec(receipt.state.header.stamp.sec),
    header_nanosec(receipt.state.header.stamp.nanosec), observed_ros_ns(receipt.observed_ros_ns),
    received_steady_ns(receipt.received_steady_ns), observed_steady_ns(receipt.observed_steady_ns) {}

  const char * cause;
  int32_t header_sec;
  uint32_t header_nanosec;
  int64_t observed_ros_ns;
  int64_t received_steady_ns;
  int64_t observed_steady_ns;
};

namespace detail
{
// Check the payload of quarantined telemetry without admitting its timestamp.
inline BoundedHandEffortObservation bounded_hand_effort_values(
  const control_msgs::msg::JointTrajectoryControllerState & state, int64_t stamp_ns)
{
  if (state.joint_names != std::vector<std::string>{"panda_finger_joint1", "panda_finger_joint2"} ||
    !state.reference.effort.empty())
  {
    throw std::runtime_error("unexpected hand controller ordering or reference effort telemetry");
  }
  for (const auto * positions_or_velocities : {&state.reference.positions, &state.reference.velocities,
    &state.feedback.positions, &state.feedback.velocities, &state.error.positions, &state.error.velocities,
    &state.output.effort})
  {
    if (positions_or_velocities->size() != 2 || !std::all_of(
        positions_or_velocities->begin(), positions_or_velocities->end(), [](double v) {return std::isfinite(v);}))
    {
      throw std::runtime_error("incomplete or nonfinite hand effort telemetry");
    }
  }
  BoundedHandEffortObservation out{stamp_ns, {}, {}};
  for (std::size_t i = 0; i < 2; ++i) {
    const double rp = state.reference.positions[i], fp = state.feedback.positions[i];
    const double rv = state.reference.velocities[i], fv = state.feedback.velocities[i];
    const double ep = state.error.positions[i], ev = state.error.velocities[i];
    if (rp < 0. || rp > .040001 || fp < 0. || fp > .040001 || std::abs(rv) > .200001 || std::abs(fv) > .200001 ||
      std::abs(ep - (rp - fp)) > 1e-9 || std::abs(ev - (rv - fv)) > 1e-9)
    {
      throw std::runtime_error("inconsistent hand telemetry or reference/feedback outside original limits");
    }
    const auto raw_pid = 1200. * ep + 4. * ev;
    out.bounded_pid_n[i] = std::clamp(raw_pid, -17., 17.);
    out.reconstructed_feedforward_n[i] = state.output.effort[i] - out.bounded_pid_n[i];
    if (!std::isfinite(raw_pid) || std::abs(state.output.effort[i]) > 20. + 1e-6 ||
      out.reconstructed_feedforward_n[i] < -3. - 1e-6 || out.reconstructed_feedforward_n[i] > 1e-6)
    {
      throw std::runtime_error("hand command output or derived feedforward outside reserved bounds");
    }
  }
  return out;
}
}  // namespace detail

inline BoundedHandEffortObservation observe_bounded_hand_effort(const BoundedHandEffortReceipt & receipt)
{
  const auto & stamp = receipt.state.header.stamp;
  const auto stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U || stamp_ns <= 0) {
    throw BoundedHandEffortTimingRejection("invalid_header_stamp",receipt);
  }
  if (receipt.observed_ros_ns < stamp_ns) {
    throw BoundedHandEffortTimingRejection("future_ros_stamp",receipt);
  }
  if (receipt.observed_ros_ns - stamp_ns > 500000000) {
    throw BoundedHandEffortTimingRejection("stale_ros_stamp",receipt);
  }
  if (receipt.received_steady_ns < 0) {
    throw BoundedHandEffortTimingRejection("invalid_steady_receipt",receipt);
  }
  if (receipt.observed_steady_ns < receipt.received_steady_ns) {
    throw BoundedHandEffortTimingRejection("future_steady_receipt",receipt);
  }
  if (receipt.observed_steady_ns - receipt.received_steady_ns > 500000000) {
    throw BoundedHandEffortTimingRejection("stale_steady_receipt",receipt);
  }
  return detail::bounded_hand_effort_values(receipt.state,stamp_ns);
}

inline void verify_bounded_hand_effort_hold(const std::vector<BoundedHandEffortReceipt> & receipts,
  double target, double feedforward, int64_t terminal_ros_ns, int64_t terminal_steady_ns)
{
  if ((target != .024 && target != .035) || feedforward != (target == .024 ? -3. : 0.) ||
    terminal_ros_ns <= 0 || terminal_steady_ns < 0 || receipts.size() < 10 || receipts.size() > 4096)
  {
    throw std::runtime_error("invalid bounded hand hold target, terminal clock or sample count");
  }
  int64_t first = 0, previous = 0, previous_wall = 0;
  for (const auto & receipt : receipts) {
    const auto observed = observe_bounded_hand_effort(receipt);
    if (first == 0) {
      first = observed.stamp_ns;
      if (first < terminal_ros_ns || receipt.received_steady_ns < terminal_steady_ns) {
        throw std::runtime_error("first hand hold evidence predates acknowledged terminal");
      }
    } else if (observed.stamp_ns <= previous || observed.stamp_ns - previous > 150000000 ||
      receipt.observed_steady_ns <= previous_wall || receipt.observed_steady_ns - previous_wall > 150000000)
    {
      throw std::runtime_error("hand hold samples duplicate, reorder or have an excessive gap");
    }
    for (std::size_t i = 0; i < 2; ++i) {
      if (std::abs(receipt.state.reference.positions[i] - target) > 1e-9 ||
        std::abs(receipt.state.reference.velocities[i]) > 1e-8 ||
        std::abs(receipt.state.feedback.positions[i] - target) > .004 ||
        std::abs(receipt.state.feedback.velocities[i]) > .002 ||
        std::abs(observed.reconstructed_feedforward_n[i] - feedforward) > 1e-6)
      {
        throw std::runtime_error("observed target, stationary feedback or derived hand effort differs");
      }
    }
    previous = observed.stamp_ns;
    previous_wall = receipt.observed_steady_ns;
  }
  if (previous - first < 1000000000) {
    throw std::runtime_error("post-terminal hand hold did not reach one simulation second");
  }
}
}  // namespace panda_manipulation_cpp
