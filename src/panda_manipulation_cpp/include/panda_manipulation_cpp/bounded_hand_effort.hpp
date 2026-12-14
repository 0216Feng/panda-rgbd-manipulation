#pragma once

#include "panda_manipulation_cpp/mtc_execution_contract.hpp"

namespace panda_manipulation_cpp
{
inline const char * bounded_hand_effort_spec_json()
{
  return R"({"policy":"bounded_hand_effort_3n_v2","feedforward_close_n":-3.0,"feedforward_open_n":0.0,"pid_output_min_n":-17.0,"pid_output_max_n":17.0,"total_effort_limit_n":20.0,"controller_version":"4.39.0","pid_library_version":"4.10.0","command_interface":"effort","interpolation_method":"splines","positions_changed":true,"target_positions_changed":false,"timings_changed":true,"first_time_s":0.0,"last_time_s":2.0,"motion_duration_s":2.0,"tolerances_changed":false,"contact_force_measured":false,"initialization_changed":true,"initialization_policy":"explicit_controller_reference_at_zero","interpolate_from_desired_state":false,"measured_feedback_admission_required":true,"maximum_reference_feedback_delta_m":0.004,"runtime_admission_required":true,"controller_hold_readback_required":true})";
}

inline control_msgs::action::FollowJointTrajectory::Goal bounded_hand_effort_goal(
  const std::vector<double> & measured_fingers, double target, double previous_feedforward,
  const std::vector<double> & previous_reference, bool quintic_release=false)
{
  if (!std::isfinite(previous_feedforward) || (previous_feedforward != 0. && previous_feedforward != -3.)) {
    throw std::runtime_error("previous feedforward must be an acknowledged zero or -3 N command");
  }
  shared_hand_execution_goal(measured_fingers, target);
  auto goal = shared_hand_execution_goal(previous_reference, target);
  for (std::size_t i = 0; i < 2; ++i) {
    if (std::abs(measured_fingers[i]-previous_reference[i]) > .004) {
      throw std::runtime_error("previous reference differs from measured endpoint tolerance");
    }
  }
  goal.trajectory.points.front().time_from_start.nanosec = 0;
  goal.trajectory.points.back().time_from_start.nanosec = 0;
  goal.trajectory.points.front().effort = {previous_feedforward, previous_feedforward};
  goal.trajectory.points.back().effort = std::vector<double>(2, target == .024 ? -3. : 0.);
  if (quintic_release) {
    if (target!=.035 || previous_feedforward!=-3.) {
      throw std::runtime_error("quintic release requires the acknowledged closed hold");
    }
    for (auto & point:goal.trajectory.points) {
      point.velocities={0.,0.};
      point.accelerations={0.,0.};
    }
  }
  return goal;
}

inline bool bounded_hand_effort_output(double pid_output, double feedforward)
{
  return std::isfinite(pid_output) && std::isfinite(feedforward) &&
         pid_output >= -17. && pid_output <= 17. && feedforward >= -3. && feedforward <= 0. &&
         std::abs(pid_output + feedforward) <= 20.;
}

inline std::vector<std::vector<double>> bounded_hand_reference_samples(
  const std::vector<double> & measured, const std::vector<double> & previous_reference, double target)
{
  shared_hand_audit_samples(measured, target);
  bounded_hand_effort_goal({measured[7], measured[8]}, target, 0., previous_reference);
  std::vector<std::vector<double>> samples{measured};
  for (const auto & endpoint : {previous_reference, std::vector<double>{target, target}}) {
    const auto start = samples.back();
    const auto intervals = static_cast<std::size_t>(std::max(1., std::ceil(
      std::max(std::abs(start[7]-endpoint[0]), std::abs(start[8]-endpoint[1]))/.001)));
    for (std::size_t index = 1; index <= intervals; ++index) {
      auto point = measured;
      for (std::size_t finger = 0; finger < 2; ++finger) {
        point[7+finger] = index == intervals ? endpoint[finger] :
          start[7+finger] + (endpoint[finger]-start[7+finger])*index/intervals;
      }
      samples.push_back(std::move(point));
    }
  }
  return samples;
}

inline const char * bounded_hand_reference_audit_policy()
{
  return "hand_reference_feedback_envelope_v1";
}
}  // namespace panda_manipulation_cpp
