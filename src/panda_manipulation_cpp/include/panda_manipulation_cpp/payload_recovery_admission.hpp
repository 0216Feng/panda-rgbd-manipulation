#pragma once

#include "panda_manipulation_cpp/execution_scene_readback.hpp"
#include "panda_manipulation_cpp/measured_start_state.hpp"
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace panda_manipulation_cpp
{
inline const char * payload_recovery_admission_spec_json()
{
  return R"({"policy":"failed_lift_world_recovery_v1","frame":"world","sample_count":10,"minimum_window_s":0.2,"maximum_window_s":1.0,"maximum_sample_gap_s":0.1,"maximum_age_s":0.15,"maximum_wait_s":3.0,"maximum_position_spread_m":0.001,"maximum_orientation_spread_rad":0.017453292519943295,"maximum_reference_translation_m":0.1,"maximum_support_height_error_m":0.005,"maximum_reference_rotation_rad":0.08726646259971647,"maximum_tilt_rad":0.08726646259971647,"open_target_m":0.035,"collision_policy_modified":false})";
}

struct RecoveryPose
{
  std::string frame_id;
  geometry_msgs::msg::Pose pose;
  bool operator==(const RecoveryPose & other) const {return frame_id == other.frame_id && pose == other.pose;}
};
struct RecoveryPoseSample
{
  std::uint64_t sequence{0};
  double received_monotonic_s{0.};
  RecoveryPose pose;
};
struct RecoveryHandFeedback
{
  std::vector<std::string> joint_names;
  std::vector<double> positions, velocities;
  double header_age_s{0.}, receipt_age_s{0.};
  bool operator==(const RecoveryHandFeedback & other) const
  {
    return joint_names == other.joint_names && positions == other.positions && velocities == other.velocities &&
           header_age_s == other.header_age_s && receipt_age_s == other.receipt_age_s;
  }
};
struct RecoveryOpenResult
{
  std::string stage;
  int action_status{0}, error_code{-1};
  bool success{false}, action_failure_promoted{true};
  RecoveryHandFeedback measured_feedback;
  bool operator==(const RecoveryOpenResult & other) const
  {
    return stage == other.stage && action_status == other.action_status && error_code == other.error_code &&
           success == other.success && action_failure_promoted == other.action_failure_promoted &&
           measured_feedback == other.measured_feedback;
  }
};
struct RecoveryReleasedContacts
{
  double received_monotonic_s{0.};
  std::vector<std::string> left, right;
};
struct RecoveryAdmissionEvidence
{
  double opened_monotonic_s{0.}, admitted_monotonic_s{0.};
  RecoveryOpenResult open_result;
  RecoveryHandFeedback hand_feedback;
  RecoveryPose reference_pose;
  RecoveryReleasedContacts released_contacts;
  std::vector<RecoveryPoseSample> samples;
};

inline void recovery_require(bool valid, const char * reason)
{
  if (!valid) {throw std::invalid_argument(reason);}
}
inline double recovery_number(double value)
{
  recovery_require(std::isfinite(value), "recovery value is not finite numeric data");
  return value;
}
inline Eigen::Isometry3d recovery_pose(const RecoveryPose & value)
{
  recovery_require(value.frame_id == "world", "recovery measurement must be world-frame data");
  return readback_pose(value.pose);
}
inline double recovery_rotation_distance(const RecoveryPose & first, const RecoveryPose & second)
{
  recovery_pose(first);
  recovery_pose(second);
  const auto & a = first.pose.orientation;
  const auto & b = second.pose.orientation;
  Eigen::Quaterniond q(a.w, a.x, a.y, a.z), r(b.w, b.x, b.y, b.z);
  q.normalize();
  r.normalize();
  return 2. * std::acos(std::clamp(std::abs(q.dot(r)), 0., 1.));
}
inline void recovery_hand_feedback(const RecoveryHandFeedback & value, double maximum_age)
{
  recovery_require(value.joint_names == panda_start_joint_names() && value.positions.size() == 9 &&
    value.velocities.size() == 9, "recovery hand feedback is incomplete");
  for (std::size_t index = 0; index < 9; ++index) {
    recovery_number(value.positions[index]);
    recovery_require(std::abs(recovery_number(value.velocities[index])) <= (index < 7 ? .02 : .002),
      "recovery hand feedback is moving");
  }
  for (double age : {value.header_age_s, value.receipt_age_s}) {
    recovery_require(recovery_number(age) >= 0. && age <= maximum_age, "recovery hand feedback is stale");
  }
  recovery_require(std::abs(value.positions[7] - .035) <= .004 && std::abs(value.positions[8] - .035) <= .004,
    "recovery hand feedback is not open");
}

inline std::vector<std::string> recovery_admission_errors(const RecoveryAdmissionEvidence & evidence)
{
  try {
    const double opened = recovery_number(evidence.opened_monotonic_s);
    const double now = recovery_number(evidence.admitted_monotonic_s);
    recovery_require(0. < opened && opened < now && now <= opened + 3.,
      "recovery observation exceeded its wall deadline");
    const auto & result = evidence.open_result;
    recovery_require(result.stage == "gripper_recovery_open" && result.action_status == 4 && result.error_code == 0 &&
      result.success && !result.action_failure_promoted, "recovery requires strict terminal open success");
    recovery_hand_feedback(result.measured_feedback, .5);
    recovery_hand_feedback(evidence.hand_feedback, .15);
    const auto & contacts = evidence.released_contacts;
    const double received = recovery_number(contacts.received_monotonic_s);
    recovery_require(opened < received && received <= now && now - received <= .15 &&
      contacts.left.empty() && contacts.right.empty(), "fresh bilateral no-contact evidence is required after opening");
    recovery_require(evidence.samples.size() == 10, "ten distinct measured recovery poses are required");
    double previous_clock = opened;
    std::uint64_t previous_sequence = 0;
    for (const auto & sample : evidence.samples) {
      const double time = recovery_number(sample.received_monotonic_s);
      recovery_require(opened < time && time <= now && sample.sequence > previous_sequence && time > previous_clock,
        "recovery sample identity or ordering differs");
      if (previous_sequence) {
        recovery_require(time - previous_clock <= .1, "recovery sample gap is too large");
      }
      recovery_pose(sample.pose);
      previous_clock = time;
      previous_sequence = sample.sequence;
    }
    const double window = previous_clock - evidence.samples.front().received_monotonic_s;
    recovery_require(.2 <= window && window <= 1. && now - previous_clock <= .15,
      "recovery observation window is stale or too short");
    const auto reference = recovery_pose(evidence.reference_pose);
    const auto & final = evidence.samples.back().pose;
    const auto last = recovery_pose(final);
    constexpr double one_degree = 0.017453292519943295;
    constexpr double five_degrees = 0.08726646259971647;
    for (const auto & sample : evidence.samples) {
      const auto measured = recovery_pose(sample.pose);
      recovery_require((measured.translation() - reference.translation()).norm() <= .1 &&
        std::abs(measured.translation().z() - reference.translation().z()) <= .005 &&
        recovery_rotation_distance(evidence.reference_pose, sample.pose) <= five_degrees,
        "recovery object moved outside the support/reference envelope");
      const auto & raw = sample.pose.pose.orientation;
      Eigen::Quaterniond q(raw.w, raw.x, raw.y, raw.z);
      q.normalize();
      const double tilt = std::acos(std::clamp(1. - 2. * (q.x() * q.x() + q.y() * q.y()), -1., 1.));
      recovery_require(tilt <= five_degrees, "recovery object is not upright");
      recovery_require((measured.translation() - last.translation()).norm() <= .001 &&
        recovery_rotation_distance(sample.pose, final) <= one_degree, "recovery object has not settled");
    }
    return {};
  } catch (const std::exception & error) {return {error.what()};}
}

inline RecoveryPose admitted_recovery_scene_pose(const RecoveryAdmissionEvidence & evidence, double now)
{
  const auto errors = recovery_admission_errors(evidence);
  if (!errors.empty()) {throw std::invalid_argument(errors.front());}
  recovery_require(recovery_number(now) >= evidence.admitted_monotonic_s && now - evidence.admitted_monotonic_s <= .15,
    "recovery admission is stale at the scene transaction");
  auto result = evidence.samples.back().pose;
  auto & q = result.pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  q.x /= norm;
  q.y /= norm;
  q.z /= norm;
  q.w /= norm;
  return result;
}

inline std::vector<std::string> unchanged_recovery_release_errors(
  const RecoveryAdmissionEvidence & before, const RecoveryAdmissionEvidence & after)
{
  auto errors = recovery_admission_errors(before);
  const auto second = recovery_admission_errors(after);
  errors.insert(errors.end(), second.begin(), second.end());
  if (!errors.empty()) {return errors;}
  if (before.opened_monotonic_s != after.opened_monotonic_s || !(before.open_result == after.open_result) ||
    !(before.reference_pose == after.reference_pose) || after.admitted_monotonic_s < before.admitted_monotonic_s)
  {return {"recovery release/reference identity changed during scene update"};}
  if ((recovery_pose(before.samples.back().pose).translation() -
    recovery_pose(after.samples.back().pose).translation()).norm() > .001 ||
    recovery_rotation_distance(before.samples.back().pose, after.samples.back().pose) > 0.017453292519943295)
  {return {"recovery object changed during scene update"};}
  return {};
}

// Receipt clocks are explicit. This buffer does not invent sensor acquisition stamps.
class RecoveryMeasurements
{
public:
  void observe_pose(const RecoveryPose & value, double receipt)
  {
    recovery_pose(value);
    recovery_require(recovery_number(receipt) > 0. && (samples_.empty() || receipt > samples_.back().received_monotonic_s),
      "recovery pose receipt clock is invalid or reversed");
    recovery_require(sequence_ < std::numeric_limits<std::uint64_t>::max(), "recovery sample sequence overflow");
    if (!reference_) {reference_ = value;}
    samples_.push_back({++sequence_, receipt, value});
    if (samples_.size() > 32) {samples_.pop_front();}
  }
  void observe_contacts(const std::vector<std::string> & left, const std::vector<std::string> & right, double receipt)
  {
    recovery_require(recovery_number(receipt) > 0. && (!contacts_ || receipt > contacts_->received_monotonic_s),
      "recovery contact receipt is malformed or reversed");
    for (const auto * names : {&left, &right}) {
      recovery_require(std::all_of(names->begin(), names->end(), [](const auto & name) {return !name.empty();}),
        "recovery contact identity is malformed");
    }
    contacts_ = RecoveryReleasedContacts{receipt, left, right};
  }
  RecoveryAdmissionEvidence admission(const RecoveryOpenResult & open, const RecoveryHandFeedback & feedback,
    double opened, double now) const
  {
    recovery_require(reference_.has_value() && contacts_.has_value(), "recovery physical observations missing");
    RecoveryAdmissionEvidence result{opened, now, open, feedback, *reference_, *contacts_, {}};
    for (const auto & sample : samples_) {
      if (sample.received_monotonic_s > opened) {result.samples.push_back(sample);}
    }
    if (result.samples.size() > 10) {result.samples.erase(result.samples.begin(), result.samples.end() - 10);}
    const auto errors = recovery_admission_errors(result);
    if (!errors.empty()) {throw std::invalid_argument(errors.front());}
    return result;
  }
  std::size_t sample_count() const {return samples_.size();}
  RecoveryPoseSample latest_pose() const
  {
    recovery_require(!samples_.empty(), "physical payload pose observation missing");
    return samples_.back();
  }
  RecoveryPose reference_pose() const
  {
    recovery_require(reference_.has_value(), "physical payload reference observation missing");
    return *reference_;
  }
private:
  std::uint64_t sequence_{0};
  std::optional<RecoveryPose> reference_;
  std::optional<RecoveryReleasedContacts> contacts_;
  std::deque<RecoveryPoseSample> samples_;
};
}  // namespace panda_manipulation_cpp
