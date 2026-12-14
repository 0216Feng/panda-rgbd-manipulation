#pragma once

#include "panda_manipulation_cpp/payload_calibration.hpp"
#include <set>
#include <vector>

namespace panda_manipulation_cpp
{
inline constexpr const char * payload_settling_policy = "shared_payload_settling_v1";
inline constexpr double payload_settling_rotation = 3.14159265358979323846 / 720.;

struct PayloadSettlingObservation
{
  RecoveryPoseSample sample;
  RecoveryHandFeedback feedback;
  double observed_monotonic_s;
};

class PayloadSettlingWindow
{
public:
  explicit PayloadSettlingWindow(double began) : began_(recovery_number(began)) {}

  bool observe(const RecoveryPoseSample & sample, const RecoveryHandFeedback & feedback, double at)
  {
    recovery_number(at);
    recovery_require(!accepted_ && 0. <= at-began_ && at-began_ <= 2., "settling observation outside active deadline");
    recovery_require(observations_.size() < 128, "settling observation capacity exceeded");
    recovery_require(sample.sequence > 0 && sample.pose.frame_id == "world" &&
      0. <= at-recovery_number(sample.received_monotonic_s) && at-sample.received_monotonic_s <= .15,
      "settling sample identity/freshness differs");
    readback_pose(sample.pose.pose);
    calibration_hand_feedback(feedback);
    if (!observations_.empty()) {
      const auto & previous = observations_.back();
      recovery_require(at >= previous.observed_monotonic_s && sample.sequence >= previous.sample.sequence &&
        sample.received_monotonic_s >= previous.sample.received_monotonic_s &&
        (sample.sequence != previous.sample.sequence ||
        (sample.received_monotonic_s == previous.sample.received_monotonic_s && sample.pose.pose == previous.sample.pose.pose)),
        "settling sample/time is reordered or relabelled");
      for (std::size_t i = 0; i < 9; ++i) {
        recovery_require(std::abs(feedback.positions[i]-observations_.front().feedback.positions[i]) <=
          (i < 7 ? .001 : .0001), "settling robot moved while holding");
      }
    }
    observations_.push_back({sample, feedback, at});
    if (at-began_ < 1.) {return false;}
    const double cutoff = sample.received_monotonic_s-.3;
    std::size_t anchor = observations_.size();
    for (std::size_t i = 0; i < observations_.size(); ++i) {
      if (observations_[i].sample.received_monotonic_s <= cutoff) {anchor = i;}
    }
    if (anchor == observations_.size()) {return false;}
    std::set<uint64_t> sequences;
    const auto reference = readback_pose(observations_[anchor].sample.pose.pose);
    for (std::size_t i = anchor; i < observations_.size(); ++i) {
      const auto & row = observations_[i];
      sequences.insert(row.sample.sequence);
      if (i > anchor && row.sample.received_monotonic_s-observations_[i-1].sample.received_monotonic_s > .15) {return false;}
      const auto pose = readback_pose(row.sample.pose.pose);
      if ((pose.translation()-reference.translation()).norm() > .0005 ||
        calibration_rotation_distance(pose.linear(), reference.linear()) > payload_settling_rotation) {return false;}
    }
    accepted_ = sequences.size() >= 4;
    return accepted_;
  }

  bool accepted() const {return accepted_;}
  double began() const {return began_;}
  const std::vector<PayloadSettlingObservation> & observations() const {return observations_;}

private:
  double began_;
  bool accepted_{false};
  std::vector<PayloadSettlingObservation> observations_;
};

inline void validate_settling_bridge(const PayloadSettlingObservation & last,
  const RecoveryPoseSample & sample, const RecoveryHandFeedback & feedback, double at)
{
  calibration_hand_feedback(last.feedback);
  calibration_hand_feedback(feedback);
  recovery_require(recovery_number(at) >= last.observed_monotonic_s && sample.pose.frame_id == "world" &&
    sample.sequence >= last.sample.sequence && sample.received_monotonic_s >= last.sample.received_monotonic_s &&
    0. <= at-recovery_number(sample.received_monotonic_s) && at-sample.received_monotonic_s <= .15,
    "settling-to-calibration measurement changed or became stale");
  const auto before = readback_pose(last.sample.pose.pose), after = readback_pose(sample.pose.pose);
  recovery_require((after.translation()-before.translation()).norm() <= .0005 &&
    calibration_rotation_distance(before.linear(), after.linear()) <= payload_settling_rotation,
    "settling-to-calibration payload moved or rotated");
  for (std::size_t i = 0; i < 9; ++i) {
    recovery_require(std::abs(feedback.positions[i]-last.feedback.positions[i]) <= (i < 7 ? .001 : .0001),
      "settling-to-calibration robot moved");
  }
}
}  // namespace panda_manipulation_cpp
