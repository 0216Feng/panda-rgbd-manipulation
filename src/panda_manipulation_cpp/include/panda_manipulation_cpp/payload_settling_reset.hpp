#pragma once

#include "panda_manipulation_cpp/payload_settling.hpp"
#include <optional>
#include <string>

namespace panda_manipulation_cpp
{
inline constexpr const char * payload_settling_reset_policy = "shared_payload_settling_reset_v2";

struct PayloadSettlingResetObservation
{
  PayloadSettlingObservation observation;
  bool ready;
  std::string reset_reason;
  std::size_t segment;
  bool accepted;
};

// Admission-only core: no controller command may be issued from a waiting state.
class PayloadSettlingResetWindow
{
public:
  explicit PayloadSettlingResetWindow(double began)
  : began_(recovery_number(began)), window_(began_) {}

  bool observe(const RecoveryPoseSample & sample, const RecoveryHandFeedback & feedback, double at)
  {
    recovery_require(!accepted_ && !failed_, "settling reset window is terminal");
    try {
      return add(sample, feedback, at);
    } catch (const std::exception & error) {
      failed_ = true;
      failure_reason_ = error.what();
      throw;
    }
  }

  bool accepted() const {return accepted_;}
  bool failed() const {return failed_;}
  double began() const {return began_;}
  std::size_t reset_count() const {return reset_count_;}
  std::optional<std::size_t> active_start() const {return active_start_;}
  const std::string & failure_reason() const {return failure_reason_;}
  const std::vector<PayloadSettlingResetObservation> & observations() const {return observations_;}
  void reject(const std::string & reason)
  {
    recovery_require(!accepted_, "cannot reject accepted settling reset window");
    failed_ = true;
    failure_reason_ = reason;
  }

private:
  bool add(const RecoveryPoseSample & sample, const RecoveryHandFeedback & feedback, double at)
  {
    recovery_number(at);
    recovery_require(0. <= at-began_ && at-began_ <= 2., "settling reset observation outside deadline");
    recovery_require(observations_.size() < 128, "settling reset observation capacity exceeded");
    recovery_require(sample.sequence > 0 && sample.pose.frame_id == "world" &&
      0. <= at-recovery_number(sample.received_monotonic_s) && at-sample.received_monotonic_s <= .15,
      "settling reset sample identity/freshness differs");
    readback_pose(sample.pose.pose);
    recovery_require(feedback.joint_names == panda_start_joint_names() &&
      feedback.positions.size() == 9 && feedback.velocities.size() == 9,
      "settling reset feedback is incomplete");
    for (std::size_t i = 0; i < 9; ++i) {
      recovery_number(feedback.positions[i]);
      recovery_number(feedback.velocities[i]);
    }
    for (const double age : {feedback.header_age_s, feedback.receipt_age_s}) {
      recovery_require(0. <= recovery_number(age) && age <= .15,
        "settling reset feedback is stale or not holding");
    }
    recovery_require(std::abs(feedback.positions[7]-.024) <= .004 &&
      std::abs(feedback.positions[8]-.024) <= .004, "settling reset feedback is stale or not holding");
    if (!observations_.empty()) {
      const auto & previous = observations_.back().observation;
      recovery_require(at >= previous.observed_monotonic_s && sample.sequence >= previous.sample.sequence &&
        sample.received_monotonic_s >= previous.sample.received_monotonic_s &&
        (sample.sequence != previous.sample.sequence ||
        (sample.received_monotonic_s == previous.sample.received_monotonic_s && sample.pose.pose == previous.sample.pose.pose)),
        "settling reset sample/time is reordered or relabelled");
    }
    std::string reason;
    for (std::size_t i = 0; i < 9; ++i) {
      if (std::abs(feedback.velocities[i]) > (i < 7 ? .02 : .002)) {reason = "finite_speed";}
    }
    if (reason.empty() && !window_.observations().empty()) {
      for (std::size_t i = 0; i < 9; ++i) {
        if (std::abs(feedback.positions[i]-window_.observations().front().feedback.positions[i]) >
          (i < 7 ? .001 : .0001)) {reason = "finite_position_drift";}
      }
    }
    if (!reason.empty()) {
      if (!window_.observations().empty()) {++reset_count_;}
      window_ = PayloadSettlingWindow(began_);
      active_start_.reset();
    } else {
      if (!active_start_) {active_start_ = observations_.size();}
      accepted_ = window_.observe(sample, feedback, at);
    }
    observations_.push_back({{sample, feedback, at}, reason.empty(), reason, reset_count_, accepted_});
    return accepted_;
  }

  double began_;
  PayloadSettlingWindow window_;
  bool accepted_{false};
  bool failed_{false};
  std::size_t reset_count_{0};
  std::optional<std::size_t> active_start_;
  std::string failure_reason_;
  std::vector<PayloadSettlingResetObservation> observations_;
};
}  // namespace panda_manipulation_cpp
