#pragma once
#include "panda_manipulation_cpp/payload_calibration.hpp"
#include "panda_manipulation_cpp/computation_budget.hpp"

namespace panda_manipulation_cpp
{
inline constexpr const char * calibration_refresh_policy = "native_unapplied_suffix_refresh_v1";

inline void validate_refresh_hold(const RecoveryHandFeedback & reference, const RecoveryHandFeedback & current)
{
  calibration_hand_feedback(reference);calibration_hand_feedback(current);
  for (std::size_t i=0;i<9;++i) {
    if (std::abs(reference.positions[i]-current.positions[i])>(i<7 ? .001 : .0001)) {
      throw std::invalid_argument("robot changed across native calibration refresh");
    }
  }
}

// Only the caller's pre-application planning transaction belongs in this scope.
template<class Plan, class Discard>
auto plan_with_calibration_refresh(ComputationBudget & budget, Plan plan, Discard discard)
{
  for (unsigned attempt = 0; ; ++attempt) {
    try {return plan();}
    catch (const CalibrationPoseStabilityRejection &) {
      if (attempt != 0) {throw;}
      const double remaining = budget.admit("native_calibration_refresh");
      discard(remaining);
    }
  }
}
}
