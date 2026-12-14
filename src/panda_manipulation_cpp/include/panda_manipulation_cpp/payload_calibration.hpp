#pragma once

#include "panda_manipulation_cpp/execution_scene_readback.hpp"
#include "panda_manipulation_cpp/payload_recovery_admission.hpp"
#include <algorithm>
#include <cmath>

namespace panda_manipulation_cpp
{
inline constexpr const char * native_calibration_policy = "native_measured_attachment_suffix_v1";
inline constexpr const char * native_pose_calibration_policy = "native_measured_attachment_pose_suffix_v2";
inline constexpr double calibration_maximum_rotation = 3.14159265358979323846 / 6.;
inline constexpr double calibration_maximum_observation_rotation = 3.14159265358979323846 / 180.;

inline double calibration_rotation_distance(const Eigen::Matrix3d & first, const Eigen::Matrix3d & second)
{
  const Eigen::Quaterniond a(first), b(second);
  return 2. * std::acos(std::clamp(std::abs(a.normalized().dot(b.normalized())), 0., 1.));
}

inline void calibration_hand_feedback(const RecoveryHandFeedback & value)
{
  recovery_require(value.joint_names == panda_start_joint_names() && value.positions.size() == 9 &&
    value.velocities.size() == 9, "calibration feedback is incomplete");
  for (std::size_t i = 0; i < 9; ++i) {
    recovery_number(value.positions[i]);
    recovery_require(std::abs(recovery_number(value.velocities[i])) <= (i < 7 ? .02 : .002),
      "calibration feedback is moving");
  }
  for (const double age : {value.header_age_s, value.receipt_age_s}) {
    recovery_require(0. <= recovery_number(age) && age <= .15, "calibration feedback is stale");
  }
  // Holding admission is distinct from the unchanged recovery open-hand rule.
  recovery_require(std::abs(value.positions[7] - .024) <= .004 &&
    std::abs(value.positions[8] - .024) <= .004, "calibration feedback is not at the held-object closure");
}

struct PayloadCalibration
{
  Eigen::Isometry3d object_in_hand;
  Eigen::Isometry3d measured_object_world;
  double translation_delta_m;
  double orientation_delta_rad{0.};
};

// Matches Python's translation feedback plus nominal orientation prior. The
// simulator reference removes mounting offset; no measured orientation is used.
inline PayloadCalibration calibrated_attachment(
  const geometry_msgs::msg::Pose & hand_world, const geometry_msgs::msg::Pose & nominal_object_world,
  const geometry_msgs::msg::Pose & nominal_object_in_hand,
  const Eigen::Vector3d & reference_world, const Eigen::Vector3d & measured_world)
{
  const auto hand = readback_pose(hand_world);
  auto object = readback_pose(nominal_object_world);
  const auto nominal = readback_pose(nominal_object_in_hand);
  if (!reference_world.allFinite() || !measured_world.allFinite()) {
    throw std::invalid_argument("calibration world positions are nonfinite");
  }
  object.translation() += measured_world - reference_world;
  const Eigen::Isometry3d local = hand.inverse() * object;
  const double delta = (local.translation() - nominal.translation()).norm();
  if (!std::isfinite(delta) || delta > .02) {
    throw std::invalid_argument("calibration translation exceeds 20 mm admission envelope");
  }
  return {local, object, delta};
}

inline PayloadCalibration calibrated_attachment_pose(
  const geometry_msgs::msg::Pose & hand_base, const geometry_msgs::msg::Pose & nominal_object_base,
  const geometry_msgs::msg::Pose & nominal_object_in_hand,
  const geometry_msgs::msg::Pose & reference_base, const geometry_msgs::msg::Pose & measured_base)
{
  const auto hand = readback_pose(hand_base), nominal = readback_pose(nominal_object_in_hand);
  const auto reference = readback_pose(reference_base), measured = readback_pose(measured_base);
  const auto prior = readback_pose(nominal_object_base);
  Eigen::Isometry3d object = prior;
  object.translation() += measured.translation() - reference.translation();
  object.linear() = measured.linear() * reference.linear().transpose() * prior.linear();
  const Eigen::Isometry3d local = hand.inverse() * object;
  const double delta = (local.translation() - nominal.translation()).norm();
  const double angle = calibration_rotation_distance(object.linear(), prior.linear());
  if (!std::isfinite(delta) || delta > .02) {
    throw std::invalid_argument("calibration translation exceeds 20 mm admission envelope");
  }
  if (!std::isfinite(angle) || angle > calibration_maximum_rotation) {
    throw std::invalid_argument("calibration rotation exceeds 30 degree admission envelope");
  }
  return {local, object, delta, angle};
}

struct CalibrationPoseStabilityDelta
{
  double translation_m;
  double orientation_rad;
};

class CalibrationPoseStabilityRejection : public std::invalid_argument
{
public:
  CalibrationPoseStabilityRejection(): std::invalid_argument("calibration payload moved or rotated during the transaction") {}
};

inline CalibrationPoseStabilityDelta calibration_pose_stability_delta(
  const geometry_msgs::msg::Pose & original, const geometry_msgs::msg::Pose & current)
{
  const auto first = readback_pose(original), second = readback_pose(current);
  return {(first.translation() - second.translation()).norm(),
    calibration_rotation_distance(first.linear(), second.linear())};
}

inline void validate_calibration_pose_stability(
  const geometry_msgs::msg::Pose & original, const geometry_msgs::msg::Pose & current)
{
  const auto delta = calibration_pose_stability_delta(original, current);
  if (delta.translation_m > .002 || delta.orientation_rad > calibration_maximum_observation_rotation)
  {
    throw CalibrationPoseStabilityRejection();
  }
}
}  // namespace panda_manipulation_cpp
