#pragma once

#include "panda_manipulation_cpp/payload_recovery_admission.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include <rapidjson/document.h>

namespace panda_manipulation_cpp
{
inline bool native_recovery_acknowledged(const std::string & text, double opened)
{
  // Transport admission only: the collector validates the raw stationary window;
  // native joint feedback is independently checked throughout the bounded wait.
  if (text.empty() || text.size() > 500000 || !std::isfinite(opened) || opened <= 0.) {return false;}
  rapidjson::Document value;
  value.Parse(text.c_str(), text.size());
  if (value.HasParseError() || !value.IsObject()) {return false;}
  std::set<std::string> keys;
  for (auto member = value.MemberBegin(); member != value.MemberEnd(); ++member) {
    if (!keys.insert(member->name.GetString()).second) {return false;}
  }
  if (keys != std::set<std::string>{"policy", "opened_monotonic_s", "stationarity"} ||
    !value["policy"].IsString() || std::string(value["policy"].GetString()) != "native_failed_lift_recovery_v1" ||
    !value["opened_monotonic_s"].IsNumber() || value["opened_monotonic_s"].GetDouble() != opened ||
    !value["stationarity"].IsObject()) {return false;}
  const auto & report = value["stationarity"];
  keys.clear();
  for (auto member = report.MemberBegin(); member != report.MemberEnd(); ++member) {
    if (!keys.insert(member->name.GetString()).second) {return false;}
  }
  for (const auto * key : {"final_state", "errors", "execution_modified", "elapsed_s", "latest_receipt_age_s"}) {
    if (!report.HasMember(key)) {return false;}
  }
  return report["final_state"].IsString() && std::string(report["final_state"].GetString()) == "SUCCESS" &&
    report["errors"].IsArray() && report["errors"].Empty() && report["execution_modified"].IsBool() &&
    !report["execution_modified"].GetBool() && report["elapsed_s"].IsNumber() &&
    1. <= report["elapsed_s"].GetDouble() && report["elapsed_s"].GetDouble() <= 2. &&
    report["latest_receipt_age_s"].IsNumber() && 0. <= report["latest_receipt_age_s"].GetDouble() &&
    report["latest_receipt_age_s"].GetDouble() <= .5;
}

inline const char * native_world_pose_projection_policy()
{
  return "moveit_eigen_world_pose_projection_v1";
}

inline RecoveryPose native_world_pose_projection(const RecoveryPose & canonical)
{
  recovery_pose(canonical);
  Eigen::Isometry3d transform;
  tf2::fromMsg(canonical.pose, transform);
  return {canonical.frame_id, tf2::toMsg(transform)};
}

inline const char * native_lift_probe_spec_json()
{
  return R"({"policy":"native_measured_lift_probe_v1","probe_distance_m":0.03,"minimum_object_lift_m":0.015,"settle_wall_s":0.5,"maximum_pose_age_s":0.15,"maximum_preclose_drift_m":0.002,"admission_sample_period_s":0.03,"maximum_attempts":0,"controller_failure_promoted":false,"task_failure_promoted":false,"reapproach_implemented":false,"native_runtime_recovery_completed":false})";
}

inline double native_probe_delta(const RecoveryPoseSample & initial, const RecoveryPoseSample & current,
  double started, double evaluated)
{
  recovery_require(0. < recovery_number(started) && started < recovery_number(evaluated),
    "physical probe clocks differ");
  for (const auto & sample : {initial, current}) {
    recovery_pose(sample.pose);
    recovery_require(sample.sequence > 0, "physical probe sample identity missing");
  }
  recovery_require(0. <= started - recovery_number(initial.received_monotonic_s) &&
    started - initial.received_monotonic_s <= .15 &&
    0. <= evaluated - recovery_number(current.received_monotonic_s) &&
    evaluated - current.received_monotonic_s <= .15 && current.sequence > initial.sequence &&
    current.received_monotonic_s > initial.received_monotonic_s,
    "physical probe needs distinct fresh forward-time world measurements");
  return current.pose.pose.position.z - initial.pose.pose.position.z;
}

inline std::vector<std::string> native_probe_motions(const std::vector<std::string> & nominal, bool enabled)
{
  recovery_require(nominal.size() == 10 && nominal[3] == "close gripper" && nominal[4] == "lift object",
    "native nominal motion contract differs");
  auto result = nominal;
  if (enabled) {result.insert(result.begin() + 4, "cartesian_grasp_probe");}
  return result;
}
}  // namespace panda_manipulation_cpp
