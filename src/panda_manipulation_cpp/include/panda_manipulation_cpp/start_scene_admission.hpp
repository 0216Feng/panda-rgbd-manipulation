#pragma once

#include "panda_manipulation_cpp/measured_start_state.hpp"
#include <rapidjson/document.h>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline void validate_start_scene_admission(const std::string & text,
  const std::vector<double> & measured, const std::string & description_sha,
  const std::string & semantic_sha, const std::string & world_sha, std::int64_t ros_now_ns, double steady_now_s)
{
  rapidjson::Document value;
  value.Parse<rapidjson::kParseFullPrecisionFlag>(text.c_str());
  auto fail = [](bool ok, const std::string & field) {
    if (!ok) {throw std::runtime_error("shared start/scene admission readback differs: " + field);}
  };
  fail(!value.HasParseError() && value.IsObject(), "JSON object");
  auto member = [&](const rapidjson::Value & object, const char * key) -> const rapidjson::Value & {
    fail(object.IsObject() && object.HasMember(key), std::string("missing ") + key);
    return object[key];
  };
  auto boolean = [&](const rapidjson::Value & object, const char * key, bool expected) {
    const auto & v = member(object,key); fail(v.IsBool() && v.GetBool()==expected, key);
  };
  auto string = [&](const rapidjson::Value & object, const char * key, const std::string & expected) {
    const auto & v = member(object,key); fail(v.IsString() && v.GetString()==expected, key);
  };
  string(value,"policy","shared_start_scene_admission_v1");
  boolean(value,"verified",true); boolean(value,"motion_commanded",false);
  string(value,"robot_description_sha256",description_sha);
  string(value,"robot_description_semantic_sha256",semantic_sha);
  string(value,"world_sha256",world_sha);
  const auto & budget = member(value,"wall_elapsed_s");
  fail(budget.IsNumber() && std::isfinite(budget.GetDouble()) && budget.GetDouble()>=0. && budget.GetDouble()<=2., "wall_elapsed_s");
  const auto & components = member(value,"requested_scene_components");
  fail(components.IsInt() && components.GetInt()==1023, "requested_scene_components");
  const auto & joint = member(value,"joint_state");
  boolean(joint,"positions_rewritten",false); boolean(joint,"timestamps_rewritten",false);
  const auto & names = member(joint,"names");
  const auto & positions = member(joint,"positions");
  const auto & velocities = member(joint,"velocities");
  fail(names.IsArray() && names.Size()==9 && positions.IsArray() && positions.Size()==9 &&
       velocities.IsArray() && velocities.Size()==9 && measured.size()==9, "joint array sizes");
  const auto expected_names = panda_start_joint_names();
  const std::vector<double> home{0.,-.785,0.,-2.356,0.,1.571,.785,.04,.04};
  for (rapidjson::SizeType i=0; i<9; ++i) {
    fail(names[i].IsString() && names[i].GetString()==expected_names[i] && positions[i].IsNumber() && velocities[i].IsNumber(),
      "joint types/names: " + expected_names[i]);
    const double p=positions[i].GetDouble(), v=velocities[i].GetDouble(), limit=i<7?.0005:.00005;
    fail(std::isfinite(p) && std::isfinite(v) && std::isfinite(measured[i]) &&
         std::abs(p-home[i])<=limit && std::abs(p-measured[i])<=limit && std::abs(v)<=(i<7?.02:.002),
      "joint envelope: " + expected_names[i]);
  }
  for (const char * key : {"header_age_s","receipt_age_s"}) {
    const auto & age=member(joint,key);
    fail(age.IsNumber() && std::isfinite(age.GetDouble()) && age.GetDouble()>=0. && age.GetDouble()<=.5, key);
  }
  const auto & stamp=member(joint,"stamp_ns");
  fail(stamp.IsInt64() && stamp.GetInt64()>0, "stamp_ns");
  const auto & receipt=member(joint,"received_monotonic_s");
  fail(receipt.IsNumber(), "received_monotonic_s");
  // Compare original ROS nanoseconds, without a floating-point future-time artifact.
  fail(ros_now_ns >= stamp.GetInt64() && ros_now_ns - stamp.GetInt64() <= 500000000,
    "transport header freshness: now_ns=" + std::to_string(ros_now_ns) +
    ", stamp_ns=" + std::to_string(stamp.GetInt64()));
  const double receipt_age=steady_now_s-receipt.GetDouble();
  fail(std::isfinite(receipt_age) && receipt_age>=0. && receipt_age<=.5, "transport receipt freshness");
  const auto & scene=member(value,"active_scene");
  boolean(scene,"raw_geometry_rounded",false);
  string(scene,"target_scope","absent_before_task_insertion");
  fail(member(scene,"signature").IsObject(), "active_scene.signature");
  const auto & hash=member(scene,"signature_sha256");
  fail(hash.IsString() && hash.GetStringLength()==64, "active_scene.signature_sha256");
}
}  // namespace panda_manipulation_cpp
