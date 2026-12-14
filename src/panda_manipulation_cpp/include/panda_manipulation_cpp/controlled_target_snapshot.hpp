#pragma once

#include <rapidjson/document.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline void validate_controlled_target(const std::string & text, const std::vector<double> & xyz)
{
  if (text.empty() || text.size() > 200000 || xyz.size() != 3)
  {throw std::invalid_argument("controlled target envelope or position bound differs");}
  rapidjson::Document data;
  // Default parsing can lose one ULP before the exact source-value comparison.
  data.Parse<rapidjson::kParseFullPrecisionFlag>(text.c_str());
  auto require = [](bool valid) {
      if (!valid) {throw std::invalid_argument("controlled target provenance or exact position differs");}
    };
  require(!data.HasParseError() && data.IsObject() && data.HasMember("snapshot_id") && data["snapshot_id"].IsString() &&
    data.HasMember("body") && data["body"].IsObject());
  const std::string id = data["snapshot_id"].GetString();
  require(id.size()==64 && std::all_of(id.begin(), id.end(), [](char c) {return (c>='0' && c<='9')||(c>='a' && c<='f');}));
  const auto & body=data["body"];
  require(body.HasMember("policy") && body["policy"].IsString() &&
    std::string(body["policy"].GetString())=="controlled_rgbd_target_snapshot_v1" &&
    body.HasMember("source") && body["source"].IsString() && std::string(body["source"].GetString())=="captured_rgbd_markerless" &&
    body.HasMember("fresh_detection_claimed") && body["fresh_detection_claimed"].IsBool() && !body["fresh_detection_claimed"].GetBool() &&
    body.HasMember("samples") && body["samples"].IsArray() && body["samples"].Size()==10 &&
    body.HasMember("selected_pose") && body["selected_pose"].IsObject());
  const auto & pose=body["selected_pose"];
  require(pose.HasMember("frame_id") && pose["frame_id"].IsString() && std::string(pose["frame_id"].GetString())=="panda_link0" &&
    pose.HasMember("position") && pose["position"].IsObject());
  const auto & position=pose["position"];
  const auto & last=body["samples"][9];
  require(last.IsObject() && last.HasMember("pose") && last["pose"].IsObject() &&
    last["pose"].HasMember("position") && last["pose"]["position"].IsObject());
  const auto & actual=last["pose"]["position"];
  const char * keys[] = {"x","y","z"};
  for (std::size_t i=0; i<3; ++i) {
    require(position.HasMember(keys[i]) && position[keys[i]].IsNumber() && std::isfinite(xyz[i]) &&
      actual.HasMember(keys[i]) && actual[keys[i]].IsNumber() && actual[keys[i]].GetDouble()==xyz[i] &&
      position[keys[i]].GetDouble()==xyz[i]);
  }
}
}
