#pragma once
#include "panda_manipulation_cpp/endpoint_fk.hpp"
#include <rapidjson/document.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace panda_manipulation_cpp
{
// Call only after validate_start_scene_admission has checked joint ordering and raw model identity.
inline std::array<double,2> check_admission_fk(const std::string & json,const std::string & urdf)
{
  rapidjson::Document d;
  d.Parse<rapidjson::kParseFullPrecisionFlag>(json.c_str());
  if (d.HasParseError() || !d.IsObject() || !d.HasMember("joint_state") || !d["joint_state"].IsObject() ||
      !d.HasMember("endpoint_fk") || !d["endpoint_fk"].IsObject()) {throw std::runtime_error("missing measured FK");}
  const auto & j=d["joint_state"]; const auto & f=d["endpoint_fk"];
  const auto match=[&](const char * k,const char * v) {
    return f.HasMember(k) && f[k].IsString() && std::string(f[k].GetString())==v;
  };
  if (!match("policy","measured_panda_hand_fk_v1") || !match("frame_id","panda_link0") || !match("link","panda_hand") ||
      !j.HasMember("stamp_ns") || !j["stamp_ns"].IsInt64() || j["stamp_ns"].GetInt64()<=0 ||
      !f.HasMember("joint_stamp_ns") || !f["joint_stamp_ns"].IsInt64() || f["joint_stamp_ns"].GetInt64()!=j["stamp_ns"].GetInt64() ||
      !j.HasMember("positions") || !j["positions"].IsArray() || j["positions"].Size()!=9 ||
      !f.HasMember("moveit_pose") || !f["moveit_pose"].IsArray() || f["moveit_pose"].Size()!=7) {
    throw std::runtime_error("invalid measured FK binding");
  }
  std::vector<double> q;
  for (unsigned i=0;i<7;++i) {
    if (!j["positions"][i].IsNumber()) {throw std::runtime_error("invalid FK joint");}
    q.push_back(j["positions"][i].GetDouble());
  }
  const auto p=EndpointFk(urdf).pose(q);
  double translation=0., norm=0., plus=0., minus=0.;
  for (unsigned i=0;i<7;++i) {
    const auto & n=f["moveit_pose"][i];
    if (!n.IsNumber() || !std::isfinite(n.GetDouble())) {throw std::runtime_error("invalid FK pose");}
    const double v=n.GetDouble();
    if (i<3) {translation+=std::pow(v-p[i],2);}
    else {norm+=v*v; plus+=std::pow(v+p[i],2);minus+=std::pow(v-p[i],2);}
  }
  const double pos=std::sqrt(translation),angle=4*std::asin(std::min(1.,std::sqrt(std::min(plus,minus))*.5));
  if (std::abs(norm-1.)>1e-8 || pos>1e-6 || angle>1e-6) {throw std::runtime_error("native KDL and MoveIt FK differ");}
  return {pos,angle};
}
}
