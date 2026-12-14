#pragma once

#include <rapidjson/document.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>

namespace panda_manipulation_cpp
{
inline constexpr auto native_start_readiness_service = "/shared_start_scene_admission/discovery_ready";
inline constexpr auto native_start_authority_service = "/shared_start_scene_admission/guarded";
inline constexpr auto native_start_readiness_policy = "shared_start_scene_discovery_readiness_v1";
inline constexpr auto native_start_discovery_budget = std::chrono::milliseconds(2000);
inline constexpr auto native_start_discovery_period = std::chrono::milliseconds(50);
inline constexpr auto native_start_discovery_response = std::chrono::milliseconds(100);

enum class StartDiscovery {Waiting, Ready, Invalid};

inline StartDiscovery classify_start_readiness(bool success, const std::string & text)
{
  rapidjson::Document value;
  value.Parse(text.c_str(), text.size());
  constexpr std::array<std::string_view, 4> required{
    "/move_group/get_parameters", "/get_planning_scene", "/panda_static_scene_ready", "/compute_fk"};
  if (value.HasParseError() || !value.IsObject() || !value.HasMember("policy") ||
      !value.HasMember("missing") || !value.HasMember("authority_reads_started") ||
      !value.HasMember("motion_commanded")) {
    return StartDiscovery::Invalid;
  }
  const auto & policy = value["policy"];
  const auto & missing = value["missing"];
  const auto & authority = value["authority_reads_started"];
  const auto & motion = value["motion_commanded"];
  if (!policy.IsString() ||
      std::string_view(policy.GetString(), policy.GetStringLength()) != native_start_readiness_policy ||
      !missing.IsArray() || !authority.IsFalse() || !motion.IsFalse()) {
    return StartDiscovery::Invalid;
  }
  std::set<std::string_view> found;
  for (const auto & item : missing.GetArray()) {
    if (!item.IsString()) {return StartDiscovery::Invalid;}
    const std::string_view name(item.GetString(), item.GetStringLength());
    if (std::find(required.begin(), required.end(), name) == required.end() || !found.insert(name).second) {
      return StartDiscovery::Invalid;
    }
  }
  if (success != missing.Empty()) {return StartDiscovery::Invalid;}
  return success ? StartDiscovery::Ready : StartDiscovery::Waiting;
}

template<class Now, class Poll, class Delay>
bool wait_for_native_start_discovery(std::chrono::steady_clock::time_point deadline,
  Now now, Poll poll, Delay delay)
{
  while (true) {
    const auto start = now();
    if (start >= deadline) {return false;}
    const auto status = poll(deadline);
    if (now() >= deadline) {return false;}
    if (status == StartDiscovery::Ready) {return true;}
    if (status == StartDiscovery::Invalid) {throw std::runtime_error("invalid guarded admission readiness");}
    delay(std::min(deadline, start + native_start_discovery_period));
  }
}
}  // namespace panda_manipulation_cpp
