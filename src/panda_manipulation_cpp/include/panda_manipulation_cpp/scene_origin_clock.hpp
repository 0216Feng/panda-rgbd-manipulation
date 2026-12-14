#ifndef PANDA_MANIPULATION_CPP__SCENE_ORIGIN_CLOCK_HPP_
#define PANDA_MANIPULATION_CPP__SCENE_ORIGIN_CLOCK_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

namespace panda_manipulation_cpp
{
// Reuse one observation interval from the outside scene handoff.
inline constexpr auto scene_origin_clock_observation_window = std::chrono::milliseconds(20);
inline constexpr std::int64_t scene_origin_client_one_tick_ns = 1000000;

template<class NextObservation>
std::optional<std::int64_t> confirm_scene_origin_clock(
  std::int64_t required_ns, std::int64_t observed_ns, NextObservation next_observation)
{
  if (observed_ns >= required_ns) {
    return observed_ns;
  }
  while (const auto next = next_observation()) {
    if (*next < observed_ns) {
      return std::nullopt;
    }
    if (*next >= required_ns) {
      return next;
    }
    observed_ns = *next;
  }
  return std::nullopt;
}
}

#endif  // PANDA_MANIPULATION_CPP__SCENE_ORIGIN_CLOCK_HPP_
