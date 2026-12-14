#pragma once

#include <cstdint>
#include <string_view>

namespace panda_manipulation_cpp
{
constexpr bool calibrated_suffix_scope(uint8_t mode, std::string_view source,
  std::string_view phase, bool attached, bool release_clearance)
{
  if (source != "ATTACHED_TRANSFER") {return false;}
  if (mode == 0 || mode == 1) {
    return phase == "ATTACHED_DESCENT" && attached && !release_clearance;
  }
  if (mode != 2) {return false;}
  if (phase == "ATTACHED_TRANSFER") {return attached && !release_clearance;}
  if (phase == "RELEASED_CLEARANCE") {return !attached && release_clearance;}
  return phase == "FINISHED_WORLD" && !attached && !release_clearance;
}
}
