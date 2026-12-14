#pragma once

#include <array>
#include <string_view>

namespace panda_manipulation_cpp
{
inline constexpr std::string_view target_contact_surface = "target_cube::target_link::collision";

inline constexpr auto grasp_contact_surfaces(bool pads) -> std::array<std::string_view, 2>
{
  if (pads) {
    return {"panda::panda_leftfinger::panda_leftfinger_diagnostic_flat_pad_collision_1",
      "panda::panda_rightfinger::panda_rightfinger_diagnostic_flat_pad_collision_1"};
  }
  return {"panda::panda_leftfinger::panda_leftfinger_collision",
    "panda::panda_rightfinger::panda_rightfinger_collision"};
}

inline constexpr int grasp_contact_side(std::string_view a, std::string_view b, bool pads)
{
  const auto surface = a == target_contact_surface ? b : b == target_contact_surface ? a : std::string_view{};
  const auto names = grasp_contact_surfaces(pads);
  return surface == names[0] ? 0 : surface == names[1] ? 1 : -1;
}
}
