#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>

namespace panda_manipulation_cpp
{
inline constexpr std::array<std::string_view, 7> panda_quality_names{
  "panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"};
inline constexpr std::array<double, 7> panda_quality_lower{
  -2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
inline constexpr std::array<double, 7> panda_quality_upper{
  2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};
inline constexpr double reverse_grasp_minimum_margin = .01;

inline double panda_quality_margin(const double * positions)
{
  double minimum = 1.;
  for (std::size_t i = 0; i < panda_quality_lower.size(); ++i) {
    if (!std::isfinite(positions[i])) {return 0.;}
    const auto lower = panda_quality_lower[i];
    const auto upper = panda_quality_upper[i];
    const double margin = std::min(positions[i] - lower, upper - positions[i]) / (.5 * (upper - lower));
    minimum = std::min(minimum, std::clamp(margin, 0., 1.));
  }
  return minimum;
}
}  // namespace panda_manipulation_cpp
