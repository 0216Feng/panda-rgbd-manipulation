#pragma once

#include <cmath>

namespace panda_manipulation_cpp
{
inline constexpr const char * native_transfer_wall_fit_profile = "gazebo_rtf_055_v1";
inline constexpr double native_arm_result_wall_s = 60.;
inline constexpr double native_transfer_nominal_rtf = .55;

// This is necessary at the frozen nominal pace, not a guarantee about actual
// execution time. The controller watchdog still uses its original wall limit.
inline bool native_transfer_fits_wall_deadline(double retimed_simulation_s)
{
  return std::isfinite(retimed_simulation_s) && retimed_simulation_s > 0. &&
         retimed_simulation_s < native_arm_result_wall_s * native_transfer_nominal_rtf;
}
}  // namespace panda_manipulation_cpp
