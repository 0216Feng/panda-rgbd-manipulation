#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
inline bool wrist_consistency_requested(unsigned int mode, const std::string & source,
  const std::string & phase, double window)
{
  if (!std::isfinite(window) || window < 0. || (window != 0. && window != 0.05)) {
    throw std::invalid_argument("unsupported IK wrist consistency window");
  }
  if (window == 0.) {return false;}
  if (mode != 0 || source != "READY_WORLD" || phase != "ATTACHED_DESCENT") {
    throw std::invalid_argument("IK wrist consistency requires read-only ready-to-descent IK");
  }
  return true;
}

inline std::vector<double> wrist_consistency_limits(const std::vector<std::string> & names,
  const std::vector<double> & seed, const std::vector<double> & lower,
  const std::vector<double> & upper, double window)
{
  if (names.size() != 7 || seed.size() != 7 || lower.size() != 7 || upper.size() != 7 || window != 0.05) {
    throw std::invalid_argument("invalid Panda wrist consistency dimensions");
  }
  std::vector<double> limits;
  for (std::size_t index = 0; index < 7; ++index) {
    if (names[index] != "panda_joint" + std::to_string(index + 1) ||
      !std::isfinite(seed[index]) || !std::isfinite(lower[index]) || !std::isfinite(upper[index]) ||
      lower[index] >= upper[index] || seed[index] < lower[index] || seed[index] > upper[index])
    {throw std::invalid_argument("unsupported Panda wrist consistency model or seed");}
    limits.push_back(upper[index] - lower[index]);
  }
  const double span = upper[6] - lower[6];
  if ((seed[6] - window - lower[6]) / span < 0.01 || (upper[6] - seed[6] - window) / span < 0.01) {
    throw std::invalid_argument("IK wrist consistency neighborhood violates original joint margin");
  }
  limits[6] = window;
  return limits;
}

inline bool wrist_consistency_satisfied(double seed, double solution, double window)
{
  return std::isfinite(seed) && std::isfinite(solution) && window == 0.05 && std::abs(solution - seed) <= window;
}
}  // namespace panda_manipulation_cpp
