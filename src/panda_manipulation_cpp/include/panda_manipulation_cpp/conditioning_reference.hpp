#pragma once

#include "panda_manipulation_cpp/conditioning_quadrature.hpp"

namespace panda_manipulation_cpp
{
inline constexpr double conditioning_reference_step = 0.001;
inline constexpr double conditioning_reference_convergence = 0.0001;
inline constexpr std::size_t conditioning_reference_budget = 50000;

struct ConditioningReference
{
  bool valid{false};
  bool passed{false};
  std::size_t reference_samples{0};
  std::size_t adaptive_samples{0};
  double coarse_cost{std::numeric_limits<double>::infinity()};
  double fine_cost{std::numeric_limits<double>::infinity()};
  double adaptive_cost{std::numeric_limits<double>::infinity()};
  double coarse_fine_relative_error{0};
  double adaptive_fine_relative_error{0};
  std::string reason;
};

// Independent fixed nested grids; convergence/agreement is not a true-error bound.
template<typename Density>
ConditioningReference conditioning_reference_edge(double length, double maximum_joint_delta,
  Density density, std::size_t available_samples = conditioning_reference_budget)
{
  ConditioningReference result;
  if (!std::isfinite(length) || length < 0 || !std::isfinite(maximum_joint_delta) ||
      maximum_joint_delta < 0 || maximum_joint_delta > 1.5 ||
      ((length == 0) != (maximum_joint_delta == 0))) {
    result.reason = "invalid reference edge geometry";
    return result;
  }
  const auto subdivisions = std::max<std::size_t>(1,
    static_cast<std::size_t>(std::ceil(maximum_joint_delta / conditioning_reference_step)));
  const auto fine_subdivisions = 2 * subdivisions;
  if (available_samples < fine_subdivisions + 1 + conditioning_integral_sample_limit) {
    result.reason = "reference audit sample budget exceeded";
    return result;
  }
  double coarse_sum = 0, fine_sum = 0;
  try {
    for (std::size_t k = 0; k <= fine_subdivisions; ++k) {
      ++result.reference_samples;
      const double value = density(static_cast<double>(k) / fine_subdivisions);
      if (!std::isfinite(value) || value < 1.0) {
        throw std::runtime_error("invalid reference density");
      }
      const double weighted = value * (k == 0 || k == fine_subdivisions ? 0.5 : 1.0);
      fine_sum += weighted;
      if (k % 2 == 0) {coarse_sum += weighted;}
    }
  } catch (const std::exception &) {
    result.reason = "invalid density or fixed-grid evaluation failed";
    return result;
  }
  result.coarse_cost = length * (coarse_sum / subdivisions);
  result.fine_cost = length * (fine_sum / fine_subdivisions);
  if (!std::isfinite(result.coarse_cost) || !std::isfinite(result.fine_cost) ||
      (length > 0 && (result.coarse_cost <= 0 || result.fine_cost <= 0))) {
    result.reason = "nonfinite fixed-grid integral";
    return result;
  }
  const auto adaptive = conditioning_motion_integral(length, density);
  result.adaptive_samples = adaptive.samples;
  if (!adaptive.valid) {
    result.reason = "adaptive edge integral rejected: " + adaptive.reason;
    return result;
  }
  result.adaptive_cost = adaptive.cost;
  if (length > 0) {
    result.coarse_fine_relative_error = std::abs(result.coarse_cost - result.fine_cost) / result.fine_cost;
    result.adaptive_fine_relative_error = std::abs(result.adaptive_cost - result.fine_cost) / result.fine_cost;
  }
  if (!std::isfinite(result.coarse_fine_relative_error) ||
      !std::isfinite(result.adaptive_fine_relative_error)) {
    result.reason = "nonfinite reference disagreement";
    return result;
  }
  result.valid = true;
  if (result.coarse_fine_relative_error > conditioning_reference_convergence) {
    result.reason = "fixed-grid convergence exceeds tolerance";
  } else if (result.adaptive_fine_relative_error > conditioning_integral_tolerance) {
    result.reason = "adaptive/fine-grid disagreement exceeds tolerance";
  } else {
    result.passed = true;
  }
  return result;
}
}  // namespace panda_manipulation_cpp
