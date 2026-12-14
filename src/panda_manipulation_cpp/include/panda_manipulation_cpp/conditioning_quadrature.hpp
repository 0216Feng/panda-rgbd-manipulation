#pragma once

#include <boost/math/quadrature/gauss_kronrod.hpp>
#include <boost/version.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

namespace panda_manipulation_cpp
{
struct ConditioningIntegral
{
  bool valid{false};
  std::size_t samples{0};
  double cost{std::numeric_limits<double>::infinity()};
  double reported_relative_error{0};
  std::string reason;
};

inline constexpr unsigned conditioning_integral_depth = 3;
inline constexpr double conditioning_integral_tolerance = 0.001;
// Fifteen evaluations per node of a depth-three binary tree, plus endpoints.
inline constexpr std::size_t conditioning_integral_sample_limit = 227;

template<typename Density>
ConditioningIntegral conditioning_motion_integral(double length, Density density)
{
  ConditioningIntegral result;
  if (!std::isfinite(length) || length < 0) {
    result.reason = "invalid edge length";
    return result;
  }
  const auto checked = [&result, &density](double fraction) {
      if (result.samples >= conditioning_integral_sample_limit) {
        throw std::runtime_error("quadrature sample bound exceeded");
      }
      ++result.samples;
      const double value = density(fraction);
      if (!std::isfinite(value) || value < 1.0) {
        throw std::runtime_error("invalid sampled conditioning density");
      }
      return value;
    };
  try {
    checked(0.0);
    checked(1.0);
    if (length == 0) {
      result.valid = true;
      result.cost = 0;
      return result;
    }
    double error = 0, l1 = 0;
    const double mean = boost::math::quadrature::gauss_kronrod<double, 15>::integrate(
      checked, 0.0, 1.0, conditioning_integral_depth, conditioning_integral_tolerance,
      &error, &l1);
    if (!std::isfinite(mean) || mean < 1.0 - 1e-12 || !std::isfinite(error) || error < 0 ||
        !std::isfinite(l1) || l1 <= 0) {
      result.reason = "invalid quadrature aggregate";
      return result;
    }
    // The embedded-rule difference is an estimate, not a certified error bound.
    result.reported_relative_error = error / mean;
    if (!std::isfinite(result.reported_relative_error) ||
        result.reported_relative_error > conditioning_integral_tolerance) {
      result.reason = "quadrature error estimate exceeds tolerance";
      return result;
    }
    const double cost = length * std::max(1.0, mean);
    if (!std::isfinite(cost)) {
      result.reason = "nonfinite integrated edge cost";
      return result;
    }
    result.valid = true;
    result.cost = cost;
  } catch (const std::exception &) {
    result.reason = "invalid density or bounded quadrature evaluation failed";
  }
  return result;
}
}  // namespace panda_manipulation_cpp
