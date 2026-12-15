#pragma once

#include <Eigen/Core>
#include <Eigen/SVD>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace panda_manipulation_cpp
{
class ConditioningCallbackTiming
{
public:
  class Scope
  {
  public:
    explicit Scope(ConditioningCallbackTiming & profile)
    : profile_(profile), start_(std::chrono::steady_clock::now()) {}
    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;
    ~Scope()
    {
      const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - start_).count();
      profile_.elapsed_ns.fetch_add(static_cast<std::uint64_t>(elapsed), std::memory_order_relaxed);
      profile_.calls.fetch_add(1, std::memory_order_relaxed);
    }

  private:
    ConditioningCallbackTiming & profile_;
    std::chrono::steady_clock::time_point start_;
  };

  std::atomic<std::uint64_t> calls{0};
  std::atomic<std::uint64_t> elapsed_ns{0};
};

struct ConditioningPolicy
{
  double singularity_weight{2.0};
  double joint_limit_weight{1.0};
  double sigma_reference{0.05};
  double max_condition{100.0};
  double min_joint_margin{0.02};
  bool hard_constraints{false};

  void validate() const
  {
    if (!std::isfinite(singularity_weight) || singularity_weight < 0 || singularity_weight > 100 ||
        !std::isfinite(joint_limit_weight) || joint_limit_weight < 0 || joint_limit_weight > 100 ||
        !std::isfinite(sigma_reference) || sigma_reference <= 0 ||
        !std::isfinite(max_condition) || max_condition < 1 ||
        !std::isfinite(min_joint_margin) || min_joint_margin < 0 || min_joint_margin > 0.5) {
      throw std::invalid_argument("invalid conditioning policy");
    }
  }
};

struct ConditioningMetrics
{
  bool finite{false};
  double sigma_min{0};
  double condition{0};
  double joint_margin{0};
  double density{0};
};

inline double conditioning_density(
  double sigma_min, double joint_margin, const ConditioningPolicy & policy)
{
  const double singularity_penalty = policy.sigma_reference / (policy.sigma_reference + sigma_min);
  const double limit_penalty = 1.0 - 2.0 * joint_margin;
  return 1.0 + policy.singularity_weight * singularity_penalty +
         policy.joint_limit_weight * limit_penalty;
}

inline ConditioningMetrics evaluate_conditioning(
  const Eigen::MatrixXd & translation_jacobian, const std::vector<double> & positions,
  const std::vector<double> & lower, const std::vector<double> & upper,
  const ConditioningPolicy & policy)
{
  policy.validate();
  ConditioningMetrics metrics;
  if (translation_jacobian.rows() != 3 || translation_jacobian.cols() < 3 ||
      !translation_jacobian.allFinite() || positions.empty() ||
      positions.size() != lower.size() || lower.size() != upper.size() ||
      static_cast<std::size_t>(translation_jacobian.cols()) != positions.size()) {
    return metrics;
  }
  metrics.joint_margin = 0.5;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    const double span = upper[i] - lower[i];
    if (!std::isfinite(positions[i]) || !std::isfinite(lower[i]) ||
        !std::isfinite(upper[i]) || !std::isfinite(span) || span <= 0 ||
        positions[i] < lower[i] || positions[i] > upper[i]) {
      return metrics;
    }
    metrics.joint_margin = std::min(metrics.joint_margin,
      std::min(positions[i] - lower[i], upper[i] - positions[i]) / span);
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(translation_jacobian);
  metrics.sigma_min = svd.singularValues().minCoeff();
  const double sigma_max = svd.singularValues().maxCoeff();
  // A rank-deficient Jacobian is diagnosed with a finite ceiling, never NaN/Inf.
  metrics.condition = std::min(1e12, sigma_max / std::max(metrics.sigma_min, 1e-12));
  if (metrics.sigma_min <= 1e-12) {
    metrics.condition = 1e12;
  }
  metrics.density = conditioning_density(metrics.sigma_min, metrics.joint_margin, policy);
  metrics.finite = std::isfinite(metrics.density) && std::isfinite(metrics.condition);
  return metrics;
}

inline bool conditioning_allowed(
  const ConditioningMetrics & metrics, const ConditioningPolicy & policy)
{
  return metrics.finite && (!policy.hard_constraints ||
    (metrics.condition <= policy.max_condition && metrics.joint_margin >= policy.min_joint_margin));
}
}  // namespace panda_manipulation_cpp
