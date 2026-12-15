#pragma once

#include <ompl/base/OptimizationObjective.h>
#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/PathGeometric.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace panda_manipulation_cpp::staged
{
namespace ob = ompl::base;
namespace og = ompl::geometric;

// OMPL's joint-model distance need not equal the L2 arc element used by
// conditioning_trajectory_metrics. Do not change nearest neighbors or collision resolution.
inline double fine_cost(const ob::SpaceInformationPtr & si, const ob::State * a,
  const ob::State * b, const ob::OptimizationObjective & objective)
{
  const auto space = si->getStateSpace();
  std::vector<double> x, y;
  space->copyToReals(x, a);
  space->copyToReals(y, b);
  const double invalid = std::numeric_limits<double>::infinity();
  if (x.empty() || x.size() != y.size()) {return invalid;}
  double square = 0., maximum = 0.;
  for (std::size_t i = 0; i < x.size(); ++i) {
    const double delta = x[i] - y[i];
    if (!std::isfinite(delta)) {return invalid;}
    square += delta * delta;
    maximum = std::max(maximum, std::abs(delta));
  }
  if (!std::isfinite(square) || maximum > 500.) {return invalid;}
  const auto n = std::max(1u, static_cast<unsigned>(std::ceil(maximum / 0.01)));
  ob::ScopedState<> sample(space);
  double sum = 0.;
  for (unsigned j = 0; j <= n; ++j) {
    const ob::State * point = j == 0 ? a : b;
    if (j > 0 && j < n) {
      space->interpolate(a, b, double(j) / n, sample.get());
      point = sample.get();
    }
    const double value = objective.stateCost(point).value();
    if (!std::isfinite(value) || value < 1.) {return invalid;}
    sum += (j == 0 || j == n) ? 0.5 * value : value;
  }
  return std::sqrt(square) * sum / n;
}

struct Bend
{
  unsigned checked{0};
  double initial{0}, final{0};
};

// A straight segment is shortest but may pass through a high-density region.
// Estimate the transverse derivative and test a bounded parabolic displacement.
// Only fully checked improvements can replace the incumbent.
inline void bend_direct(og::PathGeometric & path, const ob::OptimizationObjectivePtr & objective,
  const ob::PlannerTerminationCondition & stop, Bend & record)
{
  if (path.getStateCount() != 2 || !objective || stop) {return;}
  const auto si = path.getSpaceInformation();
  const auto space = si->getStateSpace();
  std::vector<double> a, b;
  space->copyToReals(a, path.getState(0));
  space->copyToReals(b, path.getState(1));
  if (a.empty() || a.size() != b.size()) {return;}
  std::vector<double> mid(a.size()), delta(a.size()), grad(a.size());
  double l2 = 0., projection = 0.;
  for (std::size_t i = 0; i < a.size(); ++i) {
    delta[i] = b[i] - a[i];
    mid[i] = (a[i] + b[i]) * 0.5;
    l2 += delta[i] * delta[i];
  }
  if (!std::isfinite(l2) || l2 < 1e-10) {return;}
  auto density = [&](const std::vector<double> & q) {
      ob::ScopedState<> point(space);
      space->copyFromReals(point.get(), q);
      if (!si->satisfiesBounds(point.get())) {return std::numeric_limits<double>::infinity();}
      return objective->stateCost(point.get()).value();
    };
  const double rho = density(mid);
  if (!std::isfinite(rho) || rho < 1.) {return;}
  constexpr double h = 1e-4;
  for (std::size_t i = 0; i < a.size(); ++i) {
    auto probe = mid;
    probe[i] += h;
    const double high = density(probe);
    probe[i] -= 2 * h;
    grad[i] = (high - density(probe)) / (2 * h);
    if (!std::isfinite(grad[i]) || stop) {return;}
    projection += grad[i] * delta[i];
  }
  double norm2 = 0.;
  for (std::size_t i = 0; i < a.size(); ++i) {
    grad[i] -= projection * delta[i] / l2;
    norm2 += grad[i] * grad[i];
  }
  if (!std::isfinite(norm2) || norm2 < 1e-14) {return;}
  const double amplitude = std::min(l2 / (8 * rho), 0.12 * std::sqrt(l2 / norm2));
  const auto initial = path.cost(objective);
  if (!std::isfinite(initial.value())) {return;}
  record.initial = record.final = initial.value();
  for (double factor : {1., 0.5, 0.25}) {
    if (stop) {return;}
    og::PathGeometric trial(si);
    trial.append(path.getState(0));
    bool bounded = true;
    for (unsigned k = 1; k < 8; ++k) {
      const double u = double(k) / 8;
      auto q = a;
      for (std::size_t i = 0; i < a.size(); ++i) {
        q[i] += u * delta[i] - 4. * u * (1. - u) * factor * amplitude * grad[i];
      }
      ob::ScopedState<> state(space);
      space->copyFromReals(state.get(), q);
      if (!si->satisfiesBounds(state.get())) {bounded = false; break;}
      trial.append(state.get());
    }
    if (!bounded) {continue;}
    trial.append(path.getState(1));
    ++record.checked;
    const auto cost = trial.cost(objective);
    if (!stop && std::isfinite(cost.value()) && cost.value() >= 0. &&
      cost.value() < initial.value() - 1e-9 && objective->isCostBetterThan(cost, initial) &&
      trial.check() && !stop)
    {
      record.final = cost.value();
      path = trial;
      return;
    }
  }
}
}  // namespace panda_manipulation_cpp::staged
