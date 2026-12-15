#pragma once

#include "panda_manipulation_cpp/staged_metric.hpp"
#include <ompl/base/PlannerTerminationCondition.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/OptimizationObjective.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <atomic>
#include <chrono>
#include <cmath>

namespace panda_manipulation_cpp
{
namespace staged
{
namespace ob = ompl::base;
namespace og = ompl::geometric;
using Clock = std::chrono::steady_clock;

// Keep 2 mm planning headroom above the 5 mm independent path-quality gate.
inline bool enough_clearance(double distance)
{
  return std::isfinite(distance) && distance >= 0.007;
}

// Only provisional shortcuts may be interrupted. No state is marked invalid
// just because the optimizer has run out of time.
struct ShortcutDeadline
{
  std::atomic<Clock::duration::rep> until{Clock::duration::max().count()};

  bool expired() const
  {
    return Clock::now().time_since_epoch().count() >= until.load();
  }

  struct Window
  {
    ShortcutDeadline & clock;
    Window(ShortcutDeadline & clock, Clock::time_point limit) : clock(clock)
    {
      clock.until.store(limit.time_since_epoch().count());
    }
    ~Window() {clock.until.store(Clock::duration::max().count());}
  };
};

// Limit extensions in the planning space, not joint velocity or resolution.
// A shorter seed leaves the shared budget available for local improvements.
inline double extension_range(double configured)
{
  if (!std::isfinite(configured) || configured < 0.0) {
    throw std::invalid_argument("invalid RRTConnect extension range");
  }
  return configured == 0.0 ? 0.35 : std::min(configured, 0.35);
}

struct Refinement
{
  unsigned attempts{0}, accepted{0};
  double first_cost{0}, final_cost{0};
};

// Replacing a subpath must preserve both endpoints and pass the same motion
// validator and objective as the seed. A deadline leaves the incumbent intact.
inline bool shorten(og::PathGeometric & path, const ob::OptimizationObjectivePtr & objective,
  const ob::PlannerTerminationCondition & stop, Refinement & stats)
{
  const auto si = path.getSpaceInformation();
  if (!objective || path.getStateCount() < 2 || stop || !path.check()) {return false;}
  auto best = path.cost(objective);
  if (!std::isfinite(best.value()) || best.value() < 0 || stop) {return false;}
  stats.first_cost = stats.final_cost = best.value();
  unsigned idle = 0;
  // First try the entire chord. Then try successively smaller chords across
  // arc-length intervals. A partial chord can remove a turn near a barrier.
  for (unsigned split = 1; split <= 32 && idle < 64 && !stop; split *= 2) {
    for (unsigned width = split; width > 0 && idle < 64 && !stop; --width) {
      for (unsigned start = 0; start + width <= split && idle < 64 && !stop; ++start) {
        if (split > 1 && start % 2 == 0 && width % 2 == 0) {continue;}
        if (path.getStateCount() <= 2 || stats.attempts >= 256) {return true;}
        ++stats.attempts;
        ++idle;
        const double length = path.length();
        if (!(length > 0.0) || !std::isfinite(length)) {return false;}
        const double a = length * start / split, b = length * (start + width) / split;
        const auto & states = path.getStates();
        og::PathGeometric trial(si);
        trial.append(states.front());
        double offset = 0;
        for (std::size_t i = 1; i < states.size(); ++i) {
          const double edge = si->distance(states[i - 1], states[i]);
          const double next = offset + edge;
          for (double cut : {a, b}) {
            if (cut > offset && cut < next && cut < length && edge > 0) {
              ob::ScopedState<> point(si->getStateSpace());
              si->getStateSpace()->interpolate(states[i - 1], states[i], (cut - offset) / edge, point.get());
              trial.append(point.get());
            }
          }
          if (next <= a || next >= b || i + 1 == states.size()) {trial.append(states[i]);}
          offset = next;
        }
        if (stop) {return true;}
        const auto cost = trial.cost(objective);
        // Only spend collision queries on proposals that improve the incumbent.
        if (!stop && std::isfinite(cost.value()) && cost.value() >= 0 &&
          cost.value() < best.value() - 1e-10 && objective->isCostBetterThan(cost, best) &&
          trial.check() && !stop)
        {
          path = trial;
          best = cost;
          stats.final_cost = cost.value();
          ++stats.accepted;
          idle = 0;
        }
      }
    }
  }
  return true;
}

class FeasibleFirst final : public og::RRTConnect
{
public:
  FeasibleFirst(const ob::SpaceInformationPtr & si, double budget, bool refine,
    std::shared_ptr<ShortcutDeadline> deadline)
  : og::RRTConnect(si), budget_(budget), refine_(refine), deadline_(std::move(deadline))
  {
    setName(refine ? "ConnectThenRefine" : "ConnectSeed");
  }

  ob::PlannerStatus solve(const ob::PlannerTerminationCondition & external) override
  {
    const auto begin = Clock::now();
    RCLCPP_INFO(rclcpp::get_logger("feasible_first"),
      "BOUNDED_SEED_V1 range=%.9f", getRange());
    const auto elapsed = [&]() {return std::chrono::duration<double>(Clock::now() - begin).count();};
    const auto limit = begin + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(budget_ - 0.10));
    const ob::PlannerTerminationCondition cutoff([&]() {return Clock::now() >= limit;});
    const auto stop = ob::plannerOrTerminationCondition(external, cutoff);
    const auto status = og::RRTConnect::solve(stop);
    const double first = elapsed();
    if (status != ob::PlannerStatus::EXACT_SOLUTION || !pdef_->hasExactSolution() || stop) {
      return ob::PlannerStatus::TIMEOUT;
    }
    auto path = std::dynamic_pointer_cast<og::PathGeometric>(pdef_->getSolutionPath());
    if (!path || (!refine_ && !path->check())) {return ob::PlannerStatus::INVALID_GOAL;}
    Refinement stats;
    Bend bend;
    if (refine_) {
      // shorten validates the seed once before considering any modification.
      ShortcutDeadline::Window window(*deadline_, limit);
      if (!shorten(*path, pdef_->getOptimizationObjective(), stop, stats)) {
        return ob::PlannerStatus::TIMEOUT;
      }
      bend_direct(*path, pdef_->getOptimizationObjective(), stop, bend);
      if (bend.checked) {stats.final_cost = bend.final;}
      RCLCPP_INFO(rclcpp::get_logger("feasible_first"),
        "STAGED_L2_V1 checked=%u chord=%.12g curve=%.12g", bend.checked, bend.initial, bend.final);
    }
    if (external || elapsed() > budget_) {return ob::PlannerStatus::TIMEOUT;}
    RCLCPP_INFO(rclcpp::get_logger("feasible_first"),
      "FEASIBLE_FIRST_V1 refine=%d first_s=%.9f total_s=%.9f attempts=%u accepted=%u initial=%.12g final=%.12g",
      int(refine_), first, elapsed(), stats.attempts, stats.accepted, stats.first_cost, stats.final_cost);
    return ob::PlannerStatus::EXACT_SOLUTION;
  }

private:
  double budget_;
  bool refine_;
  std::shared_ptr<ShortcutDeadline> deadline_;
};
}  // namespace staged
}  // namespace panda_manipulation_cpp
