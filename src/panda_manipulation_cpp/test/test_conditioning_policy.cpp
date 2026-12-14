#include "panda_manipulation_cpp/conditioning_policy.hpp"
#include "panda_manipulation_cpp/conditioning_cache.hpp"
#include <gtest/gtest.h>
#include <thread>

using namespace panda_manipulation_cpp;

namespace
{
ConditioningMetrics finite_metrics(double density = 2.0)
{
  return {true, 0.2, 3.0, 0.1, density};
}
}

TEST(ConditioningCache, DisabledNeverStoresOrReuses)
{
  ConditioningMetricCache cache(0, 1);
  int calls = 0;
  const auto compute = [&calls]() {++calls; return finite_metrics();};
  EXPECT_TRUE(cache.get_or_compute({.2}, compute).finite);
  EXPECT_TRUE(cache.get_or_compute({.2}, compute).finite);
  EXPECT_EQ(calls, 2);
  EXPECT_EQ(cache.stats().computations, 2u);
  EXPECT_EQ(cache.stats().entries, 0u);
}

TEST(ConditioningCache, ExactReusePreservesEveryMetric)
{
  ConditioningMetricCache cache(2, 1);
  int calls = 0;
  const auto compute = [&calls]() {++calls; return finite_metrics();};
  const auto first = cache.get_or_compute({.2}, compute);
  const auto hit = cache.get_or_compute({.2}, compute);
  EXPECT_DOUBLE_EQ(first.sigma_min, hit.sigma_min);
  EXPECT_DOUBLE_EQ(first.condition, hit.condition);
  EXPECT_DOUBLE_EQ(first.joint_margin, hit.joint_margin);
  EXPECT_DOUBLE_EQ(first.density, hit.density);
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(cache.stats().hits, 1u);
}

TEST(ConditioningCache, AdjacentRepresentableValuesAreNotQuantized)
{
  ConditioningMetricCache cache(2, 1);
  const auto next = std::nextafter(.5, 1.0);
  cache.get_or_compute({.5}, []() {return finite_metrics(2);});
  const auto distinct = cache.get_or_compute({next}, []() {return finite_metrics(3);});
  EXPECT_DOUBLE_EQ(distinct.density, 3);
  EXPECT_EQ(cache.stats().computations, 2u);
}

TEST(ConditioningCache, SignedZerosRemainDistinctBitKeys)
{
  ConditioningMetricCache cache(2, 1);
  cache.get_or_compute({0.0}, []() {return finite_metrics(2);});
  const auto distinct = cache.get_or_compute({-0.0}, []() {return finite_metrics(3);});
  EXPECT_DOUBLE_EQ(distinct.density, 3);
  EXPECT_EQ(cache.stats().computations, 2u);
}

TEST(ConditioningCache, LruEvictsColdEntryAndNeverExceedsCapacity)
{
  ConditioningMetricCache cache(2, 1);
  const auto compute = []() {return finite_metrics();};
  for (double q : {1., 2., 1., 3., 2.}) {cache.get_or_compute({q}, compute);}
  EXPECT_EQ(cache.stats().computations, 4u);
  EXPECT_EQ(cache.stats().hits, 1u);
  EXPECT_EQ(cache.stats().evictions, 2u);
  EXPECT_EQ(cache.stats().entries, 2u);
}

TEST(ConditioningCache, InvalidKeysFailClosedWithoutComputing)
{
  ConditioningMetricCache cache(2, 1);
  int calls = 0;
  const auto compute = [&calls]() {++calls; return finite_metrics();};
  EXPECT_FALSE(cache.get_or_compute({}, compute).finite);
  EXPECT_FALSE(cache.get_or_compute({std::numeric_limits<double>::quiet_NaN()}, compute).finite);
  EXPECT_FALSE(cache.get_or_compute({std::numeric_limits<double>::infinity()}, compute).finite);
  EXPECT_EQ(calls, 0);
  EXPECT_EQ(cache.stats().invalid_inputs, 3u);
}

TEST(ConditioningCache, InvalidMetricsAreNeverStored)
{
  ConditioningMetricCache cache(2, 1);
  for (int call = 0; call < 2; ++call) {
    EXPECT_FALSE(cache.get_or_compute({.2}, []() {return ConditioningMetrics{};}).finite);
  }
  EXPECT_EQ(cache.stats().entries, 0u);
  EXPECT_EQ(cache.stats().computations, 2u);
}

TEST(ConditioningCache, LimitsAndVerificationStrideAreBounded)
{
  EXPECT_THROW(ConditioningMetricCache(32769, 1), std::invalid_argument);
  EXPECT_THROW(ConditioningMetricCache(1, 0), std::invalid_argument);
  EXPECT_THROW(ConditioningMetricCache(1, 33), std::invalid_argument);
  EXPECT_THROW(ConditioningMetricCache(1, 1, 0), std::invalid_argument);
  EXPECT_THROW(ConditioningMetricCache(1, 1, 1025), std::invalid_argument);
}

TEST(ConditioningCache, RequestInstancesDoNotShareResults)
{
  ConditioningMetricCache first(2, 1), second(2, 1);
  const auto a = first.get_or_compute({.2}, []() {return finite_metrics(2);});
  const auto b = second.get_or_compute({.2}, []() {return finite_metrics(3);});
  EXPECT_NE(a.density, b.density);
  EXPECT_EQ(second.stats().hits, 0u);
}

TEST(ConditioningCache, ConcurrentMissesAndHitsConserveCalls)
{
  ConditioningMetricCache cache(2, 1);
  std::atomic<int> computations{0};
  std::vector<std::thread> workers;
  for (int i = 0; i < 4; ++i) {
    workers.emplace_back([&cache, &computations]() {
      for (int call = 0; call < 1000; ++call) {
        const auto metrics = cache.get_or_compute({.2}, [&computations]() {
          ++computations;
          return finite_metrics();
        });
        EXPECT_TRUE(metrics.finite);
      }
    });
  }
  for (auto & worker : workers) {worker.join();}
  const auto stats = cache.stats();
  EXPECT_EQ(stats.hits + stats.computations + stats.invalid_inputs, 4000u);
  EXPECT_EQ(stats.parity_checks, stats.hits / 256);
  EXPECT_EQ(stats.parity_failures, 0u);
  EXPECT_EQ(static_cast<std::uint64_t>(computations.load()), stats.computations + stats.parity_checks);
  EXPECT_EQ(stats.entries, 1u);
}

TEST(ConditioningCache, ParityMismatchPoisonsRequestAndFailsClosed)
{
  ConditioningMetricCache cache(2, 1, 1);
  cache.get_or_compute({.2}, []() {return finite_metrics(2);});
  EXPECT_FALSE(cache.get_or_compute({.2}, []() {return finite_metrics(3);}).finite);
  EXPECT_FALSE(cache.get_or_compute({.3}, []() {return finite_metrics(2);}).finite);
  EXPECT_EQ(cache.stats().parity_failures, 1u);
  EXPECT_EQ(cache.stats().invalid_inputs, 1u);
}

TEST(ConditioningCache, ExceptionDoesNotInstallPartialEntry)
{
  ConditioningMetricCache cache(2, 1);
  EXPECT_THROW(cache.get_or_compute({.2}, []() -> ConditioningMetrics {
    throw std::runtime_error("probe");
  }), std::runtime_error);
  EXPECT_EQ(cache.stats().entries, 0u);
  EXPECT_TRUE(cache.get_or_compute({.2}, []() {return finite_metrics();}).finite);
  EXPECT_EQ(cache.stats().computations, 2u);
}

TEST(ConditioningCache, SampledMetricsMatchUncachedEvaluationExactly)
{
  ConditioningMetricCache cache(128, 3, 1);
  for (int pass = 0; pass < 2; ++pass) {
    for (int i = 0; i < 100; ++i) {
      const std::vector<double> q{.8 * std::sin(i), .8 * std::cos(i), .004 * i};
      const auto compute = [&q]() {
        return evaluate_conditioning(Eigen::Matrix3d::Identity() * (1 + .1 * q[0]),
          q, {-1, -1, -1}, {1, 1, 1}, {});
      };
      const auto cached = cache.get_or_compute(q, compute);
      const auto fresh = compute();
      EXPECT_DOUBLE_EQ(cached.sigma_min, fresh.sigma_min);
      EXPECT_DOUBLE_EQ(cached.condition, fresh.condition);
      EXPECT_DOUBLE_EQ(cached.joint_margin, fresh.joint_margin);
      EXPECT_DOUBLE_EQ(cached.density, fresh.density);
    }
  }
  EXPECT_EQ(cache.stats().hits, 100u);
  EXPECT_EQ(cache.stats().parity_checks, 100u);
  EXPECT_EQ(cache.stats().parity_failures, 0u);
}

TEST(ConditioningTiming, StartsEmptyAndCountsCompletedScopes)
{
  ConditioningCallbackTiming profile;
  EXPECT_EQ(profile.calls.load(), 0u);
  EXPECT_EQ(profile.elapsed_ns.load(), 0u);
  {
    const ConditioningCallbackTiming::Scope scope(profile);
    EXPECT_EQ(profile.calls.load(), 0u);
  }
  EXPECT_EQ(profile.calls.load(), 1u);
}

TEST(ConditioningTiming, CountsExceptionExit)
{
  ConditioningCallbackTiming profile;
  try {
    const ConditioningCallbackTiming::Scope scope(profile);
    throw std::runtime_error("probe");
  } catch (const std::runtime_error &) {}
  EXPECT_EQ(profile.calls.load(), 1u);
}

TEST(ConditioningTiming, ConcurrentWorkersDoNotLoseCounts)
{
  ConditioningCallbackTiming profile;
  std::vector<std::thread> workers;
  for (int worker = 0; worker < 4; ++worker) {
    workers.emplace_back([&profile]() {
      for (int call = 0; call < 1000; ++call) {
        const ConditioningCallbackTiming::Scope scope(profile);
      }
    });
  }
  for (auto & worker : workers) {worker.join();}
  EXPECT_EQ(profile.calls.load(), 4000u);
}

TEST(ConditioningPolicy, FiniteIdentityAtJointCenter)
{
  auto m = evaluate_conditioning(Eigen::Matrix3d::Identity(), {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, {});
  ASSERT_TRUE(m.finite);
  EXPECT_DOUBLE_EQ(m.condition, 1);
  EXPECT_DOUBLE_EQ(m.joint_margin, 0.5);
  EXPECT_GT(m.density, 1);
}

TEST(ConditioningPolicy, RankDeficiencyIsFiniteAndHardRejected)
{
  ConditioningPolicy p;
  p.hard_constraints = true;
  auto m = evaluate_conditioning(Eigen::Matrix3d::Zero(), {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, p);
  EXPECT_TRUE(m.finite);
  EXPECT_DOUBLE_EQ(m.condition, 1e12);
  EXPECT_FALSE(conditioning_allowed(m, p));
  p.hard_constraints = false;
  EXPECT_TRUE(conditioning_allowed(m, p));
}

TEST(ConditioningPolicy, JointBoundaryIncreasesCostAndRejectsHardConstraint)
{
  ConditioningPolicy p;
  auto center = evaluate_conditioning(Eigen::Matrix3d::Identity(), {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, p);
  auto edge = evaluate_conditioning(Eigen::Matrix3d::Identity(), {1, 0, 0}, {-1, -1, -1}, {1, 1, 1}, p);
  EXPECT_GT(edge.density, center.density);
  p.hard_constraints = true;
  EXPECT_FALSE(conditioning_allowed(edge, p));
}

TEST(ConditioningPolicy, WeakerJacobianHasGreaterCost)
{
  auto strong = evaluate_conditioning(Eigen::Matrix3d::Identity(), {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, {});
  auto weak = evaluate_conditioning(Eigen::Matrix3d::Identity() * 0.01, {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, {});
  EXPECT_GT(weak.density, strong.density);
}

TEST(ConditioningPolicy, NonfiniteAndMissingEvidenceFailClosed)
{
  Eigen::Matrix3d j = Eigen::Matrix3d::Identity();
  j(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(evaluate_conditioning(j, {0, 0, 0}, {-1, -1, -1}, {1, 1, 1}, {}).finite);
  EXPECT_FALSE(evaluate_conditioning(Eigen::Matrix3d::Identity(), {0}, {-1}, {1}, {}).finite);
  EXPECT_FALSE(conditioning_allowed({}, {}));
}

TEST(ConditioningPolicy, InvalidBoundsOrOutsideStateFailClosed)
{
  EXPECT_FALSE(evaluate_conditioning(Eigen::Matrix3d::Identity(), {2, 0, 0}, {-1, -1, -1}, {1, 1, 1}, {}).finite);
  EXPECT_FALSE(evaluate_conditioning(Eigen::Matrix3d::Identity(), {0, 0, 0}, {0, -1, -1}, {0, 1, 1}, {}).finite);
}

TEST(ConditioningPolicy, PolicyValidationRejectsUnboundedParameters)
{
  ConditioningPolicy p;
  p.sigma_reference = 0;
  EXPECT_THROW(p.validate(), std::invalid_argument);
  p.sigma_reference = 0.05;
  p.singularity_weight = 101;
  EXPECT_THROW(p.validate(), std::invalid_argument);
  p.singularity_weight = 2;
  p.max_condition = std::numeric_limits<double>::infinity();
  EXPECT_THROW(p.validate(), std::invalid_argument);
}
