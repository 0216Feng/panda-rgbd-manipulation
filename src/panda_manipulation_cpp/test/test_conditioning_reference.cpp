#include "panda_manipulation_cpp/conditioning_reference.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include <vector>

namespace pc = panda_manipulation_cpp;

TEST(ConditioningReference, ConstantAndPolynomialRetainCallerDistanceUnits)
{
  const auto constant = pc::conditioning_reference_edge(3.5, 1.5, [](double) {return 2.0;});
  ASSERT_TRUE(constant.valid && constant.passed);
  EXPECT_EQ(constant.reference_samples, 3001u);
  EXPECT_EQ(constant.adaptive_samples, 17u);
  EXPECT_NEAR(constant.fine_cost, 7, 1e-12);
  EXPECT_NEAR(constant.adaptive_cost, 7, 1e-12);
  const auto polynomial = pc::conditioning_reference_edge(2, .2,
    [](double t) {return 1.0 + t + t * t;});
  ASSERT_TRUE(polynomial.passed);
  EXPECT_NEAR(polynomial.fine_cost, 11.0 / 3.0, 1e-5);
  EXPECT_NEAR(polynomial.adaptive_cost, 11.0 / 3.0, 1e-12);
}

TEST(ConditioningReference, ZeroLengthStillChecksBothReferenceAndAdaptiveEndpoints)
{
  const auto zero = pc::conditioning_reference_edge(0, 0, [](double) {return 2.0;});
  ASSERT_TRUE(zero.passed);
  EXPECT_EQ(zero.reference_samples, 3u);
  EXPECT_EQ(zero.adaptive_samples, 2u);
  EXPECT_EQ(zero.fine_cost, 0);
  const auto invalid = pc::conditioning_reference_edge(0, 0,
    [](double t) {return t == 1 ? std::numeric_limits<double>::infinity() : 1.0;});
  EXPECT_FALSE(invalid.passed);
  EXPECT_EQ(invalid.reference_samples, 3u);
}

TEST(ConditioningReference, InvalidGeometryAndReservedBudgetFailBeforeEvaluation)
{
  for (const auto delta : {-1.0, 1.5001, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    const auto result = pc::conditioning_reference_edge(1, delta,
      [](double) {ADD_FAILURE(); return 1.0;});
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reference_samples, 0u);
  }
  const auto budget = pc::conditioning_reference_edge(1, 1.5,
    [](double) {ADD_FAILURE(); return 1.0;}, 3227);
  EXPECT_FALSE(budget.valid);
  EXPECT_EQ(budget.reason, "reference audit sample budget exceeded");
  EXPECT_FALSE(pc::conditioning_reference_edge(0, .1, [](double) {return 1.0;}).valid);
  EXPECT_FALSE(pc::conditioning_reference_edge(1, 0, [](double) {return 1.0;}).valid);
}

TEST(ConditioningReference, NonfiniteOrUnderOneDensityAndExceptionsFailClosed)
{
  for (const auto value : {0.9, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    const auto result = pc::conditioning_reference_edge(1, .01, [value](double) {return value;});
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reference_samples, 1u);
    EXPECT_EQ(result.adaptive_samples, 0u);
  }
  EXPECT_FALSE(pc::conditioning_reference_edge(1, .01,
      [](double) -> double {throw std::runtime_error("fixture");}).valid);
}

TEST(ConditioningReference, UnconvergedFineGridCannotVerifyAccuracy)
{
  const auto result = pc::conditioning_reference_edge(1, .0009,
    [](double t) {return 1.0 + 100000.0 * t * t;});
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.passed);
  EXPECT_GT(result.coarse_fine_relative_error, pc::conditioning_reference_convergence);
  EXPECT_EQ(result.reason, "fixed-grid convergence exceeds tolerance");
}

TEST(ConditioningReference, FineReferenceDetectsAPeakMissedByAdaptiveSamples)
{
  const auto result = pc::conditioning_reference_edge(1, 1,
    [](double t) {const double x = t - .1234; return 1.0 + 100 * std::exp(-1e6 * x * x);});
  ASSERT_TRUE(result.valid);
  EXPECT_LE(result.coarse_fine_relative_error, pc::conditioning_reference_convergence);
  EXPECT_FALSE(result.passed);
  EXPECT_GT(result.adaptive_fine_relative_error, pc::conditioning_integral_tolerance);
  EXPECT_EQ(result.reason, "adaptive/fine-grid disagreement exceeds tolerance");
}

TEST(ConditioningReference, EvenConvergedFixedGridsAreNotContinuousErrorCertificates)
{
  const auto result = pc::conditioning_reference_edge(1, 1,
    [](double t) {const double x = t - .1234; return 1.0 + 100 * std::exp(-1e10 * x * x);});
  ASSERT_TRUE(result.passed);
  const double analytic = 1 + 100 * std::sqrt(std::acos(-1.0) / 1e10);
  EXPECT_GT(analytic - result.fine_cost, pc::conditioning_integral_tolerance);
}

TEST(ConditioningReference, ReversedEdgeAndOverflowAreHandledExplicitly)
{
  const auto forward = pc::conditioning_reference_edge(2, .5,
    [](double t) {return 1.0 + std::exp(t);});
  const auto reversed = pc::conditioning_reference_edge(2, .5,
    [](double t) {return 1.0 + std::exp(1 - t);});
  ASSERT_TRUE(forward.passed && reversed.passed);
  EXPECT_NEAR(forward.fine_cost, reversed.fine_cost, 1e-12);
  EXPECT_FALSE(pc::conditioning_reference_edge(std::numeric_limits<double>::max(), 1,
      [](double) {return 2.0;}).valid);
}

TEST(ConditioningReference, IndependentInvocationsDoNotShareGridState)
{
  std::atomic<unsigned> failed{0};
  std::vector<std::thread> workers;
  for (unsigned thread = 0; thread < 8; ++thread) {
    workers.emplace_back([&failed, thread]() {
        for (unsigned repeat = 0; repeat < 20; ++repeat) {
          const auto result = pc::conditioning_reference_edge(2, .01,
            [thread](double) {return 1.0 + thread;});
          if (!result.passed || std::abs(result.fine_cost - 2 * (1.0 + thread)) > 1e-12) {++failed;}
        }
      });
  }
  for (auto & worker : workers) {worker.join();}
  EXPECT_EQ(failed.load(), 0u);
}
