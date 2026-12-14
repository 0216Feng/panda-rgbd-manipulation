#include "panda_manipulation_cpp/conditioning_quadrature.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <thread>
#include <vector>

namespace pc = panda_manipulation_cpp;

TEST(ConditioningQuadrature, ConstantDensityAndZeroEdgeKeepLengthUnits)
{
  const auto constant = pc::conditioning_motion_integral(2.0, [](double) {return 3.0;});
  ASSERT_TRUE(constant.valid);
  EXPECT_NEAR(constant.cost, 6.0, 1e-12);
  EXPECT_EQ(constant.samples, 17u);
  const auto zero = pc::conditioning_motion_integral(0.0, [](double) {return 2.0;});
  ASSERT_TRUE(zero.valid);
  EXPECT_EQ(zero.cost, 0.0);
  EXPECT_EQ(zero.samples, 2u);
}

TEST(ConditioningQuadrature, PolynomialAndSmoothFunctionsMatchAnalyticIntegrals)
{
  const auto polynomial = pc::conditioning_motion_integral(4.0,
    [](double t) {return 1.0 + 2.0 * t + 3.0 * t * t;});
  ASSERT_TRUE(polynomial.valid);
  EXPECT_NEAR(polynomial.cost, 12.0, 1e-12);
  const auto smooth = pc::conditioning_motion_integral(1.0,
    [](double t) {return 2.0 + std::sin(12.0 * t);});
  ASSERT_TRUE(smooth.valid);
  EXPECT_NEAR(smooth.cost, 2.0 + (1.0 - std::cos(12.0)) / 12.0, 1e-8);
  EXPECT_LE(smooth.reported_relative_error, pc::conditioning_integral_tolerance);
  EXPECT_LE(smooth.samples, pc::conditioning_integral_sample_limit);
}

TEST(ConditioningQuadrature, ReversalPreservesSymmetricEdgeCost)
{
  const auto forward = pc::conditioning_motion_integral(1.2,
    [](double t) {return 1.0 + std::exp(t);});
  const auto reverse = pc::conditioning_motion_integral(1.2,
    [](double t) {return 1.0 + std::exp(1.0 - t);});
  ASSERT_TRUE(forward.valid && reverse.valid);
  EXPECT_NEAR(forward.cost, reverse.cost, 1e-12);
  EXPECT_GE(forward.cost, 1.2);
}

TEST(ConditioningQuadrature, InvalidLengthsFailBeforeCallingDensity)
{
  for (const auto length : {-1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    const auto result = pc::conditioning_motion_integral(length,
      [](double) {ADD_FAILURE(); return 1.0;});
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(std::isinf(result.cost));
    EXPECT_EQ(result.samples, 0u);
  }
}

TEST(ConditioningQuadrature, InvalidDensitiesAndExceptionsFailClosed)
{
  for (const auto value : {0.9, -1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    const auto result = pc::conditioning_motion_integral(1.0, [value](double) {return value;});
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(std::isinf(result.cost));
    EXPECT_EQ(result.samples, 1u);
  }
  const auto threw = pc::conditioning_motion_integral(1.0,
    [](double) -> double {throw std::runtime_error("fixture");});
  EXPECT_FALSE(threw.valid);
  EXPECT_EQ(threw.samples, 1u);
}

TEST(ConditioningQuadrature, EndpointsAndInteriorAreCheckedEvenOnZeroEdges)
{
  const auto endpoint = pc::conditioning_motion_integral(0.0,
    [](double t) {return t == 1.0 ? std::numeric_limits<double>::quiet_NaN() : 1.0;});
  EXPECT_FALSE(endpoint.valid);
  EXPECT_EQ(endpoint.samples, 2u);
  const auto interior = pc::conditioning_motion_integral(1.0,
    [](double t) {return t == .5 ? std::numeric_limits<double>::infinity() : 1.0;});
  EXPECT_FALSE(interior.valid);
  EXPECT_EQ(interior.samples, 3u);
}

TEST(ConditioningQuadrature, UnresolvedReportedErrorRejectsWithinBoundedWork)
{
  const auto difficult = pc::conditioning_motion_integral(1.0,
    [](double t) {return 1.0 + (t < 0.1234 ? 100.0 : 0.0);});
  EXPECT_FALSE(difficult.valid);
  EXPECT_TRUE(std::isinf(difficult.cost));
  EXPECT_GT(difficult.reported_relative_error, pc::conditioning_integral_tolerance);
  EXPECT_LE(difficult.samples, pc::conditioning_integral_sample_limit);
}

TEST(ConditioningQuadrature, AggregateOverflowDoesNotReturnAnAcceptedFiniteCost)
{
  const auto result = pc::conditioning_motion_integral(std::numeric_limits<double>::max(),
    [](double) {return 201.0;});
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(std::isinf(result.cost));
}

TEST(ConditioningQuadrature, EmbeddedErrorEstimateIsNotACertificateForNarrowPeaks)
{
  const auto narrow = pc::conditioning_motion_integral(1.0,
    [](double t) {const double x = t - .1234; return 1.0 + 100.0 * std::exp(-1e10 * x * x);});
  ASSERT_TRUE(narrow.valid);
  const double analytic = 1.0 + 100.0 * std::sqrt(std::acos(-1.0) / 1e10);
  EXPECT_GT(analytic - narrow.cost, pc::conditioning_integral_tolerance);
  EXPECT_LT(narrow.reported_relative_error, pc::conditioning_integral_tolerance);
}

TEST(ConditioningQuadrature, InvocationStateIsLocalAcrossConcurrentRequests)
{
  std::atomic<unsigned> failed{0};
  std::vector<std::thread> workers;
  for (unsigned thread = 0; thread < 8; ++thread) {
    workers.emplace_back([&failed, thread]() {
        for (unsigned repeat = 0; repeat < 125; ++repeat) {
          const double density = 1.0 + thread;
          const auto result = pc::conditioning_motion_integral(2.0,
            [density](double) {return density;});
          if (!result.valid || std::abs(result.cost - 2 * density) > 1e-12 || result.samples != 17) {
            ++failed;
          }
        }
      });
  }
  for (auto & worker : workers) {worker.join();}
  EXPECT_EQ(failed.load(), 0u);
}
