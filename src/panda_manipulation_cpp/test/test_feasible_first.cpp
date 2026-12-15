#include <gtest/gtest.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include "panda_manipulation_cpp/feasible_first.hpp"

using namespace panda_manipulation_cpp::staged;

namespace
{
class FeasibleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto space = std::make_shared<ob::RealVectorStateSpace>(2);
    space->setBounds(-2., 2.);
    si = std::make_shared<ob::SpaceInformation>(space);
    si->setStateValidityCheckingResolution(0.001);
    si->setStateValidityChecker([this](const ob::State * state) {
      const auto * q = state->as<ob::RealVectorStateSpace::StateType>()->values;
      return !blocked || std::hypot(q[0], q[1]) >= 0.4;
    });
    si->setup();
    objective = std::make_shared<ob::PathLengthOptimizationObjective>(si);
  }

  og::PathGeometric seed()
  {
    og::PathGeometric path(si);
    for (double x : {-1., 0., 1.}) {
      ob::ScopedState<> state(si->getStateSpace());
      state[0] = x;
      state[1] = x == 0. ? 1. : 0.;
      path.append(state.get());
    }
    return path;
  }

  ob::SpaceInformationPtr si;
  ob::OptimizationObjectivePtr objective;
  bool blocked{false};
};

TEST(FeasibleMargin, RequiresFiniteDistanceAndRejectsTheFirstPilot)
{
  EXPECT_FALSE(enough_clearance(0.000936));
  EXPECT_FALSE(enough_clearance(0.005));
  EXPECT_FALSE(enough_clearance(-0.001));
  EXPECT_FALSE(enough_clearance(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_TRUE(enough_clearance(0.007));
  EXPECT_TRUE(enough_clearance(0.015));
}

TEST(FeasibleDeadline, ExpiredWindowCannotPoisonFutureChecks)
{
  ShortcutDeadline guard;
  EXPECT_FALSE(guard.expired());
  {
    ShortcutDeadline::Window window(guard, Clock::now() - std::chrono::seconds(1));
    EXPECT_TRUE(guard.expired());
  }
  EXPECT_FALSE(guard.expired());
}

TEST(FeasibleRange, CapOnlyAffectsLongOrAutomaticExtensions)
{
  EXPECT_DOUBLE_EQ(extension_range(0.0), 0.35);
  EXPECT_DOUBLE_EQ(extension_range(0.12), 0.12);
  EXPECT_DOUBLE_EQ(extension_range(4.5), 0.35);
  EXPECT_THROW(extension_range(-0.1), std::invalid_argument);
  EXPECT_THROW(extension_range(std::numeric_limits<double>::infinity()), std::invalid_argument);
}

class VaryingCost : public ob::OptimizationObjective
{
public:
  explicit VaryingCost(const ob::SpaceInformationPtr & si) : ob::OptimizationObjective(si) {}
  ob::Cost stateCost(const ob::State * state) const override
  {
    return ob::Cost(2. + 0.4 * state->as<ob::RealVectorStateSpace::StateType>()->values[1]);
  }
  ob::Cost motionCost(const ob::State * a, const ob::State * b) const override
  {
    return ob::Cost(fine_cost(si_, a, b, *this));
  }
};

TEST_F(FeasibleTest, BendPreservesEndpointsAndLowersTheEvaluatedIntegral)
{
  auto source = seed();
  og::PathGeometric line(si);
  line.append(source.getState(0));
  line.append(source.getState(2));
  auto metric = std::make_shared<VaryingCost>(si);
  EXPECT_NEAR(line.cost(metric).value(), 4., 1e-12);
  Bend r;
  bend_direct(line, metric, ob::plannerNonTerminatingCondition(), r);
  EXPECT_GT(r.checked, 0u);
  EXPECT_LT(r.final, r.initial);
  EXPECT_TRUE(line.check());
  EXPECT_TRUE(si->equalStates(line.getState(0), source.getState(0)));
  EXPECT_TRUE(si->equalStates(line.getState(line.getStateCount() - 1), source.getState(2)));
  EXPECT_NEAR(line.cost(metric).value(), r.final, 1e-12);
}

TEST_F(FeasibleTest, BlockedOrExpiredCurvePreservesTheIncumbent)
{
  auto source = seed();
  og::PathGeometric line(si);
  line.append(source.getState(0));
  line.append(source.getState(2));
  si->setStateValidityChecker([](const ob::State * s) {
    return s->as<ob::RealVectorStateSpace::StateType>()->values[1] >= 0;
  });
  auto metric = std::make_shared<VaryingCost>(si);
  Bend expired, blocked_curve;
  bend_direct(line, metric, ob::plannerAlwaysTerminatingCondition(), expired);
  EXPECT_EQ(expired.checked, 0u);
  bend_direct(line, metric, ob::plannerNonTerminatingCondition(), blocked_curve);
  EXPECT_GT(blocked_curve.checked, 0u);
  EXPECT_EQ(line.getStateCount(), 2u);
  EXPECT_DOUBLE_EQ(blocked_curve.initial, blocked_curve.final);
}

TEST_F(FeasibleTest, FreeChordPreservesEndpoints)
{
  auto path = seed();
  const auto before = seed();
  Refinement r;
  ASSERT_TRUE(shorten(path, objective, ob::plannerNonTerminatingCondition(), r));
  ASSERT_EQ(path.getStateCount(), 2u);
  EXPECT_DOUBLE_EQ(path.length(), 2.);
  EXPECT_LT(r.final_cost, r.first_cost);
  EXPECT_TRUE(si->equalStates(before.getState(0), path.getState(0)));
  EXPECT_TRUE(si->equalStates(before.getState(2), path.getState(1)));
}

TEST_F(FeasibleTest, SmoothBypassHasIndependentEdgeValidation)
{
  blocked = true;
  auto path = seed();
  Refinement stats;
  ArchStats arch;
  ASSERT_TRUE(shorten(path, objective, ob::plannerNonTerminatingCondition(), stats, &arch));
  ASSERT_EQ(arch.selected, 1u);
  EXPECT_TRUE(path.check());
  EXPECT_GT(path.length(), 2.);
  EXPECT_LT(stats.final_cost, stats.first_cost);
  EXPECT_EQ(path.getStateCount(), 17u);
}

TEST_F(FeasibleTest, RejectsCutAcrossBarrier)
{
  blocked = true;
  auto path = seed();
  ASSERT_TRUE(path.check());
  Refinement r;
  ASSERT_TRUE(shorten(path, objective, ob::plannerNonTerminatingCondition(), r));
  EXPECT_TRUE(path.check());
  EXPECT_GT(path.length(), 2.);
  EXPECT_LE(r.final_cost, r.first_cost);
  EXPECT_LE(r.attempts, 256u);
}

TEST_F(FeasibleTest, ExpiredOrInvalidSeedDoesNotStartOptimization)
{
  auto path = seed();
  Refinement r;
  EXPECT_FALSE(shorten(path, objective, ob::plannerAlwaysTerminatingCondition(), r));
  EXPECT_EQ(r.attempts, 0u);
  path.getState(1)->as<ob::RealVectorStateSpace::StateType>()->values[1] = 0.;
  blocked = true;
  EXPECT_FALSE(shorten(path, objective, ob::plannerNonTerminatingCondition(), r));
  EXPECT_EQ(r.attempts, 0u);
}
}  // namespace
