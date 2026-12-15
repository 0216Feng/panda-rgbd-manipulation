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
