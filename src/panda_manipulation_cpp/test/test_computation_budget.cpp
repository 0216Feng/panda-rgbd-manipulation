#include "panda_manipulation_cpp/computation_budget.hpp"
#include <gtest/gtest.h>
using panda_manipulation_cpp::ComputationBudget;

TEST(ComputationBudget, ControllerWaitIsExcludedAndRecoveryDoesNotReset)
{
  double now=1.;ComputationBudget budget([&](){return now;});budget.start();
  now=5.;EXPECT_DOUBLE_EQ(budget.admit("initial_task_search"),36.);
  budget.pause_controller("/arm");now=105.;budget.resume_controller("/arm",true);
  now=108.;EXPECT_DOUBLE_EQ(budget.admit("recovery_retry_search"),33.);
  budget.finish(true);EXPECT_DOUBLE_EQ(budget.consumed(),7.);
  EXPECT_THROW(budget.start(),std::runtime_error);
}

TEST(ComputationBudget, ExhaustionRejectsControllerAndLateSuccess)
{
  double now=1.;ComputationBudget budget([&](){return now;});budget.start();now=41.;
  EXPECT_THROW(budget.pause_controller("/arm"),std::runtime_error);
  EXPECT_TRUE(budget.exhausted());budget.finish(false);
  EXPECT_THROW(budget.finish(true),std::runtime_error);
  EXPECT_THROW(budget.admit("retry"),std::runtime_error);
}

TEST(ComputationBudget, OverlapAndWrongControllerCannotAlterExclusion)
{
  double now=1.;ComputationBudget budget([&](){return now;});budget.start();budget.pause_controller("/arm");
  EXPECT_THROW(budget.pause_controller("/hand"),std::runtime_error);
  EXPECT_THROW(budget.resume_controller("/hand",true),std::runtime_error);
  EXPECT_THROW(budget.finish(true),std::runtime_error);
}

TEST(ComputationBudget, OriginalMonotonicEventsRetainNonterminalObservations)
{
  double now=1.;ComputationBudget budget([&](){return now;});budget.start();now=2.;budget.observe();
  EXPECT_EQ(budget.events().size(),2u);EXPECT_DOUBLE_EQ(budget.consumed(),1.);
  now=0.;EXPECT_THROW(budget.check(),std::runtime_error);
}
