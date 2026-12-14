#include "panda_manipulation_cpp/ik_consistency.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace panda_manipulation_cpp;
namespace
{
const std::vector<std::string> names{"panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
  "panda_joint5", "panda_joint6", "panda_joint7"};
const std::vector<double> low{-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
const std::vector<double> high{2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};
const std::vector<double> home{0., -0.785, 0., -2.356, 0., 1.571, 0.785};
}

TEST(IKConsistency, ZeroLeavesAllLegacyPredictionModesUnconstrained)
{
  for (unsigned int mode : {0u, 1u, 2u}) {
    EXPECT_FALSE(wrist_consistency_requested(mode, "legacy_source", "legacy_phase", 0.));
  }
}

TEST(IKConsistency, OnlyDeclaredModePhaseAndExactFiniteWindowAreAdmitted)
{
  EXPECT_TRUE(wrist_consistency_requested(0, "READY_WORLD", "ATTACHED_DESCENT", 0.05));
  for (double value : {-0.01, 0.01, 0.051, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {EXPECT_THROW(wrist_consistency_requested(0, "READY_WORLD", "ATTACHED_DESCENT", value), std::invalid_argument);}
  for (unsigned int mode : {1u, 2u}) {
    EXPECT_THROW(wrist_consistency_requested(mode, "READY_WORLD", "ATTACHED_DESCENT", 0.05), std::invalid_argument);
  }
  EXPECT_THROW(wrist_consistency_requested(0, "ATTACHED_TRANSFER", "ATTACHED_DESCENT", 0.05), std::invalid_argument);
  EXPECT_THROW(wrist_consistency_requested(0, "READY_WORLD", "ATTACHED_LIFT", 0.05), std::invalid_argument);
}

TEST(IKConsistency, OtherJointsRetainTheirWholeOriginalDomain)
{
  const auto limits = wrist_consistency_limits(names, home, low, high, 0.05);
  ASSERT_EQ(limits.size(), 7u);
  for (std::size_t i = 0; i < 6; ++i) {EXPECT_DOUBLE_EQ(limits[i], high[i] - low[i]);}
  EXPECT_DOUBLE_EQ(limits[6], 0.05);
}

TEST(IKConsistency, AllFourGeometryProposalsRetainOriginalWindowMargin)
{
  for (double value : {-2.788602265763331, 1.923786714621359, 0.3529903878264622, -1.2178059389684341}) {
    auto seed = home; seed[6] = value;
    EXPECT_NO_THROW(wrist_consistency_limits(names, seed, low, high, 0.05));
  }
  for (double value : {-2.85, 2.85}) {
    auto seed = home; seed[6] = value;
    EXPECT_THROW(wrist_consistency_limits(names, seed, low, high, 0.05), std::invalid_argument);
  }
}

TEST(IKConsistency, ModelOrderDimensionsBoundsAndFiniteSeedAreRequired)
{
  auto bad_names = names; bad_names[6] = "other";
  EXPECT_THROW(wrist_consistency_limits(bad_names, home, low, high, 0.05), std::invalid_argument);
  auto seed = home; seed.pop_back();
  EXPECT_THROW(wrist_consistency_limits(names, seed, low, high, 0.05), std::invalid_argument);
  seed = home; seed[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(wrist_consistency_limits(names, seed, low, high, 0.05), std::invalid_argument);
  seed = home; seed[0] = 3.;
  EXPECT_THROW(wrist_consistency_limits(names, seed, low, high, 0.05), std::invalid_argument);
  auto upper = high; upper[1] = low[1];
  EXPECT_THROW(wrist_consistency_limits(names, home, low, upper, 0.05), std::invalid_argument);
}

TEST(IKConsistency, ReturnedJointIsCheckedDirectlyNotModuloWrapped)
{
  EXPECT_TRUE(wrist_consistency_satisfied(0., 0.05, 0.05));
  EXPECT_FALSE(wrist_consistency_satisfied(0., 0.050001, 0.05));
  EXPECT_FALSE(wrist_consistency_satisfied(-2.8, 2.8, 0.05));
  EXPECT_FALSE(wrist_consistency_satisfied(0., std::numeric_limits<double>::quiet_NaN(), 0.05));
}
