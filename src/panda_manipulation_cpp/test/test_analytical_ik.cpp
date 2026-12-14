#include "panda_manipulation_cpp/analytical_ik.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
using panda_manipulation_cpp::propose_hand_branches;
using Joints = std::array<double, 7>;
const Joints low{-2.8973,-1.7628,-2.8973,-3.0718,-2.8973,-.0175,-2.8973};
const Joints high{2.8973,1.7628,2.8973,-.0698,2.8973,3.7525,2.8973};
const Joints pose{.307,0.,.590,1.,0.,0.,0.};

TEST(AnalyticalIk, EmitsStableModelBoundedCandidates)
{
  const auto candidates = propose_hand_branches(pose, low, high);
  ASSERT_FALSE(candidates.empty());
  int previous = -1;
  for (const auto & row : candidates) {
    const int slot = 4 * row.wrist_index + row.branch;
    EXPECT_GT(slot, previous);
    previous = slot;
    EXPECT_NEAR(row.joints[6], low[6] + (row.wrist_index + 1) * .1 * (high[6]-low[6]), 1e-12);
    for (size_t j=0; j<low.size(); ++j) {
      EXPECT_GE(row.joints[j],low[j]); EXPECT_LE(row.joints[j],high[j]);
    }
  }
  auto narrow = high;
  narrow[3] = low[3] + 1e-6;
  EXPECT_TRUE(propose_hand_branches(pose,low,narrow).empty());
}

TEST(AnalyticalIk, RejectsMalformedInputsAndUnreachablePose)
{
  EXPECT_THROW(propose_hand_branches(pose,high,low),std::invalid_argument);
  auto bad = pose; bad[6] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(propose_hand_branches(bad,low,high),std::invalid_argument);
  bad = pose; bad[3] = 0.;
  EXPECT_THROW(propose_hand_branches(bad,low,high),std::invalid_argument);
  bad = pose; bad[0] = 5.;
  EXPECT_TRUE(propose_hand_branches(bad,low,high).empty());
}
}
