#include <gtest/gtest.h>
#include "panda_manipulation_cpp/initial_joint_ingress.hpp"

TEST(InitialJointIngress, WaitsForHalfOfTheOriginalWindowAndOnlyChecksOnce)
{
  using Guard = panda_manipulation_cpp::InitialJointIngress;
  Guard inlet;
  EXPECT_FALSE(inlet.begin_check(Guard::check_after_ns - 1, false));
  EXPECT_FALSE(inlet.begin_check(Guard::check_after_ns, true));
  EXPECT_FALSE(inlet.begin_check(Guard::deadline_ns, false));
  EXPECT_TRUE(inlet.begin_check(Guard::check_after_ns, false));
  EXPECT_FALSE(inlet.begin_check(Guard::check_after_ns + 1, false));
}

TEST(InitialJointIngress, CannotReopenAnAbsentForeignOrAmbiguousStream)
{
  using Guard = panda_manipulation_cpp::InitialJointIngress;
  for (const auto count : {0U, 2U}) {
    Guard inlet;
    ASSERT_TRUE(inlet.begin_check(Guard::check_after_ns, false));
    EXPECT_FALSE(inlet.activate(Guard::check_after_ns, 42, false, count, true));
    EXPECT_EQ(inlet.lease(), 1U);
    EXPECT_FALSE(inlet.activate(Guard::check_after_ns + 1, 43, false, 1, true));
  }
  Guard other;
  ASSERT_TRUE(other.begin_check(Guard::check_after_ns, false));
  EXPECT_FALSE(other.activate(Guard::check_after_ns, 42, false, 1, false));
  EXPECT_EQ(other.lease(), 1U);
}

TEST(InitialJointIngress, DoesNotReplaceAReceivedSampleOrExtendTheDeadline)
{
  using Guard = panda_manipulation_cpp::InitialJointIngress;
  Guard received;
  ASSERT_TRUE(received.begin_check(Guard::check_after_ns, false));
  EXPECT_FALSE(received.activate(Guard::check_after_ns + 1, 44, true, 1, true));
  Guard late;
  ASSERT_TRUE(late.begin_check(Guard::check_after_ns, false));
  EXPECT_FALSE(late.activate(Guard::deadline_ns, 44, false, 1, true));
  Guard no_clock;
  ASSERT_TRUE(no_clock.begin_check(Guard::check_after_ns, false));
  EXPECT_FALSE(no_clock.activate(Guard::check_after_ns + 1, 0, false, 1, true));
  EXPECT_EQ(late.lease(), 1U);
}

TEST(InitialJointIngress, OnlyCurrentLeaseWithStrictlyNewStampFeedsTheValidator)
{
  using Guard = panda_manipulation_cpp::InitialJointIngress;
  Guard inlet;
  EXPECT_EQ(inlet.classify(1, -1), Guard::Receipt::current);
  EXPECT_EQ(inlet.classify(2, 50), Guard::Receipt::wrong_lease);
  ASSERT_TRUE(inlet.begin_check(Guard::check_after_ns, false));
  ASSERT_TRUE(inlet.activate(Guard::deadline_ns - 1, 50, false, 1, true));
  ASSERT_EQ(inlet.lease(), 2U);
  EXPECT_EQ(inlet.classify(1, 51), Guard::Receipt::wrong_lease);
  EXPECT_EQ(inlet.classify(2, 50), Guard::Receipt::before_watermark);
  EXPECT_EQ(inlet.classify(2, 49), Guard::Receipt::before_watermark);
  EXPECT_EQ(inlet.classify(2, 51), Guard::Receipt::current);
  EXPECT_FALSE(inlet.activate(Guard::check_after_ns + 1, 51, false, 1, true));
  EXPECT_FALSE(inlet.begin_check(Guard::check_after_ns + 1, false));
}
