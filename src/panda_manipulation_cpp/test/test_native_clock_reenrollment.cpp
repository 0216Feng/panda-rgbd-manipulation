#include <gtest/gtest.h>
#include <panda_manipulation_cpp/native_clock_reenrollment.hpp>

namespace
{
using panda_manipulation_cpp::NativeClockReenrollment;
using panda_manipulation_cpp::NativeRawClockEvidence;
constexpr std::int64_t start = 17'000'000'000;
constexpr std::int64_t ms = 1'000'000;

NativeRawClockEvidence raw_at(std::int64_t at)
{
  return {4'000'000'000, 4'180'000'000, at - 320 * ms, at - 5 * ms, 85, true, false};
}

TEST(NativeClockReenrollment, OnlyOneFreshNodeWithinTheOriginalVisionWindow)
{
  NativeClockReenrollment recovery;
  const auto deadline = recovery.open_vision_window(start);
  EXPECT_EQ(deadline, start + NativeClockReenrollment::vision_wait_ns);
  EXPECT_TRUE(recovery.request(start + ms, 0, raw_at(start + ms), true, true, true));
  EXPECT_FALSE(recovery.record_validated_pose(start + 2 * ms, 4'200'000'000, 4'140'000'000));
  EXPECT_TRUE(recovery.start_replacement(start + 3 * ms));
  EXPECT_FALSE(recovery.start_replacement(start + 4 * ms));
  EXPECT_EQ(recovery.open_vision_window(start + 700 * ms), deadline);
  EXPECT_FALSE(recovery.request(start + 800 * ms, 0, raw_at(start + 800 * ms), true, true, true));
  EXPECT_TRUE(recovery.record_validated_pose(start + 900 * ms, 4'400'000'000, 4'350'000'000));
  EXPECT_FALSE(recovery.record_validated_pose(start + 901 * ms, 4'400'000'000, 4'350'000'000));
}

TEST(NativeClockReenrollment, NoRecoveryForWrongAuthorityOrClockConfigurationOrCommands)
{
  NativeClockReenrollment recovery;
  recovery.open_vision_window(start);
  const auto at = start + ms;
  EXPECT_FALSE(recovery.request(at, 0, raw_at(at), false, true, true));
  EXPECT_FALSE(recovery.request(at, 0, raw_at(at), true, false, true));
  EXPECT_FALSE(recovery.request(at, 0, raw_at(at), true, true, false));
  EXPECT_FALSE(recovery.recovery_requested());
}

TEST(NativeClockReenrollment, RejectsRegressingOrMissingOrStaleClockEvidence)
{
  NativeClockReenrollment recovery;
  recovery.open_vision_window(start);
  const auto at = start + ms;
  auto data = raw_at(at);
  data.intact = false;
  EXPECT_FALSE(recovery.request(at, 0, data, true, true, true));
  data = raw_at(at);
  data.last_stamp_ns = data.first_stamp_ns;
  EXPECT_FALSE(recovery.request(at, 0, data, true, true, true));
  data = raw_at(at);
  data.last_receipt_ns = at - 151 * ms;
  EXPECT_FALSE(recovery.request(at, 0, data, true, true, true));
  data = raw_at(at);
  data.last_receipt_ns = at + ms;
  EXPECT_FALSE(recovery.request(at, 0, data, true, true, true));
  EXPECT_FALSE(recovery.request(at, 0, {}, true, true, true));
}

TEST(NativeClockReenrollment, APreviouslyStartedClockCannotTriggerReenrollment)
{
  NativeClockReenrollment recovery;
  recovery.open_vision_window(start);
  const auto at = start + ms;
  auto evidence = raw_at(at);
  evidence.native_positive_seen = true;
  EXPECT_FALSE(recovery.request(at, 0, evidence, true, true, true));
  EXPECT_FALSE(recovery.request(at, 4'200'000'000, raw_at(at), true, true, true));
}

TEST(NativeClockReenrollment, ReservesTimeForASecondAttemptAndCannotExtendIt)
{
  NativeClockReenrollment recovery;
  const auto deadline = recovery.open_vision_window(start);
  const auto half = start + NativeClockReenrollment::vision_wait_ns / 2;
  EXPECT_FALSE(recovery.request(half, 0, raw_at(half), true, true, true));
  EXPECT_TRUE(recovery.request(half - ms, 0, raw_at(half - ms), true, true, true));
  EXPECT_FALSE(recovery.start_replacement(deadline));
  EXPECT_EQ(recovery.open_vision_window(deadline + 1), deadline);
  EXPECT_FALSE(recovery.record_validated_pose(deadline + 1, 4'250'000'000, 4'120'000'000));
}

TEST(NativeClockReenrollment, AReplacementWithNoLocalRosTimeCannotPass)
{
  NativeClockReenrollment recovery;
  const auto deadline = recovery.open_vision_window(start);
  EXPECT_TRUE(recovery.request(start + ms, 0, raw_at(start + ms), true, true, true));
  EXPECT_TRUE(recovery.start_replacement(start + 2 * ms));
  EXPECT_FALSE(recovery.record_validated_pose(start + 30 * ms, 0, 4'120'000'000));
  EXPECT_FALSE(recovery.record_validated_pose(deadline, 4'250'000'000, 4'120'000'000));
  EXPECT_EQ(recovery.accepted_now_ns(), 0);
}

TEST(NativeClockReenrollment, HealthyStartupDoesNotRequireAnyRestart)
{
  NativeClockReenrollment recovery;
  recovery.open_vision_window(start);
  EXPECT_TRUE(recovery.record_validated_pose(start + ms, 4'250'000'000, 4'120'000'000));
  EXPECT_FALSE(recovery.request(start + 2 * ms, 0, raw_at(start + 2 * ms), true, true, true));
  EXPECT_FALSE(recovery.recovery_requested());
  EXPECT_FALSE(recovery.replacement_started());
}
}  // namespace
