#include "panda_manipulation_cpp/payload_recovery_admission.hpp"
#include "panda_manipulation_cpp/native_lift_probe.hpp"
#include <gtest/gtest.h>

using namespace panda_manipulation_cpp;
namespace
{
RecoveryPose pose(double x = .53)
{
  RecoveryPose result;
  result.frame_id = "world";
  result.pose.position.x = x;
  result.pose.position.z = .76;
  result.pose.orientation.w = 1.;
  return result;
}
RecoveryAdmissionEvidence evidence()
{
  RecoveryHandFeedback hand{panda_start_joint_names(), std::vector<double>(9, 0.), std::vector<double>(9, 0.), .01, .01};
  hand.positions[7] = hand.positions[8] = .035;
  RecoveryAdmissionEvidence result{100., 100.34, {"gripper_recovery_open", 4, 0, true, false, hand}, hand,
    pose(.52), {100.33, {}, {}}, {}};
  for (std::uint64_t index = 0; index < 10; ++index) {result.samples.push_back({index + 1, 100.05 + index * .03, pose()});}
  return result;
}
class RejectedRecovery : public testing::TestWithParam<std::string> {};
}

TEST(RecoveryAdmission, FreshSupportedReleasedMeasurementIsReturnedByValue)
{
  const auto data = evidence();
  ASSERT_TRUE(recovery_admission_errors(data).empty());
  auto admitted = admitted_recovery_scene_pose(data, 100.35);
  EXPECT_EQ(admitted.pose.position.x, .53);
  admitted.pose.position.x = 9.;
  EXPECT_EQ(data.samples.back().pose.pose.position.x, .53);
  EXPECT_TRUE(unchanged_recovery_release_errors(data, data).empty());
}

TEST(NativeRecovery, StationarityAcknowledgementHasBoundedCheckpointIdentity)
{
  const std::string ack = R"({"policy":"native_failed_lift_recovery_v1","opened_monotonic_s":100,"stationarity":{"final_state":"SUCCESS","errors":[],"execution_modified":false,"elapsed_s":1.1,"latest_receipt_age_s":0.01}})";
  EXPECT_TRUE(native_recovery_acknowledged(ack, 100.));
  EXPECT_FALSE(native_recovery_acknowledged(ack, 101.));
  EXPECT_FALSE(native_recovery_acknowledged(ack, 0.));
  EXPECT_FALSE(native_recovery_acknowledged(std::string(500001, ' '), 100.));
  EXPECT_FALSE(native_recovery_acknowledged("{}", 100.));
  EXPECT_FALSE(native_recovery_acknowledged("[", 100.));
}

TEST(NativeRecovery, AmbiguousOrFailedAcknowledgementCannotAdmitMotion)
{
  for (const auto & report : {
      R"({"final_state":"FAILED","errors":[],"execution_modified":false,"elapsed_s":1.1,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","errors":["moving"],"execution_modified":false,"elapsed_s":1.1,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","errors":[],"execution_modified":true,"elapsed_s":1.1,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","errors":[],"execution_modified":false,"elapsed_s":0.9,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","errors":[],"execution_modified":false,"elapsed_s":2.1,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","errors":[],"execution_modified":false,"elapsed_s":1.1,"latest_receipt_age_s":0.6})",
      R"({"final_state":"SUCCESS","errors":[],"execution_modified":false,"elapsed_s":true,"latest_receipt_age_s":0.01})",
      R"({"final_state":"SUCCESS","final_state":"FAILED","errors":[],"execution_modified":false,"elapsed_s":1.1,"latest_receipt_age_s":0.01})"})
  {
    const auto ack = std::string(R"({"policy":"native_failed_lift_recovery_v1","opened_monotonic_s":100,"stationarity":)") + report + '}';
    EXPECT_FALSE(native_recovery_acknowledged(ack, 100.));
  }
  EXPECT_FALSE(native_recovery_acknowledged(R"({"policy":"native_failed_lift_recovery_v1","policy":"other","opened_monotonic_s":100,"stationarity":{}})", 100.));
}

TEST_P(RejectedRecovery, EveryGateIsMandatory)
{
  auto data = evidence();
  const auto damage = GetParam();
  if (damage == "open_failure") {data.open_result.error_code = -5;}
  else if (damage == "open_promoted") {data.open_result.action_failure_promoted = true;}
  else if (damage == "wrong_stage") {data.open_result.stage = "gripper_open";}
  else if (damage == "wrong_status") {data.open_result.action_status = 6;}
  else if (damage == "open_not_success") {data.open_result.success = false;}
  else if (damage == "open_closed") {data.open_result.measured_feedback.positions.back() = .024;}
  else if (damage == "open_stale") {data.open_result.measured_feedback.receipt_age_s = .6;}
  else if (damage == "hand_closed") {data.hand_feedback.positions.back() = .024;}
  else if (damage == "hand_moving") {data.hand_feedback.velocities[0] = .03;}
  else if (damage == "finger_moving") {data.hand_feedback.velocities.back() = .003;}
  else if (damage == "hand_stale") {data.hand_feedback.header_age_s = .2;}
  else if (damage == "hand_names") {std::reverse(data.hand_feedback.joint_names.begin(), data.hand_feedback.joint_names.end());}
  else if (damage == "hand_short") {data.hand_feedback.positions.pop_back();}
  else if (damage == "hand_nan") {data.hand_feedback.velocities.back() = std::numeric_limits<double>::quiet_NaN();}
  else if (damage == "contact") {data.released_contacts.left = {"target_cube"};}
  else if (damage == "right_contact") {data.released_contacts.right = {"target_cube"};}
  else if (damage == "contact_stale") {data.released_contacts.received_monotonic_s = 100.01;}
  else if (damage == "contact_preopen") {data.released_contacts.received_monotonic_s = 99.;}
  else if (damage == "deadline") {data.admitted_monotonic_s = 103.1;}
  else if (damage == "clock_reverse") {data.opened_monotonic_s = 101.;}
  else if (damage == "sample_count") {data.samples.pop_back();}
  else if (damage == "sequence") {data.samples.back().sequence = data.samples[data.samples.size() - 2].sequence;}
  else if (damage == "sample_preopen") {data.samples.front().received_monotonic_s = 99.;}
  else if (damage == "sample_future") {data.samples.back().received_monotonic_s = 101.;}
  else if (damage == "repeated_time") {data.samples.back().received_monotonic_s = data.samples[data.samples.size() - 2].received_monotonic_s;}
  else if (damage == "window_short") {
    for (std::size_t index = 0; index < data.samples.size(); ++index) {data.samples[index].received_monotonic_s = 100.24 + index * .01;}
  } else if (damage == "sample_gap") {data.samples[1].received_monotonic_s = 100.20;}
  else if (damage == "stale_pose") {data.admitted_monotonic_s = 100.6; data.released_contacts.received_monotonic_s = 100.59;}
  else if (damage == "frame") {data.samples.back().pose.frame_id = "panda_hand";}
  else if (damage == "nonfinite") {data.samples.back().pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();}
  else if (damage == "nonunit") {data.samples.back().pose.pose.orientation.w = 0.;}
  else if (damage == "support_height") {for (auto & sample : data.samples) {sample.pose.pose.position.z += .11;}}
  else if (damage == "translation") {for (auto & sample : data.samples) {sample.pose.pose.position.x += .11;}}
  else if (damage == "tilt" || damage == "rotation") {
    for (auto & sample : data.samples) {
      auto & q = sample.pose.pose.orientation;
      (damage == "tilt" ? q.x : q.z) = std::sin(.1);
      q.w = std::cos(.1);
    }
  } else if (damage == "unsettled_position") {data.samples.front().pose.pose.position.x += .002;}
  else if (damage == "unsettled_rotation") {
    data.samples.front().pose.pose.orientation.z = std::sin(.02);
    data.samples.front().pose.pose.orientation.w = std::cos(.02);
  } else {FAIL() << "unhandled damage";}
  EXPECT_FALSE(recovery_admission_errors(data).empty()) << damage;
}
INSTANTIATE_TEST_SUITE_P(All, RejectedRecovery, testing::Values(
  "open_failure", "open_promoted", "wrong_stage", "wrong_status", "open_not_success", "open_closed", "open_stale",
  "hand_closed", "hand_moving", "finger_moving", "hand_stale", "hand_names", "hand_short", "hand_nan", "contact",
  "right_contact", "contact_stale", "contact_preopen", "deadline", "clock_reverse", "sample_count", "sequence",
  "sample_preopen", "sample_future", "repeated_time", "window_short", "sample_gap", "stale_pose", "frame",
  "nonfinite", "nonunit", "support_height", "translation", "tilt", "rotation", "unsettled_position", "unsettled_rotation"));

TEST(NativeLiftProbe, UsesDistinctFreshPhysicalReceiptsWithoutInventingSuccess)
{
  RecoveryPoseSample initial{1, 100., pose()}, current{2, 101., pose()};
  current.pose.pose.position.z += .03;
  EXPECT_NEAR(native_probe_delta(initial, current, 100.01, 101.01), .03, 1e-12);
  current.pose.pose.position.z = initial.pose.pose.position.z;
  EXPECT_EQ(native_probe_delta(initial, current, 100.01, 101.01), 0.);
  current.sequence = initial.sequence;
  EXPECT_THROW(native_probe_delta(initial, current, 100.01, 101.01), std::invalid_argument);
  current.sequence = 2;
  EXPECT_THROW(native_probe_delta(initial, current, 100.2, 101.01), std::invalid_argument);
  EXPECT_THROW(native_probe_delta(initial, current, 100.01, 101.2), std::invalid_argument);
  EXPECT_THROW(native_probe_delta(initial, current, 101.01, 100.01), std::invalid_argument);
  current.pose.frame_id = "panda_hand";
  EXPECT_THROW(native_probe_delta(initial, current, 100.01, 101.01), std::invalid_argument);
}

TEST(NativeLiftProbe, AddsOnlyAnOptInProbeBetweenCloseAndLift)
{
  const std::vector<std::string> nominal{"open gripper", "move to pick", "approach object", "close gripper",
    "lift object", "move to place", "lower object", "release gripper", "retreat", "return home"};
  EXPECT_EQ(native_probe_motions(nominal, false), nominal);
  auto expected = nominal;
  expected.insert(expected.begin() + 4, "cartesian_grasp_probe");
  EXPECT_EQ(native_probe_motions(nominal, true), expected);
  EXPECT_THROW(native_probe_motions({}, true), std::invalid_argument);
}

TEST(NativeLiftProbe, PhysicalObservationCopiesCannotMutateReferenceOrLatest)
{
  RecoveryMeasurements measurements;
  EXPECT_THROW(measurements.latest_pose(), std::invalid_argument);
  EXPECT_THROW(measurements.reference_pose(), std::invalid_argument);
  measurements.observe_pose(pose(), 100.);
  auto latest = measurements.latest_pose();
  auto reference = measurements.reference_pose();
  latest.pose.pose.position.x = reference.pose.position.x = 9.;
  EXPECT_EQ(measurements.latest_pose().pose.pose.position.x, .53);
  EXPECT_EQ(measurements.reference_pose().pose.position.x, .53);
}

TEST(NativeLiftProbe, WorldRepresentationUsesLibraryRoundTripAfterAdmissionWithoutMutation)
{
  auto data = evidence();
  for (auto & sample : data.samples) {
    sample.pose.pose.orientation.z = .003;
    sample.pose.pose.orientation.w = std::sqrt(1. - .003 * .003);
  }
  const auto canonical = admitted_recovery_scene_pose(data, 100.35);
  const auto represented = native_world_pose_projection(canonical);
  EXPECT_EQ(represented.frame_id, "world");
  EXPECT_EQ(represented.pose.position, canonical.pose.position);
  EXPECT_LT((recovery_pose(represented).matrix() - recovery_pose(canonical).matrix()).norm(), 1e-12);
  EXPECT_EQ(data.samples.back().pose.pose.orientation.z, .003);
  auto bad = canonical;
  bad.frame_id = "panda_hand";
  EXPECT_THROW(native_world_pose_projection(bad), std::invalid_argument);
  bad = canonical;
  bad.pose.orientation.w = 0.;
  EXPECT_THROW(native_world_pose_projection(bad), std::runtime_error);
}

TEST(RecoveryAdmission, CanonicalizationIsAfterRawAdmissionAndDoesNotMutateIt)
{
  auto data = evidence();
  for (auto & sample : data.samples) {sample.pose.pose.orientation.w = 1.00005;}
  const auto result = admitted_recovery_scene_pose(data, 100.35);
  EXPECT_EQ(result.pose.orientation.w, 1.);
  EXPECT_EQ(data.samples.back().pose.pose.orientation.w, 1.00005);
  EXPECT_THROW(admitted_recovery_scene_pose(data, 100.50), std::invalid_argument);
  EXPECT_THROW(admitted_recovery_scene_pose(data, 100.30), std::invalid_argument);
}
TEST(RecoveryAdmission, QuaternionDoubleCoverDoesNotInventRotationDrift)
{
  auto data = evidence();
  data.samples[0].pose.pose.orientation.w = -1.;
  EXPECT_TRUE(recovery_admission_errors(data).empty());
}
TEST(RecoveryAdmission, ReleaseAndReferenceCannotChangeAcrossSceneUpdate)
{
  const auto before = evidence();
  auto after = before;
  after.open_result.measured_feedback.receipt_age_s += .01;
  EXPECT_FALSE(unchanged_recovery_release_errors(before, after).empty());
  after = before;
  after.reference_pose.pose.position.x += .001;
  EXPECT_FALSE(unchanged_recovery_release_errors(before, after).empty());
  after = before;
  for (auto & sample : after.samples) {sample.pose.pose.position.x += .002;}
  EXPECT_TRUE(recovery_admission_errors(after).empty());
  EXPECT_FALSE(unchanged_recovery_release_errors(before, after).empty());
}
TEST(RecoveryMeasurements, BoundedBufferKeepsDistinctPostOpenSamplesAndFirstReference)
{
  RecoveryMeasurements measured;
  for (int index = 0; index < 50; ++index) {measured.observe_pose(pose(), 100. + index * .03);}
  measured.observe_contacts({}, {}, 101.48);
  EXPECT_EQ(measured.sample_count(), 32U);
  const auto data = evidence();
  const auto result = measured.admission(data.open_result, data.hand_feedback, 101., 101.49);
  ASSERT_EQ(result.samples.size(), 10U);
  EXPECT_EQ(result.samples.front().sequence, 41U);
  EXPECT_EQ(result.samples.back().sequence, 50U);
  EXPECT_EQ(result.reference_pose, pose());
}
TEST(RecoveryMeasurements, RepeatedReceiptsAndInvalidContactsAreNotStored)
{
  RecoveryMeasurements measured;
  measured.observe_pose(pose(), 100.);
  EXPECT_THROW(measured.observe_pose(pose(), 100.), std::invalid_argument);
  EXPECT_THROW(measured.observe_contacts({""}, {}, 100.1), std::invalid_argument);
  measured.observe_contacts({}, {}, 100.2);
  EXPECT_THROW(measured.observe_contacts({}, {}, 100.2), std::invalid_argument);
  EXPECT_EQ(measured.sample_count(), 1U);
}
TEST(RecoveryMeasurements, MissingOrPreOpenObservationsCannotAdmitRelease)
{
  RecoveryMeasurements measured;
  const auto data = evidence();
  EXPECT_THROW(measured.admission(data.open_result, data.hand_feedback, 100., 100.34), std::invalid_argument);
  for (int index = 0; index < 10; ++index) {measured.observe_pose(pose(), 99. + index * .03);}
  measured.observe_contacts({}, {}, 100.33);
  EXPECT_THROW(measured.admission(data.open_result, data.hand_feedback, 100., 100.34), std::invalid_argument);
}
