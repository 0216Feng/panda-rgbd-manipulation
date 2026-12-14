#include <gtest/gtest.h>
#include "panda_manipulation_cpp/mtc_execution_contract.hpp"
#include "panda_manipulation_cpp/bounded_hand_effort.hpp"
#include "panda_manipulation_cpp/bounded_hand_effort_observation.hpp"

#include <limits>

using namespace panda_manipulation_cpp;

namespace
{
BoundedHandEffortReceipt hand_receipt(int64_t sim_ns, int64_t steady_ns, double target = .024)
{
  BoundedHandEffortReceipt r;
  r.state.header.stamp.sec = sim_ns / 1000000000;
  r.state.header.stamp.nanosec = sim_ns % 1000000000;
  r.state.joint_names = {"panda_finger_joint1", "panda_finger_joint2"};
  r.state.reference.positions = {target, target};
  r.state.feedback.positions = {target + .001, target + .0015};
  r.state.reference.velocities = {0., 0.};
  r.state.feedback.velocities = {.0001, -.0002};
  r.state.error.positions = {-.001, -.0015};
  r.state.error.velocities = {-.0001, .0002};
  const double ff=target == .024 ? -3. : 0.;
  r.state.output.effort = {1200. * -.001 + 4. * -.0001 + ff, 1200. * -.0015 + 4. * .0002 + ff};
  r.observed_ros_ns = sim_ns + 2000000;
  r.received_steady_ns = steady_ns;
  r.observed_steady_ns = steady_ns + 1000000;
  return r;
}
}  // namespace

TEST(MtcExecution, EffortReadbackReconstructsCommandWithoutClaimingContactForce)
{
  const auto original=hand_receipt(2000000000,4000000000);
  const auto observed=observe_bounded_hand_effort(original);
  EXPECT_EQ(observed.stamp_ns,2000000000);
  EXPECT_DOUBLE_EQ(observed.bounded_pid_n[0],-1.2004);
  EXPECT_NEAR(observed.reconstructed_feedforward_n[0],-3.,1e-12);
  EXPECT_NEAR(observed.reconstructed_feedforward_n[1],-3.,1e-12);
  for (int fault=0; fault<8; ++fault) {
    auto bad=original;
    switch (fault) {
      case 0: bad.state.joint_names[0]="wrong";break;
      case 1: bad.observed_ros_ns=1999999999;break;
      case 2: bad.received_steady_ns=3000000000;break;
      case 3: bad.state.error.positions[0]=.01;break;
      case 4: bad.state.output.effort[0]=-20.01;break;
      case 5: bad.state.reference.effort={-3.,-3.};break;
      case 6: bad.state.feedback.velocities[1]=std::numeric_limits<double>::quiet_NaN();break;
      case 7: bad.observed_ros_ns=2500000001;break;
    }
    EXPECT_THROW(observe_bounded_hand_effort(bad),std::runtime_error) << fault;
  }
}

TEST(MtcExecution, EffortTimingRejectionPreservesOriginalClocksAndRejectsTheSameBoundaries)
{
  const auto original=hand_receipt(2000000000LL,4000000000LL);
  auto edge=original;
  edge.observed_ros_ns=2500000000LL;
  edge.observed_steady_ns=4500000000LL;
  EXPECT_NO_THROW(observe_bounded_hand_effort(edge));
  const std::array<const char *,6> causes={"invalid_header_stamp","future_ros_stamp","stale_ros_stamp",
    "invalid_steady_receipt","future_steady_receipt","stale_steady_receipt"};
  for (std::size_t index=0;index<causes.size();++index) {
    SCOPED_TRACE(causes[index]);
    auto bad=original;
    switch (index) {
      case 0: bad.state.header.stamp.nanosec=1000000000U;break;
      case 1: bad.observed_ros_ns=1999000000LL;break;
      case 2: bad.observed_ros_ns=2500000001LL;break;
      case 3: bad.received_steady_ns=-1;break;
      case 4: bad.observed_steady_ns=3999999999LL;break;
      case 5: bad.observed_steady_ns=4500000001LL;break;
    }
    try {
      observe_bounded_hand_effort(bad);
      ADD_FAILURE() << "invalid sample unexpectedly accepted";
    } catch (const BoundedHandEffortTimingRejection & failure) {
      EXPECT_STREQ(failure.what(),"invalid, stale or future hand effort receipt");
      EXPECT_STREQ(failure.cause,causes[index]);
      EXPECT_EQ(failure.header_sec,bad.state.header.stamp.sec);
      EXPECT_EQ(failure.header_nanosec,bad.state.header.stamp.nanosec);
      EXPECT_EQ(failure.observed_ros_ns,bad.observed_ros_ns);
      EXPECT_EQ(failure.received_steady_ns,bad.received_steady_ns);
      EXPECT_EQ(failure.observed_steady_ns,bad.observed_steady_ns);
    }
  }
}

TEST(MtcExecution, EffortReadbackRequiresContiguousPostTerminalHoldAndZeroAfterRelease)
{
  std::vector<BoundedHandEffortReceipt> close,release;
  for (int i=0;i<11;++i) {
    close.push_back(hand_receipt(2000000000LL+i*100000000LL,4000000000LL+i*100000000LL));
    release.push_back(hand_receipt(2000000000LL+i*100000000LL,4000000000LL+i*100000000LL,.035));
  }
  EXPECT_NO_THROW(verify_bounded_hand_effort_hold(close,.024,-3.,2000000000,4000000000));
  EXPECT_NO_THROW(verify_bounded_hand_effort_hold(release,.035,0.,2000000000,4000000000));
  EXPECT_THROW(verify_bounded_hand_effort_hold(close,.035,0.,2000000000,4000000000),std::runtime_error);
  EXPECT_THROW(verify_bounded_hand_effort_hold(close,.024,-3.,2000000000,4000000001),std::runtime_error);
  auto gap=close;
  gap.erase(gap.begin()+5);
  EXPECT_THROW(verify_bounded_hand_effort_hold(gap,.024,-3.,2000000000,4000000000),std::runtime_error);
  auto duplicate=close;
  duplicate[5].state.header.stamp=duplicate[4].state.header.stamp;
  EXPECT_THROW(verify_bounded_hand_effort_hold(duplicate,.024,-3.,2000000000,4000000000),std::runtime_error);
  close.pop_back();
  EXPECT_THROW(verify_bounded_hand_effort_hold(close,.024,-3.,2000000000,4000000000),std::runtime_error);
}

TEST(MtcExecution, BoundedEffortPreservesTargetToleranceAndUsesExplicitReferenceAtZero)
{
  auto original = shared_hand_execution_goal({.035, .034}, .024);
  auto effort = bounded_hand_effort_goal({.035, .034}, .024, 0., {.035, .034});
  EXPECT_EQ(effort.trajectory.points.front().time_from_start.nanosec, 0U);
  EXPECT_EQ(effort.trajectory.points.back().time_from_start.nanosec, 0U);
  EXPECT_EQ(effort.trajectory.points.front().effort, (std::vector<double>{0., 0.}));
  EXPECT_EQ(effort.trajectory.points.back().effort, (std::vector<double>{-3., -3.}));
  for (auto & point : effort.trajectory.points) {point.effort.clear();}
  effort.trajectory.points.front().time_from_start.nanosec = 100000000U;
  effort.trajectory.points.back().time_from_start.nanosec = 100000000U;
  EXPECT_EQ(effort, original);
  EXPECT_TRUE(shared_hand_execution_goal({.035, .034}, .024).trajectory.points.back().effort.empty());
}

TEST(MtcExecution, BoundedEffortReleaseRampsExistingFeedforwardToZero)
{
  const auto release = bounded_hand_effort_goal({.025, .025}, .035, -3., {.024, .024});
  EXPECT_EQ(release.trajectory.points.front().positions, (std::vector<double>{.024, .024}));
  EXPECT_EQ(release.trajectory.points.front().effort, (std::vector<double>{-3., -3.}));
  EXPECT_EQ(release.trajectory.points.back().effort, (std::vector<double>{0., 0.}));
  EXPECT_EQ(bounded_hand_effort_goal({.035, .035}, .035, 0., {.035, .035}).trajectory.points.front().effort,
    (std::vector<double>{0., 0.}));
}

TEST(MtcExecution, BoundedEffortRejectsUnknownPreviousCommandsAndInvalidPositionGoals)
{
  for (const auto value : {3., -2., -3.0001, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(bounded_hand_effort_goal({.035, .035}, .024, value, {.035, .035}), std::runtime_error);
  }
  EXPECT_THROW(bounded_hand_effort_goal({.035}, .024, 0., {.035, .035}), std::runtime_error);
  EXPECT_THROW(bounded_hand_effort_goal({.035, .035}, .022, 0., {.035, .035}), std::runtime_error);
  EXPECT_THROW(bounded_hand_effort_goal({.035, .035}, .024, 0., {.024, .024}), std::runtime_error);
  EXPECT_THROW(bounded_hand_effort_goal({.035, .035}, .024, 0., {}), std::runtime_error);
}

TEST(MtcExecution, QuinticReleaseAddsOnlyZeroEndpointDerivatives)
{
  const auto linear=bounded_hand_effort_goal({.025,.025},.035,-3.,{.024,.024});
  auto curved=bounded_hand_effort_goal({.025,.025},.035,-3.,{.024,.024},true);
  for (auto & point:curved.trajectory.points) {
    EXPECT_EQ(point.velocities,(std::vector<double>{0.,0.}));
    EXPECT_EQ(point.accelerations,(std::vector<double>{0.,0.}));
    point.velocities.clear();
    point.accelerations.clear();
  }
  EXPECT_EQ(curved,linear);
  EXPECT_THROW(bounded_hand_effort_goal({.035,.035},.035,0.,{.035,.035},true),std::runtime_error);
  EXPECT_THROW(bounded_hand_effort_goal({.035,.035},.024,-3.,{.035,.035},true),std::runtime_error);
}

TEST(MtcExecution, BoundedEffortReservesPidHeadroomInsteadOfExceedingOriginalLimit)
{
  for (const double pid : {-17., 0., 17.}) {
    for (const double effort : {-3., -1.5, 0.}) {EXPECT_TRUE(bounded_hand_effort_output(pid, effort));}
  }
  EXPECT_FALSE(bounded_hand_effort_output(-20., -3.));
  EXPECT_FALSE(bounded_hand_effort_output(17.0001, 0.));
  EXPECT_FALSE(bounded_hand_effort_output(0., 1.));
  EXPECT_FALSE(bounded_hand_effort_output(0., std::numeric_limits<double>::quiet_NaN()));
}

TEST(MtcExecution, EffortReferenceEnvelopeIncludesPreviouslyAppliedReference)
{
  const std::vector<double> measured{0.,-.785,0.,-2.356,0.,1.571,.785,.025,.026};
  auto reference = measured; reference[7] = reference[8] = .024;
  const auto samples = bounded_hand_reference_samples(measured, {.024,.024}, .035);
  EXPECT_EQ(samples.front(), measured);
  EXPECT_NE(std::find(samples.begin(), samples.end(), reference), samples.end());
  EXPECT_DOUBLE_EQ(samples.back()[7], .035); EXPECT_DOUBLE_EQ(samples.back()[8], .035);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    for (std::size_t joint = 0; joint < 7; ++joint) {EXPECT_DOUBLE_EQ(samples[i][joint], measured[joint]);}
    EXPECT_LE(std::abs(samples[i][7]-samples[i-1][7]), .001+1e-12);
    EXPECT_LE(std::abs(samples[i][8]-samples[i-1][8]), .001+1e-12);
  }
}

TEST(MtcExecution, EffortReferenceEnvelopeRejectsUnsafeOrIncompleteInputs)
{
  const std::vector<double> measured{0.,-.785,0.,-2.356,0.,1.571,.785,.025,.025};
  EXPECT_THROW(bounded_hand_reference_samples(std::vector<double>(8,0.), {.024,.024}, .035), std::runtime_error);
  EXPECT_THROW(bounded_hand_reference_samples(measured, {.035,.035}, .035), std::runtime_error);
  EXPECT_THROW(bounded_hand_reference_samples(measured, {.024}, .035), std::runtime_error);
  EXPECT_THROW(bounded_hand_reference_samples(measured, {.024,.024}, .030), std::runtime_error);
}

TEST(MtcExecution, SharedHandGoalsAreExplicitAndSymmetric)
{
  EXPECT_NO_THROW(validate_shared_hand_goals({0.035, 0.024, 0.035}));
}

TEST(MtcExecution, SharedExecutionUsesMeasuredTwoFingerStartAndExplicitTolerances)
{
  const auto goal = shared_hand_execution_goal({0.035, 0.034}, 0.024);
  ASSERT_EQ(goal.trajectory.points.size(), 2U);
  EXPECT_EQ(goal.trajectory.points[0].positions, (std::vector<double>{0.035, 0.034}));
  EXPECT_EQ(goal.trajectory.points[1].positions, (std::vector<double>{0.024, 0.024}));
  EXPECT_EQ(goal.trajectory.points[0].time_from_start.nanosec, 100000000U);
  EXPECT_EQ(goal.trajectory.points[1].time_from_start.sec, 2);
  EXPECT_EQ(goal.trajectory.points[1].time_from_start.nanosec, 100000000U);
  EXPECT_EQ(goal.goal_time_tolerance.sec, 4);
  for (const auto & point : goal.trajectory.points) {
    EXPECT_TRUE(point.velocities.empty());
    EXPECT_TRUE(point.accelerations.empty());
    EXPECT_TRUE(point.effort.empty());
  }
  ASSERT_EQ(goal.path_tolerance.size(), 2U);
  ASSERT_EQ(goal.goal_tolerance.size(), 2U);
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(goal.path_tolerance[i].name, goal.trajectory.joint_names[i]);
    EXPECT_DOUBLE_EQ(goal.path_tolerance[i].position, 0.04);
    EXPECT_DOUBLE_EQ(goal.goal_tolerance[i].position, 0.004);
    EXPECT_DOUBLE_EQ(goal.goal_tolerance[i].velocity, 0.02);
  }
}

TEST(MtcExecution, SharedExecutionRejectsMalformedStartAndUndeclaredTargets)
{
  for (const auto & start : std::vector<std::vector<double>>{
      {}, {0.035}, {0.041, 0.035}, {-0.001, 0.035},
      {std::numeric_limits<double>::quiet_NaN(), 0.035}})
  {
    EXPECT_THROW(shared_hand_execution_goal(start, 0.024), std::runtime_error);
  }
  EXPECT_THROW(shared_hand_execution_goal({0.035, 0.035}, 0.022), std::runtime_error);
  EXPECT_THROW(shared_hand_execution_goal({0.035, 0.035}, std::numeric_limits<double>::infinity()), std::runtime_error);
}

TEST(MtcExecution, SharedExecutionAuditsMeasuredArmAndIndividualFingerInterpolation)
{
  const std::vector<double> measured{0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.035, 0.034};
  const auto samples = shared_hand_audit_samples(measured, 0.024);
  EXPECT_EQ(samples.front(), measured);
  EXPECT_DOUBLE_EQ(samples.back()[7], 0.024);
  EXPECT_DOUBLE_EQ(samples.back()[8], 0.024);
  for (std::size_t i = 1; i < samples.size(); ++i) {
    for (std::size_t joint = 0; joint < 7; ++joint) {EXPECT_DOUBLE_EQ(samples[i][joint], measured[joint]);}
    EXPECT_LE(std::abs(samples[i][7] - samples[i - 1][7]), 0.001 + 1e-12);
    EXPECT_LE(std::abs(samples[i][8] - samples[i - 1][8]), 0.001 + 1e-12);
  }
  EXPECT_THROW(shared_hand_audit_samples(std::vector<double>(8, 0.035), 0.024), std::runtime_error);
}

TEST(MtcExecution, SharedHandGoalsRejectMissingNonfiniteAndDifferentTargets)
{
  for (const auto & values : std::vector<std::vector<double>>{
      {}, {0.035, 0.024}, {0.04, 0.024, 0.04}, {0.035, 0.022, 0.035},
      {0.035, 0.024, 0.028}, {std::numeric_limits<double>::quiet_NaN(), 0.024, 0.035},
      {0.035, std::numeric_limits<double>::infinity(), 0.035}})
  {
    EXPECT_THROW(validate_shared_hand_goals(values), std::runtime_error);
  }
}

namespace
{
geometry_msgs::msg::PoseStamped center()
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "panda_link0";
  pose.header.stamp.sec = 10;
  pose.pose.position.x = 0.52;
  pose.pose.position.z = 0.04;
  // The existing detector sends a gripper convention, not measured object attitude.
  pose.pose.orientation.x = 1.0;
  pose.pose.orientation.w = 0.0;
  return pose;
}
trajectory_msgs::msg::JointTrajectory hand()
{
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"panda_finger_joint1"};
  trajectory_msgs::msg::JointTrajectoryPoint first;
  first.positions = {0.035};
  first.velocities = {-0.011};
  first.accelerations = {0.0};
  auto last = first;
  last.positions = {0.024};
  last.time_from_start.sec = 1;
  trajectory.points = {first, last};
  return trajectory;
}
}

TEST(MtcExecution, AcceptsCenterButDoesNotInferObjectAttitude)
{
  EXPECT_NO_THROW(validate_detected_center(center(), 10.1));
}
TEST(MtcExecution, OnlyCorrectsMicroscopicRestVelocityAndRejectsUnsafeOrMissingValues)
{
  EXPECT_EQ(bounded_rest_velocity(std::vector<double>(7, 1e-10)), std::vector<double>(7, 0.0));
  EXPECT_THROW(bounded_rest_velocity(std::vector<double>(7, 0.000375)), std::runtime_error);
  EXPECT_THROW(bounded_rest_velocity(std::vector<double>(6, 0.0)), std::runtime_error);
  EXPECT_THROW(bounded_rest_velocity(std::vector<double>(7, std::numeric_limits<double>::quiet_NaN())), std::runtime_error);
}
TEST(MtcExecution, RejectsStaleFutureAndWrongFrame)
{
  EXPECT_THROW(validate_detected_center(center(), 11.0), std::runtime_error);
  EXPECT_THROW(validate_detected_center(center(), 9.9), std::runtime_error);
  auto pose = center();
  pose.header.frame_id = "camera";
  EXPECT_THROW(validate_detected_center(pose, 10.1), std::runtime_error);
}
TEST(MtcExecution, RejectsBadWorkspaceAndNonfiniteValues)
{
  auto pose = center();
  pose.pose.position.x = 1.2;
  EXPECT_THROW(validate_detected_center(pose, 10.1), std::runtime_error);
  pose = center();
  pose.pose.position.z = 0.1;
  EXPECT_THROW(validate_detected_center(pose, 10.1), std::runtime_error);
  pose = center();
  pose.pose.orientation.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(validate_detected_center(pose, 10.1), std::runtime_error);
}
TEST(MtcExecution, ReportsInputRefusalWithoutChangingTheAcceptedBoundary)
{
  auto pose = center();
  EXPECT_EQ(detected_center_rejection(pose, 10.5), nullptr);
  EXPECT_STREQ(detected_center_rejection(pose, 10.500001), "header_stale");
  EXPECT_STREQ(detected_center_rejection(pose, 9.999999), "header_future");
  EXPECT_STREQ(detected_center_rejection(pose, 0.0), "receiver_clock");
  pose.header.frame_id = "camera";
  EXPECT_STREQ(detected_center_rejection(pose, 10.1), "frame");
  pose = center();
  pose.header.stamp.nanosec = 1000000000U;
  EXPECT_STREQ(detected_center_rejection(pose, 10.1), "header_stamp");
  pose = center();
  pose.pose.position.x = 0.35;
  pose.pose.position.y = -0.30;
  pose.pose.position.z = 0.03;
  EXPECT_EQ(detected_center_rejection(pose, 10.1), nullptr);
  pose.pose.position.z = 0.050001;
  EXPECT_STREQ(detected_center_rejection(pose, 10.1), "workspace");
  pose.pose.position.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_STREQ(detected_center_rejection(pose, 10.1), "workspace");
  pose = center();
  pose.pose.orientation.w = 2.0;
  EXPECT_STREQ(detected_center_rejection(pose, 10.1), "orientation");
}
TEST(MtcExecution, ExpandsMimicAndRetimesBothFingerDerivatives)
{
  const auto output = physical_finger_trajectory(hand());
  EXPECT_EQ(output.joint_names, (std::vector<std::string>{"panda_finger_joint1", "panda_finger_joint2"}));
  EXPECT_EQ(output.points.back().positions, (std::vector<double>{0.024, 0.024}));
  EXPECT_EQ(output.points.back().time_from_start.sec, 2);
  EXPECT_EQ(output.points.back().time_from_start.nanosec, 100000000U);
  EXPECT_EQ(output.points.front().time_from_start.nanosec, 100000000U);
  EXPECT_DOUBLE_EQ(output.points.front().velocities[0], -0.0055);
  EXPECT_DOUBLE_EQ(output.points.front().velocities[1], -0.0055);
}
TEST(MtcExecution, RejectsUnsafeFingerInputs)
{
  auto input = hand();
  input.joint_names = {"panda_joint1"};
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = hand();
  input.points[1].positions[0] = 0.05;
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = hand();
  input.points[1].time_from_start.sec = 0;
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = hand();
  input.points[0].velocities[0] = 1.0;
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = hand();
  input.points[0].effort = {20.0};
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
}
TEST(MtcExecution, RejectsMalformedDerivativeArraysAndAsymmetricFingers)
{
  auto input = hand();
  input.points[0].velocities = {0.0, 0.0};
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = hand();
  input.points[0].accelerations = {std::numeric_limits<double>::quiet_NaN()};
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
  input = physical_finger_trajectory(hand());
  input.points[1].positions[1] = 0.03;
  EXPECT_THROW(physical_finger_trajectory(input), std::runtime_error);
}
TEST(MtcExecution, SceneDiffNeverOverridesMeasuredJointsAndDetachesExplicitly)
{
  moveit_msgs::msg::PlanningScene scene;
  scene.robot_state.joint_state.name = {"panda_joint1"};
  scene.robot_state.joint_state.position = {2.0};
  const auto output = controller_scene_diff(scene, true);
  EXPECT_TRUE(output.is_diff);
  EXPECT_TRUE(output.robot_state.is_diff);
  EXPECT_TRUE(output.robot_state.joint_state.name.empty());
  ASSERT_EQ(output.robot_state.attached_collision_objects.size(), 1U);
  EXPECT_EQ(output.robot_state.attached_collision_objects[0].object.id, "target_cube");
  EXPECT_EQ(output.robot_state.attached_collision_objects[0].object.operation,
    moveit_msgs::msg::CollisionObject::REMOVE);
}
TEST(MtcExecution, SceneDiffRetainsPayloadAndCollisionPermissions)
{
  moveit_msgs::msg::PlanningScene scene;
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.object.id = "target_cube";
  attached.object.operation = moveit_msgs::msg::CollisionObject::ADD;
  scene.robot_state.attached_collision_objects.push_back(attached);
  scene.allowed_collision_matrix.entry_names = {"target_cube", "panda_leftfinger"};
  const auto output = controller_scene_diff(scene, true);
  EXPECT_EQ(output.robot_state.attached_collision_objects.size(), 1U);
  EXPECT_EQ(output.allowed_collision_matrix.entry_names, scene.allowed_collision_matrix.entry_names);
}
