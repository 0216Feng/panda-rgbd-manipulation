#include "panda_manipulation_cpp/planned_open_approach.hpp"
#include "panda_manipulation_cpp/recovery_open_hold.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <limits>

using namespace panda_manipulation_cpp;

namespace
{
class PlannedOpen : public testing::Test
{
protected:
  void SetUp() override
  {
    std::string xml = "<robot name='fixture'><link name='world'/><link name='panda_link0'/>"
      "<joint name='mount' type='fixed'><parent link='world'/><child link='panda_link0'/></joint>";
    for (int index = 1; index <= 7; ++index) {
      const auto suffix = std::to_string(index);
      xml += "<link name='panda_link" + suffix + "'/><joint name='panda_joint" + suffix +
        "' type='" + (index == 1 ? "prismatic" : "revolute") + "'><parent link='panda_link" +
        std::to_string(index - 1) + "'/><child link='panda_link" + suffix + "'/><axis xyz='" +
        (index == 1 ? "1 0 0" : "0 0 1") + "'/><limit lower='-3' upper='3' effort='10' velocity='1'/></joint>";
    }
    xml += "<link name='panda_hand'/><joint name='hand_mount' type='fixed'>"
      "<parent link='panda_link7'/><child link='panda_hand'/></joint>"
      "<link name='panda_leftfinger'><collision><geometry><sphere radius='0.012'/></geometry></collision></link>"
      "<joint name='panda_finger_joint1' type='prismatic'><parent link='panda_hand'/><child link='panda_leftfinger'/>"
      "<axis xyz='0 1 0'/><limit lower='0' upper='0.04' effort='10' velocity='1'/></joint>"
      "<link name='panda_rightfinger'/><joint name='panda_finger_joint2' type='prismatic'>"
      "<parent link='panda_hand'/><child link='panda_rightfinger'/><axis xyz='0 -1 0'/>"
      "<limit lower='0' upper='0.04' effort='10' velocity='1'/></joint></robot>";
    auto urdf = urdf::parseURDF(xml);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(urdf);
    ASSERT_TRUE(srdf->initString(*urdf, "<robot name='fixture'><group name='panda_arm'>"
      "<chain base_link='panda_link0' tip_link='panda_link7'/></group><group name='hand'>"
      "<joint name='panda_finger_joint1'/><joint name='panda_finger_joint2'/></group></robot>"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    scene = std::make_shared<planning_scene::PlanningScene>(model);
    scene->getCurrentStateNonConst().setToDefaultValues();
    for (const auto & name : {"panda_finger_joint1", "panda_finger_joint2"}) {
      scene->getCurrentStateNonConst().setVariablePosition(name, 0.04);
    }
    scene->getCurrentStateNonConst().update();
    auto object = box("target_cube", 0.0, 0.0);
    ASSERT_TRUE(scene->processCollisionObjectMsg(object));
    ASSERT_TRUE(scene->processCollisionObjectMsg(box("table", 10., 0.)));
    ASSERT_TRUE(scene->processCollisionObjectMsg(box("obstacle_block", 20., 0.)));
    auto & acm = scene->getAllowedCollisionMatrixNonConst();
    acm.setEntry("target_cube", "panda_leftfinger", true);
    acm.setEntry("target_cube", "panda_rightfinger", true);
    acm.setEntry("target_cube", "table", false);
    acm.setEntry("panda_link1", "panda_link2", true);
  }

  moveit_msgs::msg::CollisionObject box(const std::string & id, double x, double y)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.header.frame_id = "world";
    object.pose.orientation.w = 1.;
    object.pose.position.x = x;
    object.pose.position.y = y;
    geometry_msgs::msg::Pose local;
    local.orientation.w = 1.;
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape.BOX;
    shape.dimensions = {0.05, 0.05, 0.08};
    object.primitives = {shape};
    object.primitive_poses = {local};
    return object;
  }

  robot_trajectory::RobotTrajectory path(const std::vector<double> & x_values)
  {
    robot_trajectory::RobotTrajectory trajectory(model, "panda_arm");
    for (double x : x_values) {
      auto state = scene->getCurrentState();
      state.setVariablePosition("panda_joint1", x);
      state.update();
      trajectory.addSuffixWayPoint(state, 0.1);
    }
    return trajectory;
  }
  moveit::core::RobotModelPtr model;
  planning_scene::PlanningScenePtr scene;
};
}

TEST_F(PlannedOpen, CompletePathChecksPlannedFingersWithoutChangingSource)
{
  moveit_msgs::msg::PlanningScene before, after;
  scene->getPlanningSceneMsg(before);
  const auto trajectory = path({0.05, 0.06});
  const auto check = check_planned_open_approach(*scene, trajectory);
  ASSERT_TRUE(check.valid) << check.reason;
  EXPECT_TRUE(check.source_unchanged);
  ASSERT_EQ(check.samples.size(), check.expected_samples);
  for (const auto & row : check.samples) {EXPECT_EQ(row[7], 0.035); EXPECT_EQ(row[8], 0.035);}
  EXPECT_EQ(trajectory.getFirstWayPoint().getVariablePosition("panda_finger_joint1"), 0.04);
  scene->getPlanningSceneMsg(after);
  EXPECT_EQ(before, after);
  EXPECT_TRUE(payload_phase_errors(check.source_scope, "APPROACH_WORLD").empty());
  EXPECT_TRUE(payload_phase_errors(check.predicted_scope, "READY_WORLD").empty());
}

TEST_F(PlannedOpen, CommandedOpeningRejectsCollisionMaskedByContactPhase)
{
  auto trajectory = path({0.05, 0.});
  EXPECT_FALSE(scene->isStateColliding(trajectory.getLastWayPoint()));
  const auto check = check_planned_open_approach(*scene, trajectory);
  EXPECT_FALSE(check.valid);
  EXPECT_TRUE(check.source_unchanged);
  EXPECT_EQ(check.reason, "unmasked planned-open approach collision");
  EXPECT_FALSE(check.collision_pairs.empty());
}

TEST_F(PlannedOpen, ClearEndpointsDoNotAdmitInteriorInterference)
{
  const auto check = check_planned_open_approach(*scene, path({-0.05, 0.05}));
  EXPECT_FALSE(check.valid);
  EXPECT_GT(check.samples.size(), 1U);
  EXPECT_LT(check.samples.size(), check.expected_samples);
  EXPECT_EQ(check.reason, "unmasked planned-open approach collision");
}

TEST_F(PlannedOpen, UnrelatedWorldObstacleIsStillChecked)
{
  ASSERT_TRUE(scene->processCollisionObjectMsg(box("obstacle_block", 0.055, 0.035)));
  const auto check = check_planned_open_approach(*scene, path({0.05, 0.06}));
  EXPECT_FALSE(check.valid);
  EXPECT_TRUE(check.source_unchanged);
  ASSERT_FALSE(check.collision_pairs.empty());
  EXPECT_NE(check.collision_pairs.front().find("obstacle_block"), std::string::npos);
}

TEST_F(PlannedOpen, EmptyOrSingleStatePathIsNotComplete)
{
  EXPECT_FALSE(check_planned_open_approach(*scene, path({})).valid);
  EXPECT_FALSE(check_planned_open_approach(*scene, path({0.05})).valid);
}

TEST_F(PlannedOpen, ForeignModelOrMissingArmGroupIsRejected)
{
  auto other = std::make_shared<moveit::core::RobotModel>(model->getURDF(), model->getSRDF());
  robot_trajectory::RobotTrajectory foreign(other, "panda_arm");
  EXPECT_FALSE(check_planned_open_approach(*scene, foreign).valid);
  robot_trajectory::RobotTrajectory no_group(model, "");
  EXPECT_FALSE(check_planned_open_approach(*scene, no_group).valid);
}

TEST_F(PlannedOpen, NonfiniteJointCannotEnterSampleGrid)
{
  EXPECT_FALSE(check_planned_open_approach(*scene, path({0.05, std::numeric_limits<double>::quiet_NaN()})).valid);
}

TEST_F(PlannedOpen, OutOfBoundsPathIsRejected)
{
  EXPECT_FALSE(check_planned_open_approach(*scene, path({0.05, 3.1})).valid);
}

TEST_F(PlannedOpen, InterpolationBudgetIsBoundedBeforeCollisionSampling)
{
  const auto check = check_planned_open_approach(*scene, path({-2.99, 2.99, -2.99, 2.99, -2.99, 2.99, -2.99, 2.99}));
  EXPECT_FALSE(check.valid);
  EXPECT_EQ(check.reason, "preclose path exceeds sample bound");
  EXPECT_TRUE(check.samples.empty());
}

TEST_F(PlannedOpen, MissingWorldOwnerCannotBeSynthesized)
{
  scene->getWorldNonConst()->removeObject("target_cube");
  const auto check = check_planned_open_approach(*scene, path({0.05, 0.06}));
  EXPECT_FALSE(check.valid);
  EXPECT_TRUE(check.source_unchanged);
}

TEST_F(PlannedOpen, WrongSourcePhaseCannotReuseItsMask)
{
  scene->getAllowedCollisionMatrixNonConst().setEntry("target_cube", "panda_leftfinger", false);
  const auto check = check_planned_open_approach(*scene, path({0.05, 0.06}));
  EXPECT_FALSE(check.valid);
  EXPECT_TRUE(check.source_unchanged);
}

TEST_F(PlannedOpen, WholePathSamplingPreservesAdditionalWaypoints)
{
  const auto check = check_planned_open_approach(*scene, path({0.05, 0.06, 0.08}));
  ASSERT_TRUE(check.valid) << check.reason;
  ASSERT_EQ(check.path.size(), 3U);
  EXPECT_EQ(check.samples.back(), check.path.back());
  EXPECT_EQ(check.samples.size(), check.expected_samples);
}

TEST_F(PlannedOpen, RecoveryAlreadyOpenHandRetainsTimedTwoPointStage)
{
  auto state = scene->getCurrentState();
  state.setVariablePosition("panda_finger_joint1", .035);
  state.setVariablePosition("panda_finger_joint2", .035);
  state.update();
  robot_trajectory::RobotTrajectory trajectory(model, "hand");
  trajectory.addSuffixWayPoint(state, 0.);
  ASSERT_TRUE(expand_recovery_open_hold(trajectory, state, state));
  ASSERT_EQ(trajectory.getWayPointCount(), 2U);
  EXPECT_DOUBLE_EQ(trajectory.getDuration(), 3.);
  for (std::size_t index = 0; index < 2; ++index) {
    for (const auto & name : model->getVariableNames()) {
      EXPECT_DOUBLE_EQ(trajectory.getWayPoint(index).getVariablePosition(name), state.getVariablePosition(name));
      EXPECT_DOUBLE_EQ(trajectory.getWayPoint(index).getVariableVelocity(name), 0.);
      EXPECT_DOUBLE_EQ(trajectory.getWayPoint(index).getVariableAcceleration(name), 0.);
    }
  }
  EXPECT_DOUBLE_EQ(scene->getCurrentState().getVariablePosition("panda_finger_joint1"), .04);
}

TEST_F(PlannedOpen, RecoveryHoldDoesNotReplaceExistingTrajectory)
{
  auto trajectory = path({.05, .06});
  EXPECT_FALSE(expand_recovery_open_hold(trajectory, scene->getCurrentState(), scene->getCurrentState()));
  EXPECT_EQ(trajectory.getWayPointCount(), 2U);
  EXPECT_DOUBLE_EQ(trajectory.getLastWayPoint().getVariablePosition("panda_joint1"), .06);
}

TEST_F(PlannedOpen, RecoveryHoldRejectsClosedHand)
{
  auto state = scene->getCurrentState();
  state.setVariablePosition("panda_finger_joint1", .024);
  state.setVariablePosition("panda_finger_joint2", .024);
  robot_trajectory::RobotTrajectory trajectory(model, "hand");
  trajectory.addSuffixWayPoint(state, 0.);
  EXPECT_THROW(expand_recovery_open_hold(trajectory, state, state), std::runtime_error);
  EXPECT_EQ(trajectory.getWayPointCount(), 1U);
}

TEST_F(PlannedOpen, RecoveryHoldRejectsArmMotionAndNonfiniteState)
{
  auto state = scene->getCurrentState();
  state.setVariablePosition("panda_finger_joint1", .035);
  state.setVariablePosition("panda_finger_joint2", .035);
  for (const double value : {1e-6, std::numeric_limits<double>::quiet_NaN()}) {
    auto changed = state;
    changed.setVariablePosition("panda_joint1", value);
    robot_trajectory::RobotTrajectory trajectory(model, "hand");
    trajectory.addSuffixWayPoint(state, 0.);
    EXPECT_THROW(expand_recovery_open_hold(trajectory, state, changed), std::runtime_error);
    EXPECT_EQ(trajectory.getWayPointCount(), 1U);
  }
}

TEST_F(PlannedOpen, RecoveryHoldRejectsWrongGroup)
{
  auto state = scene->getCurrentState();
  robot_trajectory::RobotTrajectory trajectory(model, "panda_arm");
  trajectory.addSuffixWayPoint(state, 0.);
  EXPECT_THROW(expand_recovery_open_hold(trajectory, state, state), std::runtime_error);
}

TEST_F(PlannedOpen, RecoveryHoldPreservesExistingFingerContinuityLimit)
{
  auto state = scene->getCurrentState();
  state.setVariablePosition("panda_finger_joint1", .035);
  state.setVariablePosition("panda_finger_joint2", .035);
  auto end = state;
  end.setVariablePosition("panda_finger_joint1", .03505);
  robot_trajectory::RobotTrajectory trajectory(model, "hand");
  trajectory.addSuffixWayPoint(state, 0.);
  ASSERT_TRUE(expand_recovery_open_hold(trajectory, state, end));
  EXPECT_DOUBLE_EQ(trajectory.getLastWayPoint().getVariablePosition("panda_finger_joint1"), .03505);
  end.setVariablePosition("panda_finger_joint1", .03511);
  robot_trajectory::RobotTrajectory invalid(model, "hand");
  invalid.addSuffixWayPoint(state, 0.);
  EXPECT_THROW(expand_recovery_open_hold(invalid, state, end), std::runtime_error);
}
