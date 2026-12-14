#include "panda_manipulation_cpp/velocity_limited_descent.hpp"
#include "panda_manipulation_cpp/calibrated_suffix_scope.hpp"

#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

using namespace panda_manipulation_cpp;

namespace
{
class NullspaceDescent : public testing::Test
{
protected:
  void SetUp() override
  {
    const std::array<std::string, 7> axes{"1 0 0", "0 1 0", "0 0 1", "1 0 0", "0 1 0", "0 0 1", "0 0 1"};
    std::string xml = "<robot name='redundant_fixture'><link name='panda_link0'/>";
    for (size_t i = 0; i < axes.size(); ++i) {
      const std::string parent = "panda_link" + std::to_string(i);
      const std::string child = "panda_link" + std::to_string(i + 1);
      xml += "<link name='" + child + "'/><joint name='panda_joint" + std::to_string(i + 1) +
        "' type='" + (i < 3 || i == 6 ? "prismatic" : "revolute") + "'><parent link='" + parent +
        "'/><child link='" + child + "'/><axis xyz='" + axes[i] +
        "'/><limit lower='-1' upper='1' effort='10' velocity='1'/></joint>";
    }
    xml += "<link name='panda_hand'/><joint name='tool' type='fixed'><parent link='panda_link7'/>"
      "<child link='panda_hand'/></joint></robot>";
    const auto urdf = urdf::parseURDF(xml);
    ASSERT_TRUE(urdf);
    const auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf, "<robot name='redundant_fixture'><group name='panda_arm'>"
      "<chain base_link='panda_link0' tip_link='panda_hand'/></group></robot>"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    hand = model->getLinkModel("panda_hand");
    ASSERT_NE(hand, nullptr);
  }

  moveit::core::RobotModelPtr model;
  const moveit::core::LinkModel * hand{};
};
}

TEST_F(NullspaceDescent, FindsAlternateJointStateWithoutChangingHandGoal)
{
  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  start.update();
  auto target = start.getGlobalLinkTransform(hand);
  target.translation().z() -= .02;
  unsigned refusals = 0;
  auto check = [&](moveit::core::RobotState & state) {
    const auto a = state.getVariablePosition("panda_joint3");
    const auto b = state.getVariablePosition("panda_joint7");
    const bool clear = std::abs(a + b) < 1e-9 || std::abs(a - b) > .001;
    if (!clear) {++refusals;}
    return clear;
  };
  robot_trajectory::RobotTrajectory legacy(model, "panda_arm"), guarded(model, "panda_arm");
  EXPECT_THROW(append_velocity_limited_descent(legacy, start, hand, target, .005, check), std::runtime_error);
  ASSERT_NO_THROW(append_velocity_limited_descent(guarded, start, hand, target, .005, check, true));
  EXPECT_EQ(refusals, 2u);
  EXPECT_GT(guarded.getWayPointCount(), 1u);
  EXPECT_NEAR((guarded.getLastWayPoint().getGlobalLinkTransform(hand).matrix() - target.matrix()).norm(), 0., 2e-7);
  for (size_t i = 1; i < guarded.getWayPointCount(); ++i) {
    EXPECT_NEAR(guarded.getWayPoint(i).getGlobalLinkTransform(hand).translation().x(), target.translation().x(), 2e-7);
    EXPECT_LE(guarded.getWayPoint(i).distance(guarded.getWayPoint(i - 1), guarded.getGroup()), .035);
  }
}

TEST_F(NullspaceDescent, PreservesAttemptBoundAndPropagatesBudgetFailure)
{
  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  start.update();
  auto target = start.getGlobalLinkTransform(hand);
  target.translation().z() -= .02;
  unsigned checks = 0;
  robot_trajectory::RobotTrajectory denied(model, "panda_arm");
  EXPECT_THROW(append_velocity_limited_descent(denied, start, hand, target, .005,
    [&](auto &) {return ++checks == 1;}, true), std::runtime_error);
  EXPECT_EQ(checks, 6u);
  EXPECT_EQ(denied.getWayPointCount(), 1u);
  checks = 0;
  robot_trajectory::RobotTrajectory expired(model, "panda_arm");
  try {
    append_velocity_limited_descent(expired, start, hand, target, .005,
      [&](auto &) {
        if (++checks == 3) {throw std::runtime_error("fixture budget expired");}
        return checks == 1;
      }, true);
    FAIL() << "expected budget exception";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(error.what(), "fixture budget expired");
  }
  EXPECT_EQ(expired.getWayPointCount(), 1u);
}

TEST_F(NullspaceDescent, SteersBeforeCollisionAndDoesNotExploreInOpenSpace)
{
  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  start.update();
  auto target = start.getGlobalLinkTransform(hand);
  target.translation().z() -= .02;
  const auto imbalance = [](const moveit::core::RobotState & state) {
    return state.getVariablePosition("panda_joint3") - state.getVariablePosition("panda_joint7");
  };
  auto check = [&](moveit::core::RobotState & state) {return imbalance(state) >= -1e-10;};
  robot_trajectory::RobotTrajectory near(model, "panda_arm"), open(model, "panda_arm");
  ASSERT_NO_THROW(append_velocity_limited_descent(near, start, hand, target, .005, check, true,
    [&](const auto & state) {return .008 + .5 * imbalance(state);}));
  ASSERT_NO_THROW(append_velocity_limited_descent(open, start, hand, target, .005, check, true,
    [&](const auto & state) {return .02 + .5 * imbalance(state);}));
  EXPECT_GT(imbalance(near.getWayPoint(1)), .01);
  EXPECT_NEAR(imbalance(open.getLastWayPoint()), 0., 1e-10);
  for (const auto * path : {&near, &open}) {
    EXPECT_NEAR((path->getLastWayPoint().getGlobalLinkTransform(hand).matrix() - target.matrix()).norm(), 0., 2e-7);
  }
}

TEST_F(NullspaceDescent, InvalidClearanceCannotBeUsedForRanking)
{
  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  start.update();
  auto target = start.getGlobalLinkTransform(hand);
  target.translation().z() -= .02;
  robot_trajectory::RobotTrajectory path(model, "panda_arm");
  EXPECT_THROW(append_velocity_limited_descent(path, start, hand, target, .005,
    [](auto &) {return true;}, true,
    [](const auto &) {return std::numeric_limits<double>::infinity();}), std::runtime_error);
  EXPECT_EQ(path.getWayPointCount(), 1u);
}

TEST_F(NullspaceDescent, BoundedLookaheadBiasProducesDistinctEndpointsAtTheSameHandPose)
{
  moveit::core::RobotState start(model);
  start.setToDefaultValues();
  start.update();
  auto target = start.getGlobalLinkTransform(hand);
  target.translation().z() -= .02;
  const auto check = [](auto &) {return true;};
  robot_trajectory::RobotTrajectory positive(model, "panda_arm"), negative(model, "panda_arm");
  DescentJoints direction = DescentJoints::Zero();
  ASSERT_NO_THROW(append_velocity_limited_descent(positive, start, hand, target, .005, check, true, {}, .008,
    &direction));
  ASSERT_NO_THROW(append_velocity_limited_descent(negative, start, hand, target, .005, check, true, {}, -.008));
  EXPECT_GT(std::abs(positive.getLastWayPoint().getVariablePosition("panda_joint3") -
    negative.getLastWayPoint().getVariablePosition("panda_joint3")), .06);
  for (const auto * path : {&positive, &negative}) {
    EXPECT_NEAR((path->getLastWayPoint().getGlobalLinkTransform(hand).matrix() - target.matrix()).norm(), 0., 2e-7);
    for (size_t i = 1; i < path->getWayPointCount(); ++i) {
      EXPECT_LE(path->getWayPoint(i).distance(path->getWayPoint(i - 1), path->getGroup()), .035);
    }
  }
  EXPECT_THROW(append_velocity_limited_descent(positive, start, hand, target, .005, check, true, {}, .04),
    std::invalid_argument);
  const auto imbalance = [](const auto & state) {
    return state.getVariablePosition("panda_joint3") - state.getVariablePosition("panda_joint7");
  };
  robot_trajectory::RobotTrajectory following(model, "panda_arm");
  target.translation().z() -= .02;
  ASSERT_NO_THROW(append_velocity_limited_descent(following, positive.getLastWayPoint(), hand, target,
    .005, check, true, {}, .008, &direction));
  EXPECT_GT(imbalance(positive.getLastWayPoint()) *
    (imbalance(following.getLastWayPoint()) - imbalance(positive.getLastWayPoint())), 0.);
  robot_trajectory::RobotTrajectory wider(model, "panda_arm");
  target.translation().z() += .02;
  ASSERT_NO_THROW(append_velocity_limited_descent(wider, start, hand, target, .005, check, true, {}, .016));
  EXPECT_GT(std::abs(imbalance(wider.getLastWayPoint())), std::abs(imbalance(positive.getLastWayPoint())));
  EXPECT_NEAR((wider.getLastWayPoint().getGlobalLinkTransform(hand).matrix() - target.matrix()).norm(), 0., 2e-7);
}

TEST(VelocityLimitedDescent, SeparatesNominalSceneOwnershipByService)
{
  EXPECT_TRUE(descent_source_allowed("APPROACH_WORLD", true));
  EXPECT_FALSE(descent_source_allowed("APPROACH_WORLD", false));
  EXPECT_TRUE(descent_source_allowed("ATTACHED_TRANSFER", false));
  EXPECT_FALSE(descent_source_allowed("ATTACHED_TRANSFER", true));
  EXPECT_TRUE(descent_source_allowed("ATTACHED_DESCENT", true));
  EXPECT_TRUE(descent_source_allowed("ATTACHED_DESCENT", false));
  EXPECT_FALSE(descent_source_allowed("READY_WORLD", true));
  EXPECT_FALSE(descent_source_allowed("RELEASED_CLEARANCE", false));
}

TEST(VelocityLimitedDescent, AllocatesRedundantJointMotionByVelocityCaps)
{
  DescentJacobian jacobian = DescentJacobian::Zero();
  jacobian.leftCols<6>().setIdentity();
  jacobian(0, 6) = 1.;
  DescentJoints caps = DescentJoints::Ones();
  caps[6] = 3.;
  DescentTwist twist = DescentTwist::Zero();
  twist[0] = -4.;
  const auto result = velocity_minimax(jacobian, caps, twist);
  EXPECT_NEAR(result[0], -1., 1e-12);
  EXPECT_NEAR(result[6], -3., 1e-12);
  EXPECT_NEAR((jacobian * result - twist).norm(), 0., 1e-12);
  EXPECT_NEAR(result.cwiseQuotient(caps).cwiseAbs().maxCoeff(), 1., 1e-12);
}

TEST(VelocityLimitedDescent, PreservesOrthogonalComponentsAndHandlesFlatOptimum)
{
  DescentJacobian jacobian = DescentJacobian::Zero();
  jacobian.leftCols<6>().setIdentity();
  jacobian(0, 6) = 1.;
  DescentTwist twist = DescentTwist::Zero();
  twist[0] = 1.;
  twist[1] = -2.;
  const auto caps = DescentJoints::Ones();
  const auto result = velocity_minimax(jacobian, caps, twist);
  EXPECT_NEAR(result[0], .5, 1e-12);
  EXPECT_NEAR(result[6], .5, 1e-12);
  EXPECT_NEAR(result[1], -2., 1e-12);
  EXPECT_NEAR(velocity_minimax(jacobian, caps, DescentTwist::Zero()).norm(), 0., 1e-12);
}

TEST(VelocityLimitedDescent, RejectsInvalidVelocityBoundsAndSingularJacobian)
{
  DescentJacobian jacobian = DescentJacobian::Zero();
  jacobian.leftCols<6>().setIdentity();
  DescentJoints caps = DescentJoints::Ones();
  const auto twist = DescentTwist::Ones();
  caps[3] = 0.;
  EXPECT_THROW(velocity_minimax(jacobian, caps, twist), std::invalid_argument);
  caps[3] = std::numeric_limits<double>::infinity();
  EXPECT_THROW(velocity_minimax(jacobian, caps, twist), std::invalid_argument);
  caps[3] = 1.;
  jacobian(5, 5) = 1e-6;
  EXPECT_THROW(velocity_minimax(jacobian, caps, twist), std::runtime_error);
  jacobian(5, 5) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(velocity_minimax(jacobian, caps, twist), std::invalid_argument);
}

TEST(VelocityLimitedDescent, ChecksPositionAndAttitudeAfterRetiming)
{
  Eigen::Isometry3d start = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target = start;
  target.translation().z() = -.02;
  target.linear() = Eigen::AngleAxisd(.01, Eigen::Vector3d::UnitX()).toRotationMatrix();
  Eigen::Isometry3d mid = start;
  mid.translation().z() = -.01;
  mid.linear() = Eigen::AngleAxisd(.005, Eigen::Vector3d::UnitX()).toRotationMatrix();
  EXPECT_NEAR(velocity_limited_descent_progress(start, target, mid), .5, 1e-12);
  mid.translation().x() = .0002;
  EXPECT_THROW(velocity_limited_descent_progress(start, target, mid), std::runtime_error);
  mid.translation().x() = 0.;
  mid.linear() = Eigen::Matrix3d::Identity();
  EXPECT_THROW(velocity_limited_descent_progress(start, target, mid), std::runtime_error);
  EXPECT_THROW(velocity_limited_descent_progress(start, start, start), std::invalid_argument);
}
TEST(CalibratedSuffix, RequiresTheHeldSourceAndARequestLocalPhase)
{
  using panda_manipulation_cpp::calibrated_suffix_scope;
  EXPECT_TRUE(calibrated_suffix_scope(0, "ATTACHED_TRANSFER", "ATTACHED_DESCENT", true, false));
  EXPECT_TRUE(calibrated_suffix_scope(1, "ATTACHED_TRANSFER", "ATTACHED_DESCENT", true, false));
  EXPECT_TRUE(calibrated_suffix_scope(2, "ATTACHED_TRANSFER", "ATTACHED_TRANSFER", true, false));
  EXPECT_TRUE(calibrated_suffix_scope(2, "ATTACHED_TRANSFER", "RELEASED_CLEARANCE", false, true));
  EXPECT_TRUE(calibrated_suffix_scope(2, "ATTACHED_TRANSFER", "FINISHED_WORLD", false, false));
  EXPECT_FALSE(calibrated_suffix_scope(1, "APPROACH_WORLD", "ATTACHED_DESCENT", true, false));
  EXPECT_FALSE(calibrated_suffix_scope(1, "ATTACHED_DESCENT", "ATTACHED_DESCENT", true, false));
  EXPECT_FALSE(calibrated_suffix_scope(2, "ATTACHED_TRANSFER", "RELEASED_CLEARANCE", false, false));
  EXPECT_FALSE(calibrated_suffix_scope(2, "ATTACHED_TRANSFER", "FINISHED_WORLD", true, false));
}
