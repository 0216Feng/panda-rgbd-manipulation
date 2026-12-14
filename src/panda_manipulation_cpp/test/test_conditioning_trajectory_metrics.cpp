#include "panda_manipulation_cpp/conditioning_trajectory_metrics.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <random>
#include <thread>

using namespace panda_manipulation_cpp;

class ConditioningTrajectory : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto urdf = urdf::parseURDF(R"(<robot name="fixture">
      <link name="base"/><link name="x"/><link name="y"/><link name="tip"/><link name="finger"/>
      <joint name="jx" type="prismatic"><parent link="base"/><child link="x"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="jy" type="prismatic"><parent link="x"/><child link="y"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="jz" type="prismatic"><parent link="y"/><child link="tip"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <joint name="finger_joint" type="prismatic"><parent link="tip"/><child link="finger"/><axis xyz="1 0 0"/><limit lower="0" upper="0.04" effort="1" velocity="1"/></joint>
      </robot>)");
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(urdf);
    ASSERT_TRUE(srdf->initString(*urdf, R"(<robot name="fixture"><group name="arm"><chain base_link="base" tip_link="tip"/></group></robot>)"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  }

  robot_trajectory::RobotTrajectory trajectory(double from, double to)
  {
    robot_trajectory::RobotTrajectory result(model, "arm");
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    state.setJointGroupPositions("arm", std::vector<double>{from, 0, 0});
    result.addSuffixWayPoint(state, 0);
    state.setJointGroupPositions("arm", std::vector<double>{to, 0, 0});
    result.addSuffixWayPoint(state, 1);
    return result;
  }
  moveit::core::RobotModelPtr model;
};

TEST_F(ConditioningTrajectory, AnalyticIntegralAndCondition)
{
  auto result = conditioning_trajectory_metrics(trajectory(0, 0.1), "tip");
  ASSERT_TRUE(result.valid) << result.reason;
  EXPECT_NEAR(result.joint_path_length_l2, 0.1, 1e-12);
  EXPECT_NEAR(result.min_sigma, 1, 1e-12);
  EXPECT_NEAR(result.max_condition, 1, 1e-12);
  EXPECT_NEAR(result.min_joint_margin, 0.45, 1e-12);
  EXPECT_NEAR(result.integrated_cost, 0.1 * (1 + 2 * 0.05 / 1.05 + 0.05), 1e-12);
}

TEST_F(ConditioningTrajectory, EmptyAndUnknownTipFailClosed)
{
  robot_trajectory::RobotTrajectory empty(model, "arm");
  EXPECT_FALSE(conditioning_trajectory_metrics(empty, "tip").valid);
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, 0.1), "missing").valid);
}

TEST_F(ConditioningTrajectory, NonfiniteAndOutsideBoundsFailClosed)
{
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, std::numeric_limits<double>::quiet_NaN()), "tip").valid);
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0.9, 1.1), "tip").valid);
}

TEST_F(ConditioningTrajectory, BudgetAndTinyStepAreBounded)
{
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, 0.1), "tip", {}, 0.01, 5).valid);
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, 0.1), "tip", {}, 1e-300, 5).valid);
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, 0.1), "tip", {}, 0, 5).valid);
}

TEST_F(ConditioningTrajectory, JumpAndHardMarginReject)
{
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(-1, 1), "tip").valid);
  ConditioningPolicy policy;
  policy.hard_constraints = true;
  policy.min_joint_margin = 0.49;
  EXPECT_FALSE(conditioning_trajectory_metrics(trajectory(0, 0.1), "tip", policy).valid);
}

namespace
{
ConditioningMetrics old_by_value_metrics(moveit::core::RobotState state, const ConditioningPolicy & policy = {})
{
  state.update();
  const auto * group = state.getRobotModel()->getJointModelGroup("arm");
  const auto * tip = state.getRobotModel()->getLinkModel("tip");
  Eigen::MatrixXd jacobian;
  std::vector<double> positions, lower, upper;
  state.copyJointGroupPositions(group, positions);
  for (const auto & name : group->getVariableNames()) {
    const auto & bounds = state.getRobotModel()->getVariableBounds(name);
    lower.push_back(bounds.min_position_);
    upper.push_back(bounds.max_position_);
  }
  if (!state.getJacobian(group, tip, Eigen::Vector3d::Zero(), jacobian) || jacobian.rows() != 6) {
    return {};
  }
  return evaluate_conditioning(jacobian.topRows(3), positions, lower, upper, policy);
}

RobotConditioningSample local_metrics(moveit::core::RobotState & state, const ConditioningPolicy & policy = {})
{
  const auto * group = state.getRobotModel()->getJointModelGroup("arm");
  std::vector<double> lower, upper;
  for (const auto & name : group->getVariableNames()) {
    const auto & bounds = state.getRobotModel()->getVariableBounds(name);
    lower.push_back(bounds.min_position_);
    upper.push_back(bounds.max_position_);
  }
  return evaluate_local_conditioning_state(state, group, state.getRobotModel()->getLinkModel("tip"), lower, upper, policy);
}
}

TEST_F(ConditioningTrajectory, LocalStateEqualsOldByValueAndPreservesAllPositions)
{
  std::mt19937 engine(42);
  std::uniform_real_distribution<double> position(-1, 1);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.setVariablePosition("finger_joint", .029);
  for (int i = 0; i < 1000; ++i) {
    state.setJointGroupPositions("arm", std::vector<double>{position(engine), position(engine), position(engine)});
    const std::vector<double> before(state.getVariablePositions(), state.getVariablePositions() + state.getVariableCount());
    const auto reference = old_by_value_metrics(state);
    const auto local = local_metrics(state);
    ASSERT_TRUE(local.jacobian_available);
    ASSERT_TRUE(conditioning_metrics_equal(reference, local.metrics));
    EXPECT_EQ(before, std::vector<double>(state.getVariablePositions(), state.getVariablePositions() + state.getVariableCount()));
  }
}

TEST_F(ConditioningTrajectory, LocalStateNonfiniteAndOutsideBoundsMatchReferenceRejection)
{
  for (const double value : {std::numeric_limits<double>::quiet_NaN(), 1.1, -1.1}) {
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    state.setJointGroupPositions("arm", std::vector<double>{value, 0, 0});
    const auto reference = old_by_value_metrics(state);
    const auto local = local_metrics(state).metrics;
    EXPECT_FALSE(reference.finite);
    EXPECT_FALSE(local.finite);
    EXPECT_TRUE(conditioning_metrics_equal(reference, local));
  }
}

TEST_F(ConditioningTrajectory, LocalStateHardPolicyAndMissingInputsFailClosed)
{
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.setJointGroupPositions("arm", std::vector<double>{.5, 0, 0});
  ConditioningPolicy policy;
  policy.hard_constraints = true;
  policy.min_joint_margin = .49;
  const auto reference = old_by_value_metrics(state, policy);
  const auto local = local_metrics(state, policy).metrics;
  EXPECT_TRUE(conditioning_metrics_equal(reference, local));
  EXPECT_FALSE(conditioning_allowed(local, policy));
  EXPECT_FALSE(evaluate_local_conditioning_state(state, nullptr, nullptr, {}, {}, policy).jacobian_available);
}

TEST_F(ConditioningTrajectory, ConcurrentLocalCopiesDoNotMutateRequestInitialState)
{
  moveit::core::RobotState initial(model);
  initial.setToDefaultValues();
  initial.setJointGroupPositions("arm", std::vector<double>{.1, .2, .3});
  initial.setVariablePosition("finger_joint", .029);
  initial.update();
  const std::vector<double> before(initial.getVariablePositions(), initial.getVariablePositions() + initial.getVariableCount());
  std::atomic<int> mismatches{0};
  std::vector<std::thread> threads;
  for (int worker = 0; worker < 8; ++worker) {
    threads.emplace_back([&initial, &mismatches, worker]() {
      std::mt19937 engine(42 + worker);
      std::uniform_real_distribution<double> position(-1, 1);
      for (int i = 0; i < 125; ++i) {
        auto local = initial;
        local.setJointGroupPositions("arm", std::vector<double>{position(engine), position(engine), position(engine)});
        const auto reference = old_by_value_metrics(local);
        if (!conditioning_metrics_equal(reference, local_metrics(local).metrics) || local.getVariablePosition("finger_joint") != .029) {
          ++mismatches;
        }
      }
    });
  }
  for (auto & thread : threads) {thread.join();}
  EXPECT_EQ(mismatches.load(), 0);
  EXPECT_EQ(before, std::vector<double>(initial.getVariablePositions(), initial.getVariablePositions() + initial.getVariableCount()));
}

TEST_F(ConditioningTrajectory, SevenRevoluteStateTransformsMatchOldMetrics)
{
  std::string xml = "<robot name='seven'><link name='base'/>";
  for (int i = 1; i <= 7; ++i) {
    const std::string parent = i == 1 ? "base" : "l" + std::to_string(i - 1);
    const std::string child = "l" + std::to_string(i);
    const std::string axis = i % 3 == 0 ? "1 0 0" : (i % 3 == 1 ? "0 0 1" : "0 1 0");
    xml += "<link name='" + child + "'/><joint name='j" + std::to_string(i) +
      "' type='revolute'><parent link='" + parent + "'/><child link='" + child +
      "'/><origin xyz='0.1 0.04 0.08'/><axis xyz='" + axis +
      "'/><limit lower='-1' upper='1' effort='1' velocity='1'/></joint>";
  }
  xml += "<link name='tip'/><joint name='tcp' type='fixed'><parent link='l7'/><child link='tip'/><origin xyz='0.05 0.02 0.03'/></joint></robot>";
  const auto urdf = urdf::parseURDF(xml);
  auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(urdf);
  ASSERT_TRUE(srdf->initString(*urdf, "<robot name='seven'><group name='arm'><chain base_link='base' tip_link='tip'/></group></robot>"));
  auto seven = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  moveit::core::RobotState state(seven);
  state.setToDefaultValues();
  std::mt19937 engine(71);
  std::uniform_real_distribution<double> position(-1, 1);
  for (int sample = 0; sample < 200; ++sample) {
    std::vector<double> q(7);
    for (auto & value : q) {value = position(engine);}
    state.setJointGroupPositions("arm", q);
    const auto reference = old_by_value_metrics(state);
    const auto local = local_metrics(state);
    ASSERT_TRUE(local.jacobian_available);
    ASSERT_TRUE(conditioning_metrics_equal(reference, local.metrics));
    EXPECT_TRUE(local.metrics.finite);
  }
}

TEST_F(ConditioningTrajectory, ParityComparisonRejectsEveryChangedField)
{
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  const auto original = local_metrics(state).metrics;
  auto changed = original;
  changed.finite = !original.finite;
  EXPECT_FALSE(conditioning_metrics_equal(original, changed));
  for (const int field : {0, 1, 2, 3}) {
    changed = original;
    double * value = field == 0 ? &changed.sigma_min : (field == 1 ? &changed.condition :
      (field == 2 ? &changed.joint_margin : &changed.density));
    *value = std::nextafter(*value, std::numeric_limits<double>::infinity());
    EXPECT_FALSE(conditioning_metrics_equal(original, changed));
  }
}
