#include "panda_manipulation_cpp/conditioning_chain.hpp"
#include "panda_manipulation_cpp/conditioning_robot_state.hpp"
#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <random>
#include <sstream>

using namespace panda_manipulation_cpp;

namespace
{
moveit::core::RobotModelPtr model(bool straight = false, bool other_axis = false)
{
  std::ostringstream xml;
  xml << R"(<robot name="seven"><link name="l0"/>)";
  for (int i = 1; i <= 7; ++i) {
    xml << "<link name='l" << i << "'/><joint name='j" << i << "' type='revolute'>"
        << "<parent link='l" << i - 1 << "'/><child link='l" << i << "'/>"
        << "<origin xyz='0.05 0 0.11' rpy='" << (straight ? 0.0 : (i % 2 ? 1.57 : -1.2))
        << " 0 0'/><axis xyz='" << (other_axis && i == 2 ? "1 0 0" : "0 0 1") << "'/>"
        << "<limit lower='-2' upper='2' velocity='1' effort='1'/></joint>";
  }
  xml << R"(<link name="tip"/><joint name="tool" type="fixed"><parent link="l7"/>
      <child link="tip"/><origin xyz="0.08 0.03 0.12" rpy="0.1 0.2 0"/></joint></robot>)";
  auto urdf = urdf::parseURDF(xml.str());
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initString(*urdf, R"(<robot name="seven"><group name="arm">
      <chain base_link="l0" tip_link="tip"/></group></robot>)"))
  {
    return {};
  }
  return std::make_shared<moveit::core::RobotModel>(urdf, srdf);
}

TEST(ConditioningChain, MatchesIndependentMoveItJacobianAndSvd)
{
  const auto robot = model();
  ASSERT_TRUE(robot);
  auto group = robot->getJointModelGroup("arm");
  auto tip = robot->getLinkModel("tip");
  const auto chain = ConditioningChain::make(group, tip);
  ASSERT_TRUE(chain);
  moveit::core::RobotState state(robot);
  state.setToDefaultValues();
  ConditioningPolicy policy;
  const std::vector<double> lower(7, -2.0), upper(7, 2.0);
  std::mt19937 engine(20261215);
  std::uniform_real_distribution<double> angle(-2.0, 2.0);
  int accepted = 0;
  for (int n = 0; n < 4096; ++n) {
    ConditioningChain::Joints q;
    for (auto & v : q) {v = angle(engine);}
    if (n < 14) {q[n / 2] = n % 2 ? -2.0 : 2.0;}
    state.setJointGroupPositions(group, q.data());
    auto ref = evaluate_local_conditioning_state(state, group, tip, lower, upper, policy);
    ASSERT_TRUE(ref.metrics.finite);
    const auto fast = chain->density(q, policy);
    if (fast) {
      ++accepted;
      ASSERT_NEAR(*fast, ref.metrics.density, ref.metrics.density * 1e-8);
    }
  }
  EXPECT_GT(accepted, 4050);
}

TEST(ConditioningChain, RejectsUnsupportedAxisAndPartialChain)
{
  const auto robot = model(false, true);
  ASSERT_TRUE(robot);
  const auto * group = robot->getJointModelGroup("arm");
  EXPECT_FALSE(ConditioningChain::make(group, robot->getLinkModel("tip")));
  EXPECT_FALSE(ConditioningChain::make(group, robot->getLinkModel("l4")));
  EXPECT_FALSE(ConditioningChain::make(nullptr, nullptr));
}

TEST(ConditioningChain, FallsBackOnRankLossInvalidInputAndHardConstraints)
{
  const auto flat = model(true);
  ASSERT_TRUE(flat);
  const auto singular = ConditioningChain::make(
    flat->getJointModelGroup("arm"), flat->getLinkModel("tip"));
  ASSERT_TRUE(singular);
  ConditioningChain::Joints q{};
  ConditioningPolicy policy;
  EXPECT_FALSE(singular->density(q, policy));
  const auto robot = model();
  ASSERT_TRUE(robot);
  const auto chain = ConditioningChain::make(
    robot->getJointModelGroup("arm"), robot->getLinkModel("tip"));
  ASSERT_TRUE(chain);
  q.fill(0.4);
  ASSERT_TRUE(chain->density(q, policy));
  policy.hard_constraints = true;
  EXPECT_FALSE(chain->density(q, policy));
  policy.hard_constraints = false;
  q[3] = 2.001;
  EXPECT_FALSE(chain->density(q, policy));
  q[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(chain->density(q, policy));
}
}  // namespace
