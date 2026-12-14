#include "panda_manipulation_cpp/node_owned_action_client.hpp"
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <gtest/gtest.h>

using Arm=moveit_msgs::action::ExecuteTrajectory;
using Hand=control_msgs::action::FollowJointTrajectory;
using Slot=panda_manipulation_cpp::NodeOwnedActionClient<Arm>;

class NodeOwnedClient : public testing::Test
{
protected:
  void SetUp() override
  {
    context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
    rclcpp::NodeOptions options;options.context(context).start_parameter_services(false);
    node=std::make_shared<rclcpp::Node>("node_owned_client_test",options);
    slot=std::make_unique<Slot>();
  }
  void TearDown() override
  {
    slot.reset();node.reset();context->shutdown("node-owned client test complete");
  }
  std::shared_ptr<rclcpp::Context> context;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<Slot> slot;
};

TEST_F(NodeOwnedClient, SameNodeAndEndpointReuseOneActualClient)
{
  auto first=slot->get(node,"/owned_client_arm_fixture");
  auto second=slot->get(node,"/owned_client_arm_fixture");
  EXPECT_EQ(first.get(),second.get());EXPECT_EQ(slot->creations(),1U);
}

TEST_F(NodeOwnedClient, DifferentEndpointCannotSilentlyReplaceTheClient)
{
  slot->get(node,"/owned_client_arm_fixture");
  EXPECT_THROW(slot->get(node,"/other_arm_fixture"),std::invalid_argument);
  EXPECT_EQ(slot->creations(),1U);
}

TEST_F(NodeOwnedClient, DifferentNodeCannotReuseTheClient)
{
  slot->get(node,"/owned_client_arm_fixture");
  rclcpp::NodeOptions options;options.context(context);
  auto other=std::make_shared<rclcpp::Node>("other_owned_client_test",options);
  EXPECT_THROW(slot->get(other,"/owned_client_arm_fixture"),std::invalid_argument);
}

TEST_F(NodeOwnedClient, EmptyNodeOrEndpointCannotCreateAClient)
{
  EXPECT_THROW(slot->get(nullptr,"/owned_client_arm_fixture"),std::invalid_argument);
  EXPECT_THROW(slot->get(node,""),std::invalid_argument);
  EXPECT_EQ(slot->creations(),0U);
}

TEST_F(NodeOwnedClient, ExternalReferenceReleaseDoesNotRemoveTheRegisteredWaitable)
{
  auto client=slot->get(node,"/owned_client_arm_fixture");
  std::weak_ptr<rclcpp_action::Client<Arm>> weak=client;
  client.reset();
  EXPECT_FALSE(weak.expired());
  std::size_t seen=0;
  node->get_node_base_interface()->get_default_callback_group()->collect_all_ptrs(
    [](const rclcpp::SubscriptionBase::SharedPtr &){},[](const rclcpp::ServiceBase::SharedPtr &){},
    [](const rclcpp::ClientBase::SharedPtr &){},[](const rclcpp::TimerBase::SharedPtr &){},
    [&](const rclcpp::Waitable::SharedPtr &){++seen;});
  EXPECT_GE(seen,1U);EXPECT_EQ(slot->creations(),1U);
  slot.reset();EXPECT_TRUE(weak.expired());
}

TEST_F(NodeOwnedClient, HandAndArmSlotsOwnSeparateClients)
{
  panda_manipulation_cpp::NodeOwnedActionClient<Hand> hand;
  auto arm=slot->get(node,"/owned_client_arm_fixture");
  auto fingers=hand.get(node,"/owned_client_hand_fixture");
  EXPECT_NE(static_cast<rclcpp::Waitable*>(arm.get()),static_cast<rclcpp::Waitable*>(fingers.get()));
  EXPECT_EQ(hand.creations(),1U);EXPECT_EQ(slot->creations(),1U);
}
