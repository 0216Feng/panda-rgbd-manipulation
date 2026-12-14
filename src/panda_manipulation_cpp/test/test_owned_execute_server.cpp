#include "panda_manipulation_cpp/owned_execute_server.hpp"
#include <gtest/gtest.h>
#include <action_msgs/srv/cancel_goal.hpp>
#include <atomic>
#include <thread>

using panda_manipulation_cpp::OwnedExecuteServer;
using Action=OwnedExecuteServer::Action;
using ClientHandle=rclcpp_action::ClientGoalHandle<Action>;

class OwnedExecuteTransport : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0,nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    static int index=0;name="/owned_execute_test_"+std::to_string(++index);
    node=std::make_shared<rclcpp::Node>("owned_execute_transport");
    server=std::make_unique<OwnedExecuteServer>(node,
      [this](const auto &,auto callback) {
        ++starts;if (!start_ok) {return false;}
        std::lock_guard<std::mutex> lock(mutex);completion=callback;return true;
      },[this]() {++stops;finish(stop_status);},[this](){return available.load();},name);
    client=rclcpp_action::create_client<Action>(node,name);
    executor.add_node(node);thread=std::thread([this](){executor.spin();});
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(5)));
  }
  void TearDown() override
  {
    executor.cancel();if (thread.joinable()) {thread.join();}
    server.reset();client.reset();executor.remove_node(node);node.reset();
  }
  std::shared_ptr<ClientHandle> goal()
  {
    auto future=client->async_send_goal(Action::Goal{});
    if (future.wait_for(std::chrono::seconds(3))!=std::future_status::ready) {throw std::runtime_error("goal response missing");}
    return future.get();
  }
  void finish(int code)
  {
    OwnedExecuteServer::Complete callback;
    {std::lock_guard<std::mutex> lock(mutex);callback=completion;}
    if (callback) {callback(code);}
  }
  std::string name;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<OwnedExecuteServer> server;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread thread;std::mutex mutex;OwnedExecuteServer::Complete completion;
  std::atomic<int> starts{0},stops{0},stop_status{-7};std::atomic<bool> available{true},start_ok{true};
};

TEST_F(OwnedExecuteTransport, NonblockingOwnerRejectsOverlapAndCancelsOnlyAcceptedGoal)
{
  auto handle=goal();ASSERT_NE(handle,nullptr);auto result=client->async_get_result(handle);
  EXPECT_EQ(goal(),nullptr);EXPECT_EQ(starts,1);
  auto canceled=client->async_cancel_goal(handle);
  ASSERT_EQ(canceled.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  const auto ack=canceled.get();ASSERT_EQ(ack->goals_canceling.size(),1u);
  EXPECT_EQ(ack->return_code,0);EXPECT_EQ(ack->goals_canceling[0].goal_id.uuid,handle->get_goal_id());
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  const auto outcome=result.get();EXPECT_EQ(outcome.code,rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(outcome.goal_id,handle->get_goal_id());EXPECT_EQ(outcome.result->error_code.val,-7);EXPECT_EQ(stops,1);
  auto next=goal();ASSERT_NE(next,nullptr);auto completed=client->async_get_result(next);finish(1);
  ASSERT_EQ(completed.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  EXPECT_EQ(completed.get().code,rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(OwnedExecuteTransport, UnknownUuidCannotStopCurrentExecution)
{
  auto handle=goal();ASSERT_NE(handle,nullptr);auto result=client->async_get_result(handle);
  auto cancel_client=node->create_client<action_msgs::srv::CancelGoal>(name+"/_action/cancel_goal");
  ASSERT_TRUE(cancel_client->wait_for_service(std::chrono::seconds(3)));
  auto request=std::make_shared<action_msgs::srv::CancelGoal::Request>();request->goal_info.goal_id.uuid.fill(99);
  auto cancel=cancel_client->async_send_request(request);
  ASSERT_EQ(cancel.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  EXPECT_TRUE(cancel.get()->goals_canceling.empty());EXPECT_EQ(stops,0);
  EXPECT_NE(result.wait_for(std::chrono::milliseconds(50)),std::future_status::ready);finish(1);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(OwnedExecuteTransport, SuccessfulCompletionAfterCancelIsNotInventedCanceledProof)
{
  stop_status=1;auto handle=goal();ASSERT_NE(handle,nullptr);auto result=client->async_get_result(handle);
  auto cancel=client->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(std::chrono::seconds(3)),std::future_status::ready);EXPECT_EQ(cancel.get()->return_code,0);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  const auto outcome=result.get();EXPECT_EQ(outcome.code,rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(outcome.result->error_code.val,-4);
}

TEST_F(OwnedExecuteTransport, UnavailableManagerRejectsAndFailedPushAborts)
{
  available=false;EXPECT_EQ(goal(),nullptr);EXPECT_EQ(starts,0);
  available=true;start_ok=false;auto handle=goal();ASSERT_NE(handle,nullptr);auto result=client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(3)),std::future_status::ready);
  EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
}
