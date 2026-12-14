#include <gtest/gtest.h>
#include <action_msgs/srv/cancel_goal.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "panda_manipulation_cpp/owned_controller_cancellation.hpp"
#include "panda_manipulation_cpp/native_hand_cancel_probe.hpp"

#include <atomic>
#include <limits>
#include <mutex>

using namespace panda_manipulation_cpp;
using HandAction = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ClientGoalHandle<HandAction>;
using CancelResponse = action_msgs::srv::CancelGoal::Response;

namespace
{
ControllerGoalUuid uuid(std::uint8_t value = 1)
{
  ControllerGoalUuid id{};
  id.fill(value);
  return id;
}

ControllerCancellation passing()
{
  ControllerCancellation report;
  report.goal_uuid = uuid();
  report.ack_return_code = 0;
  report.ack_goal_uuids = {uuid()};
  report.terminal_goal_uuid = uuid();
  report.terminal_status = 5;
  report.terminal_error_code = 0;
  report.ack_elapsed_s = 0.1;
  report.terminal_elapsed_s = 0.2;
  return report;
}

struct FakeHandle
{
  ControllerGoalUuid get_goal_id() const {return uuid();}
};

struct FakeClient
{
  std::shared_future<CancelResponse::SharedPtr> response;
  bool throw_request{false};
  int calls{0};
  std::shared_future<CancelResponse::SharedPtr> async_cancel_goal(const std::shared_ptr<FakeHandle> &)
  {
    ++calls;
    if (throw_request) {throw std::runtime_error("injected request failure");}
    return response;
  }
};

template<class Value>
std::shared_future<Value> ready(Value value)
{
  std::promise<Value> promise;
  promise.set_value(std::move(value));
  return promise.get_future().share();
}

GoalHandle::WrappedResult terminal(int code = 5)
{
  GoalHandle::WrappedResult result;
  result.goal_id = uuid();
  result.code = static_cast<rclcpp_action::ResultCode>(code);
  result.result = std::make_shared<HandAction::Result>();
  return result;
}

CancelResponse::SharedPtr acknowledgement()
{
  auto response = std::make_shared<CancelResponse>();
  action_msgs::msg::GoalInfo info;
  info.goal_id.uuid = uuid();
  response->goals_canceling.push_back(info);
  return response;
}

ControllerCancellation observe(const std::shared_ptr<FakeClient> & client,
  std::shared_future<GoalHandle::WrappedResult> future)
{
  return observe_owned_controller_cancellation(client, std::make_shared<FakeHandle>(), future,
    [](const HandAction::Result & result) {return result.error_code;});
}
}  // namespace

namespace
{
sensor_msgs::msg::JointState motion_feedback()
{
  sensor_msgs::msg::JointState message;
  message.header.stamp.sec = 10;
  message.name = panda_start_joint_names();
  message.position = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.039, 0.039};
  message.velocity = {0., 0., 0., 0., 0., 0., 0., -0.003, -0.003};
  return message;
}
}

TEST(NativeHandCancelMotion, RequiresMeasuredMovementOfBothFingersNotStationarity)
{
  auto message = motion_feedback();
  const auto measured = validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, .5);
  EXPECT_EQ(measured.positions, message.position);
  EXPECT_EQ(measured.velocities, message.velocity);
  EXPECT_EQ(measured.displacement_m, (std::vector<double>{.04 - .039, .04 - .039}));
  for (const auto & fingers : std::vector<std::vector<double>>{{.04, .04}, {.039, .04}, {.041, .039}}) {
    message.position[7] = fingers[0];
    message.position[8] = fingers[1];
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, .5), std::runtime_error);
  }
}

TEST(NativeHandCancelMotion, RejectsStaleFutureZeroAndMalformedStamps)
{
  const auto valid = motion_feedback();
  EXPECT_THROW(validate_hand_cancel_motion(valid, 10.501, .1, {.04, .04}, .5), std::runtime_error);
  EXPECT_THROW(validate_hand_cancel_motion(valid, 9.99, .1, {.04, .04}, .5), std::runtime_error);
  for (const int seconds : {0, -1}) {
    auto message = valid;
    message.header.stamp.sec = seconds;
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, .5), std::runtime_error);
  }
  auto message = valid;
  message.header.stamp.nanosec = 1000000000U;
  EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, .5), std::runtime_error);
}

TEST(NativeHandCancelMotion, RejectsIncompleteDuplicateAndNonfiniteFeedback)
{
  const auto valid = motion_feedback();
  for (int kind = 0; kind < 6; ++kind) {
    auto message = valid;
    if (kind == 0) {message.velocity.pop_back();}
    if (kind == 1) {message.position.pop_back();}
    if (kind == 2) {message.name[0] = message.name[1];}
    if (kind == 3) {message.name[0] = "other";}
    if (kind == 4) {message.position[0] = std::numeric_limits<double>::quiet_NaN();}
    if (kind == 5) {message.velocity[8] = std::numeric_limits<double>::infinity();}
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, .5), std::runtime_error);
  }
}

TEST(NativeHandCancelMotion, BoundsWallBudgetReceiptClockAndStart)
{
  const auto message = motion_feedback();
  EXPECT_NO_THROW(validate_hand_cancel_motion(message, 10.5, .5, {.04, .04}, 2.));
  for (const double value : {-0.01, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(validate_hand_cancel_motion(message, value, .1, {.04, .04}, .5), std::runtime_error);
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, value, {.04, .04}, .5), std::runtime_error);
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, value), std::runtime_error);
    EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, value}, .5), std::runtime_error);
  }
  EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .501, {.04, .04}, .5), std::runtime_error);
  EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {.04, .04}, 2.001), std::runtime_error);
  EXPECT_THROW(validate_hand_cancel_motion(message, 10.1, .1, {}, .5), std::runtime_error);
}

TEST(NativeHandCancelMotion, OnlyVerifiedExpectedFaultCanExitCleanlyWithoutTaskSuccess)
{
  const std::string reason = "open gripper: development hand cancellation probe";
  EXPECT_TRUE(native_hand_cancel_probe_handled(true, reason, true, true, false));
  EXPECT_FALSE(native_hand_cancel_probe_handled(false, reason, true, true, false));
  EXPECT_FALSE(native_hand_cancel_probe_handled(true, "other failure", true, true, false));
  EXPECT_FALSE(native_hand_cancel_probe_handled(true, reason, false, true, false));
  EXPECT_FALSE(native_hand_cancel_probe_handled(true, reason, true, false, false));
  EXPECT_FALSE(native_hand_cancel_probe_handled(true, reason, true, true, true));
}

TEST(OwnedControllerCancel, RequiresOwnedUuidAndCanceledTerminal)
{
  const auto report = passing();
  EXPECT_TRUE(report.verified());
  EXPECT_TRUE(report.acknowledged());
  EXPECT_TRUE(report.terminal_confirmed());
  auto other = report;
  other.ack_goal_uuids = {uuid(2)};
  EXPECT_FALSE(other.verified());
  other = report;
  other.terminal_goal_uuid = uuid(2);
  EXPECT_FALSE(other.verified());
  other = report;
  other.terminal_error_code.reset();
  EXPECT_FALSE(other.verified());
}

TEST(OwnedControllerCancel, RejectsEmptyMultipleAndDeniedAcknowledgements)
{
  for (const auto & ids : std::vector<std::vector<ControllerGoalUuid>>{{}, {uuid(), uuid(2)}, {uuid(), uuid()}}) {
    auto report = passing();
    report.ack_goal_uuids = ids;
    EXPECT_FALSE(report.acknowledged());
  }
  for (const int code : {1, 2, 3, -1}) {
    auto report = passing();
    report.ack_return_code = code;
    EXPECT_FALSE(report.verified());
  }
}

TEST(OwnedControllerCancel, SuccessAbortedAndUnknownAreNotCancellation)
{
  for (const int code : {0, 1, 2, 3, 4, 6}) {
    auto report = passing();
    report.terminal_status = code;
    EXPECT_FALSE(report.terminal_confirmed());
  }
}

TEST(OwnedControllerCancel, RejectsMissingNonfiniteAndOverBudgetTimes)
{
  for (const double time : {-0.001, 5.000001, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    auto report = passing();
    report.ack_elapsed_s = time;
    EXPECT_FALSE(report.verified());
    report = passing();
    report.terminal_elapsed_s = time;
    EXPECT_FALSE(report.verified());
  }
  auto report = passing();
  report.ack_elapsed_s.reset();
  EXPECT_FALSE(report.verified());
  report = passing();
  report.terminal_elapsed_s.reset();
  EXPECT_FALSE(report.verified());
  report = passing();
  report.ack_elapsed_s = report.terminal_elapsed_s = 5.0;
  EXPECT_TRUE(report.verified());
}

TEST(OwnedControllerCancel, TransportErrorCannotBeHiddenByValidResults)
{
  auto report = passing();
  report.transport_errors.push_back("injected failure");
  EXPECT_FALSE(report.verified());
  EXPECT_FALSE(ControllerCancellation().verified());
}

TEST(OwnedControllerCancel, ObservesPrecedingTerminalAndIssuesExactlyOneRequest)
{
  auto client = std::make_shared<FakeClient>();
  std::promise<CancelResponse::SharedPtr> response;
  client->response = response.get_future().share();
  std::thread delayed_ack([&response]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    response.set_value(acknowledgement());
  });
  const auto report = observe(client, ready(terminal()));
  delayed_ack.join();
  EXPECT_TRUE(report.verified());
  EXPECT_EQ(report.terminal_elapsed_s, 0.0);
  EXPECT_EQ(client->calls, 1);
}

TEST(OwnedControllerCancel, NullAcknowledgementAndResultFailClosed)
{
  auto client = std::make_shared<FakeClient>();
  client->response = ready(CancelResponse::SharedPtr());
  EXPECT_FALSE(observe(client, ready(terminal())).verified());
  client->response = ready(acknowledgement());
  auto result = terminal();
  result.result.reset();
  EXPECT_FALSE(observe(client, ready(result)).verified());
}

TEST(OwnedControllerCancel, RequestAndFutureExceptionsAreRetained)
{
  auto client = std::make_shared<FakeClient>();
  client->throw_request = true;
  auto report = observe(client, ready(terminal()));
  EXPECT_FALSE(report.verified());
  ASSERT_EQ(report.transport_errors.size(), 1U);
  EXPECT_NE(report.transport_errors[0].find("injected request failure"), std::string::npos);
  client->throw_request = false;
  std::promise<CancelResponse::SharedPtr> ack;
  ack.set_exception(std::make_exception_ptr(std::runtime_error("injected ack failure")));
  client->response = ack.get_future().share();
  std::promise<GoalHandle::WrappedResult> result;
  result.set_exception(std::make_exception_ptr(std::runtime_error("injected result failure")));
  report = observe(client, result.get_future().share());
  EXPECT_FALSE(report.verified());
  EXPECT_EQ(report.transport_errors.size(), 2U);
}

TEST(OwnedControllerCancel, AcknowledgementDeadlineCannotBeExtendedByReadyTerminal)
{
  auto client = std::make_shared<FakeClient>();
  std::promise<CancelResponse::SharedPtr> never;
  client->response = never.get_future().share();
  const auto start = std::chrono::steady_clock::now();
  const auto report = observe(client, ready(terminal()));
  const double duration = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  EXPECT_FALSE(report.verified());
  EXPECT_GE(duration, cancel_ack_wait_s);
  EXPECT_LT(duration, cancel_ack_wait_s + 1.0);
  EXPECT_FALSE(report.ack_elapsed_s.has_value());
  EXPECT_EQ(report.terminal_elapsed_s, 0.0);
}

TEST(OwnedControllerCancel, InvalidFuturesFailClosedWithoutUnboundedWait)
{
  auto client = std::make_shared<FakeClient>();
  const auto report = observe(client, std::shared_future<GoalHandle::WrappedResult>());
  EXPECT_FALSE(report.verified());
  EXPECT_EQ(report.transport_errors.size(), 2U);
  EXPECT_EQ(client->calls, 1);
}

TEST(OwnedControllerCancel, TerminalDeadlineCannotWaitForever)
{
  auto client = std::make_shared<FakeClient>();
  client->response = ready(acknowledgement());
  std::promise<GoalHandle::WrappedResult> never;
  const auto start = std::chrono::steady_clock::now();
  const auto report = observe(client, never.get_future().share());
  const double duration = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  EXPECT_FALSE(report.verified());
  EXPECT_TRUE(report.acknowledged());
  EXPECT_FALSE(report.terminal_status.has_value());
  EXPECT_GE(duration, cancel_terminal_wait_s);
  EXPECT_LT(duration, cancel_terminal_wait_s + 1.0);
}

class ControllerCancelTransport : public ::testing::Test
{
protected:
  using ServerHandle = rclcpp_action::ServerGoalHandle<HandAction>;
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    node = std::make_shared<rclcpp::Node>("owned_controller_cancel_transport");
    server = rclcpp_action::create_server<HandAction>(node, "/owned_controller_cancel_test",
      [](const auto &, auto) {return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;},
      [this](auto) {
        ++cancel_calls;
        return reject_cancel ? rclcpp_action::CancelResponse::REJECT : rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](auto handle) {
        std::lock_guard<std::mutex> lock(mutex);
        handles.push_back(handle);
      });
    client = rclcpp_action::create_client<HandAction>(node, "/owned_controller_cancel_test");
    executor->add_node(node);
    spin = std::thread([this]() {executor->spin();});
    ASSERT_TRUE(client->wait_for_action_server(std::chrono::seconds(5)));
  }

  void TearDown() override
  {
    stop = true;
    if (worker.joinable()) {worker.join();}
    if (executor) {executor->cancel();}
    if (spin.joinable()) {spin.join();}
    if (executor && node) {executor->remove_node(node);}
    client.reset();
    server.reset();
    node.reset();
    executor.reset();
    rclcpp::shutdown();
  }

  GoalHandle::SharedPtr send()
  {
    auto accepted = client->async_send_goal(HandAction::Goal());
    if (accepted.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {return nullptr;}
    const auto handle = accepted.get();
    if (!handle) {return nullptr;}
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto & received : handles) {
          if (received->get_goal_id() == handle->get_goal_id()) {return handle;}
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return nullptr;
  }

  void finish_on_cancel(bool aborted)
  {
    worker = std::thread([this, aborted]() {
      while (!stop) {
        {
          std::lock_guard<std::mutex> lock(mutex);
          for (const auto & handle : handles) {
            if (handle->is_canceling()) {
              auto result = std::make_shared<HandAction::Result>();
              if (aborted) {handle->abort(result);} else {handle->canceled(result);}
              return;
            }
          }
          if (reject_cancel && cancel_calls > 0 && !handles.empty()) {
            handles.front()->abort(std::make_shared<HandAction::Result>());
            return;
          }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
  }

  ControllerCancellation cancel(const GoalHandle::SharedPtr & handle)
  {
    return observe_owned_controller_cancellation(client, handle, client->async_get_result(handle),
      [](const HandAction::Result & result) {return result.error_code;});
  }

  rclcpp::Node::SharedPtr node;
  rclcpp_action::Server<HandAction>::SharedPtr server;
  rclcpp_action::Client<HandAction>::SharedPtr client;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spin, worker;
  std::mutex mutex;
  std::vector<std::shared_ptr<ServerHandle>> handles;
  std::atomic<bool> stop{false};
  std::atomic<bool> reject_cancel{false};
  std::atomic<int> cancel_calls{0};
};

TEST_F(ControllerCancelTransport, CancelsOnlyOwnedGoalWithAnotherGoalActive)
{
  const auto owned = send();
  ASSERT_NE(owned, nullptr);
  const auto other = send();
  ASSERT_NE(other, nullptr);
  finish_on_cancel(false);
  const auto report = cancel(owned);
  EXPECT_TRUE(report.verified());
  EXPECT_EQ(report.goal_uuid, owned->get_goal_id());
  EXPECT_EQ(report.ack_goal_uuids, (std::vector<ControllerGoalUuid>{owned->get_goal_id()}));
  EXPECT_EQ(cancel_calls.load(), 1);
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_EQ(handles.size(), 2U);
  EXPECT_TRUE(handles[1]->is_active());
  EXPECT_FALSE(handles[1]->is_canceling());
}

TEST_F(ControllerCancelTransport, DeniedCancellationIsNotVerified)
{
  reject_cancel = true;
  const auto handle = send();
  ASSERT_NE(handle, nullptr);
  finish_on_cancel(false);
  const auto report = cancel(handle);
  EXPECT_FALSE(report.verified());
  EXPECT_FALSE(report.acknowledged());
  EXPECT_EQ(report.terminal_status, 6);
  EXPECT_EQ(cancel_calls.load(), 1);
}

TEST_F(ControllerCancelTransport, AcknowledgedButAbortedGoalIsNotVerified)
{
  const auto handle = send();
  ASSERT_NE(handle, nullptr);
  finish_on_cancel(true);
  const auto report = cancel(handle);
  EXPECT_TRUE(report.acknowledged());
  EXPECT_FALSE(report.verified());
  EXPECT_EQ(report.terminal_status, 6);
}

TEST_F(ControllerCancelTransport, AcknowledgementWithoutTerminalFailsAtWallDeadline)
{
  const auto handle = send();
  ASSERT_NE(handle, nullptr);
  const auto start = std::chrono::steady_clock::now();
  const auto report = cancel(handle);
  EXPECT_TRUE(report.acknowledged());
  EXPECT_FALSE(report.verified());
  EXPECT_FALSE(report.terminal_status.has_value());
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 6.0);
}
