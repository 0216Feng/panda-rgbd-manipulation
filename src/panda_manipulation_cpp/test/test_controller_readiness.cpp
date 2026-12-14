#include "panda_manipulation_cpp/controller_readiness.hpp"

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>

using Service = controller_manager_msgs::srv::ListControllers;
using panda_manipulation_cpp::ControllerReadinessRead;
using panda_manipulation_cpp::wait_for_controller_readiness;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class ControllerReadinessTransport : public ::testing::Test
{
protected:
  enum class Mode {active, transition, late_active, silent, inactive};

  void SetUp() override
  {
    static std::atomic<unsigned int> sequence{0};
    const auto id = std::to_string(++sequence);
    endpoint = "/controller_readiness_test_" + id;
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context).start_parameter_services(false).start_parameter_event_publisher(false);
    server_node = std::make_shared<rclcpp::Node>("readiness_server_" + id, options);
    client_node = std::make_shared<rclcpp::Node>("readiness_client_" + id, options);
    client = client_node->create_client<Service>(endpoint);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(executor_options, 2);
    executor->add_node(server_node);
    executor->add_node(client_node);
    spin = std::thread([this]() {executor->spin();});
  }

  void TearDown() override
  {
    executor->cancel();
    spin.join();
    executor->remove_node(client_node);
    executor->remove_node(server_node);
    service.reset();
    client.reset();
    client_node.reset();
    server_node.reset();
    executor.reset();
    context->shutdown("readiness transport test finished");
  }

  void start_service(Mode chosen)
  {
    mode.store(chosen);
    // Defer explicitly so silence really means no DDS response, not an empty reply.
    service = server_node->create_service<Service>(endpoint,
      [this](std::shared_ptr<rclcpp::Service<Service>> handle,
      std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Service::Request>) {
        const unsigned int index = ++calls;
        const auto current = mode.load();
        if (current == Mode::silent) {return;}
        if (current == Mode::late_active && index == 1) {std::this_thread::sleep_for(1300ms);}
        Service::Response response;
        for (const auto & name : {"joint_state_broadcaster", "panda_arm_controller", "panda_hand_controller"}) {
          controller_manager_msgs::msg::ControllerState state;
          state.name = name;
          state.state = "active";
          response.controller.push_back(state);
        }
        if (current == Mode::inactive || (current == Mode::late_active && index == 2)) {
          response.controller.back().state = "inactive";
        }
        if (current == Mode::transition && index == 1) {response.controller.pop_back();}
        if (current == Mode::transition && index == 2) {response.controller.back().name = "other_hand_controller";}
        handle->send_response(*header, response);
      });
  }

  void run()
  {
    wait_for_controller_readiness(client, [this]() {return context->is_valid();},
      [this](const auto & read) {reads.push_back(read);});
  }

  void record()
  {
    const auto timeouts = std::count_if(reads.begin(), reads.end(), [](const auto & read) {return read.outcome == "timeout";});
    RecordProperty("reads", std::to_string(reads.size()));
    RecordProperty("server_requests", std::to_string(calls.load()));
    RecordProperty("timeouts", std::to_string(timeouts));
    RecordProperty("last_outcome", reads.empty() ? "none" : reads.back().outcome);
    if (!reads.empty()) {RecordProperty("last_elapsed_s", std::to_string(reads.back().elapsed_s));}
  }

  std::string endpoint;
  std::shared_ptr<rclcpp::Context> context;
  rclcpp::Node::SharedPtr server_node, client_node;
  rclcpp::Client<Service>::SharedPtr client;
  rclcpp::Service<Service>::SharedPtr service;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spin;
  std::atomic<Mode> mode{Mode::active};
  std::atomic<unsigned int> calls{0};
  std::vector<ControllerReadinessRead> reads;
};

TEST_F(ControllerReadinessTransport, ActualActiveReplyIsRequired)
{
  start_service(Mode::active);
  EXPECT_NO_THROW(run());
  ASSERT_FALSE(reads.empty());
  EXPECT_EQ(reads.back().outcome, "active");
  EXPECT_EQ(reads.back().controllers.size(), 3U);
  EXPECT_EQ(client->prune_pending_requests(), 0U);
  record();
}

TEST_F(ControllerReadinessTransport, PivotStartupDoesNotAuthorizeAnInactiveDispatch)
{
  using namespace panda_manipulation_cpp;
  const auto a=gate_limits(ControllerGate::preplan), b=gate_limits(ControllerGate::predispatch);
  EXPECT_EQ(a.discovery_s+b.discovery_s,5);EXPECT_EQ(a.read_s+b.read_s,20);EXPECT_EQ(a.attempts+b.attempts,200u);
  start_service(Mode::active);
  const auto check=[&](ControllerGate gate) {
    wait_for_controller_readiness(client,[this](){return context->is_valid();},
      [this](const auto & r){reads.push_back(r);},gate);
  };
  ASSERT_NO_THROW(check(ControllerGate::preplan));
  mode.store(Mode::inactive);
  ASSERT_THROW(check(ControllerGate::predispatch),std::runtime_error);
  ASSERT_EQ(reads.size(),2u);EXPECT_EQ(reads.front().outcome,"active");EXPECT_EQ(reads.back().outcome,"not_active");
}

TEST_F(ControllerReadinessTransport, MissingAndWrongControllerNamesDoNotReleaseReadiness)
{
  start_service(Mode::transition);
  EXPECT_NO_THROW(run());
  ASSERT_EQ(reads.size(), 3U);
  EXPECT_EQ(reads[0].outcome, "not_active");
  EXPECT_EQ(reads[1].outcome, "not_active");
  EXPECT_EQ(reads[2].outcome, "active");
  record();
}

TEST_F(ControllerReadinessTransport, LateActiveReplyCannotReplaceTheCurrentInactiveReply)
{
  start_service(Mode::late_active);
  EXPECT_NO_THROW(run());
  ASSERT_EQ(reads.size(), 3U);
  EXPECT_EQ(reads[0].outcome, "timeout");
  EXPECT_EQ(reads[0].pending_removed, true);
  EXPECT_GE(reads[0].elapsed_s, 1.0);
  EXPECT_EQ(reads[1].outcome, "not_active");
  EXPECT_EQ(reads[2].outcome, "active");
  EXPECT_GE(reads[2].elapsed_s, 1.3);
  EXPECT_LT(reads[2].elapsed_s, 3.0);
  EXPECT_EQ(client->prune_pending_requests(), 0U);
  record();
}

TEST_F(ControllerReadinessTransport, SilenceExhaustsTheOriginalTwentySecondBudget)
{
  start_service(Mode::silent);
  ASSERT_TRUE(client->wait_for_service(5s));
  const auto started = Clock::now();
  bool released = false;
  try {run(); released = true;} catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("readiness budget"), std::string::npos);
  }
  const double duration = std::chrono::duration<double>(Clock::now() - started).count();
  EXPECT_FALSE(released);
  EXPECT_GE(duration, 20.0);
  EXPECT_LT(duration, 22.0);
  ASSERT_FALSE(reads.empty());
  for (const auto & read : reads) {
    EXPECT_EQ(read.outcome, "timeout");
    EXPECT_EQ(read.pending_removed, true);
  }
  EXPECT_EQ(client->prune_pending_requests(), 0U);
  record();
}

TEST_F(ControllerReadinessTransport, InactiveRepliesCannotExtendTheTwentySecondBudget)
{
  start_service(Mode::inactive);
  ASSERT_TRUE(client->wait_for_service(5s));
  const auto started = Clock::now();
  EXPECT_THROW(run(), std::runtime_error);
  const double duration = std::chrono::duration<double>(Clock::now() - started).count();
  EXPECT_GE(duration, 20.0);
  EXPECT_LT(duration, 22.0);
  ASSERT_FALSE(reads.empty());
  EXPECT_LE(reads.size(), 200U);
  for (const auto & read : reads) {EXPECT_EQ(read.outcome, "not_active");}
  EXPECT_EQ(client->prune_pending_requests(), 0U);
  record();
}

TEST_F(ControllerReadinessTransport, UnavailableServiceExhaustsOnlyDiscoveryBudget)
{
  const auto started = Clock::now();
  EXPECT_THROW(run(), std::runtime_error);
  const double duration = std::chrono::duration<double>(Clock::now() - started).count();
  EXPECT_GE(duration, 5.0);
  EXPECT_LT(duration, 7.0);
  EXPECT_TRUE(reads.empty());
  EXPECT_EQ(calls, 0U);
  record();
}

TEST_F(ControllerReadinessTransport, ContextShutdownDoesNotReleaseOrLeavePendingRequests)
{
  start_service(Mode::silent);
  ASSERT_TRUE(client->wait_for_service(5s));
  std::thread stop([this]() {
    const auto deadline = Clock::now() + 5s;
    while (calls.load() == 0 && Clock::now() < deadline) {std::this_thread::sleep_for(5ms);}
    context->shutdown("injected readiness cancellation");
  });
  EXPECT_THROW(run(), std::runtime_error);
  stop.join();
  EXPECT_GT(calls, 0U);
  EXPECT_FALSE(context->is_valid());
  EXPECT_EQ(client->prune_pending_requests(), 0U);
  record();
}

struct InvalidClient
{
  bool available{true};
  bool request_throws{false};
  std::size_t requests{0};
  std::shared_future<Service::Response::SharedPtr> future;
  bool wait_for_service(std::chrono::seconds) {return available;}
  auto async_send_request(Service::Request::SharedPtr)
  {
    ++requests;
    if (request_throws) {throw std::runtime_error("injected request failure");}
    return future;
  }
  bool remove_pending_request(const std::shared_future<Service::Response::SharedPtr> &) {return true;}
};

TEST(ControllerReadinessInvalid, NullReplyFailsClosed)
{
  auto client = std::make_shared<InvalidClient>();
  std::promise<Service::Response::SharedPtr> response;
  client->future = response.get_future().share();
  response.set_value(nullptr);
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return true;}, [](const auto &) {}), std::runtime_error);
  EXPECT_EQ(client->requests, 1U);
}

TEST(ControllerReadinessInvalid, FutureExceptionFailsClosed)
{
  auto client = std::make_shared<InvalidClient>();
  std::promise<Service::Response::SharedPtr> response;
  client->future = response.get_future().share();
  response.set_exception(std::make_exception_ptr(std::runtime_error("injected response failure")));
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return true;}, [](const auto &) {}), std::runtime_error);
  EXPECT_EQ(client->requests, 1U);
}

TEST(ControllerReadinessInvalid, RequestExceptionFailsClosed)
{
  auto client = std::make_shared<InvalidClient>();
  client->request_throws = true;
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return true;}, [](const auto &) {}), std::runtime_error);
  EXPECT_EQ(client->requests, 1U);
}

TEST(ControllerReadinessInvalid, UnavailableServiceDoesNotIssueAQuery)
{
  auto client = std::make_shared<InvalidClient>();
  client->available = false;
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return true;}, [](const auto &) {}), std::runtime_error);
  EXPECT_EQ(client->requests, 0U);
}

TEST(ControllerReadinessInvalid, StoppedContextDoesNotIssueAQuery)
{
  auto client = std::make_shared<InvalidClient>();
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return false;}, [](const auto &) {}), std::runtime_error);
  EXPECT_EQ(client->requests, 0U);
}

TEST(ControllerReadinessInvalid, InvalidFutureFailsClosed)
{
  auto client = std::make_shared<InvalidClient>();
  EXPECT_THROW(wait_for_controller_readiness(client, []() {return true;}, [](const auto &) {}), std::future_error);
  EXPECT_EQ(client->requests, 1U);
}
