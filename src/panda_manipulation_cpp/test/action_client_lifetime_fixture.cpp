#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "panda_manipulation_cpp/node_owned_action_client.hpp"

#include <chrono>
#include <cstdio>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

using Action = moveit_msgs::action::ExecuteTrajectory;
using Client = rclcpp_action::Client<Action>;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode != "ephemeral" && mode != "retained") {return 2;}
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
  auto node = std::make_shared<rclcpp::Node>("client_lifetime_fixture_" + std::to_string(getpid()), options);
  auto group = node->get_node_base_interface()->get_default_callback_group();
  const auto endpoint = "/client_lifetime_fixture_" + std::to_string(getpid());
  std::unique_ptr<panda_manipulation_cpp::NodeOwnedActionClient<Action>> retained;
  if (mode == "retained") {retained = std::make_unique<panda_manipulation_cpp::NodeOwnedActionClient<Action>>();}
  auto client = retained ? retained->get(node, endpoint) : rclcpp_action::create_client<Action>(node, endpoint);
  const auto * address = static_cast<rclcpp::Waitable *>(client.get());
  std::promise<void> acquired, release, finished;
  auto acquired_future = acquired.get_future();
  auto release_future = release.get_future().share();
  auto finished_future = finished.get_future();

  std::thread collector([&]() {
    group->collect_all_ptrs(
      [](const rclcpp::SubscriptionBase::SharedPtr &) {},
      [](const rclcpp::ServiceBase::SharedPtr &) {},
      [](const rclcpp::ClientBase::SharedPtr &) {},
      [](const rclcpp::TimerBase::SharedPtr &) {},
      [&](const rclcpp::Waitable::SharedPtr & waitable) {
        if (waitable.get() == address) {
          std::puts("PANDA_LIFETIME_COLLECTOR_HOLDS_CLIENT");
          std::fflush(stdout);
          acquired.set_value();
          release_future.wait();
        }
      });
    finished.set_value();
  });
  if (acquired_future.wait_for(3s) != std::future_status::ready) {
    release.set_value();
    collector.join();
    std::puts("PANDA_LIFETIME_SETUP_FAILED");
    return 3;
  }
  client.reset();
  std::printf("PANDA_LIFETIME_EXTERNAL_REFERENCE_RELEASED mode=%s\n", mode.c_str());
  std::fflush(stdout);
  release.set_value();
  if (finished_future.wait_for(2s) != std::future_status::ready) {
    std::printf("PANDA_LIFETIME_COLLECTION_BLOCKED mode=%s\n", mode.c_str());
    std::fflush(stdout);
    while (true) {std::this_thread::sleep_for(20ms);}
  }
  collector.join();
  retained.reset();
  node.reset();
  rclcpp::shutdown();
  std::printf("PANDA_LIFETIME_COLLECTION_COMPLETED mode=%s\n", mode.c_str());
  return 0;
}
