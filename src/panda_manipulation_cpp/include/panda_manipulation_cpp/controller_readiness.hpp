#pragma once

#include <controller_manager_msgs/srv/list_controllers.hpp>

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace panda_manipulation_cpp
{
struct ControllerReadinessRead
{
  std::size_t attempt;
  std::string outcome;
  std::optional<bool> pending_removed;
  double elapsed_s;
  std::vector<std::pair<std::string, std::string>> controllers;
};

enum class ControllerGate { usual, preplan, predispatch };
struct ControllerGateLimits {int discovery_s,read_s;size_t attempts;};
constexpr ControllerGateLimits gate_limits(ControllerGate gate)
{
  switch(gate) {
    case ControllerGate::preplan:return {5,19,199};
    case ControllerGate::predispatch:return {0,1,1};
    default:return {5,20,200};
  }
}

// Called on a task thread while another thread spins the client's executor.
// Test and production callers use these same fixed wall deadlines.
template<class Client, class Running, class Emit>
void wait_for_controller_readiness(const Client & client, Running running, Emit emit,
  ControllerGate gate=ControllerGate::usual)
{
  using Clock = std::chrono::steady_clock;
  const auto limits=gate_limits(gate);
  if (!client->wait_for_service(std::chrono::seconds(limits.discovery_s))) {
    throw std::runtime_error("controller lifecycle service unavailable");
  }
  const auto started = Clock::now();
  // Split the existing 20 s / 200 reads across startup and one immediate pre-motion read.
  const auto deadline = started + std::chrono::seconds(limits.read_s);
  const std::vector<std::string> required = {"joint_state_broadcaster", "panda_arm_controller", "panda_hand_controller"};
  const auto elapsed = [&]() {return std::chrono::duration<double>(Clock::now() - started).count();};
  const auto backoff = [&]() {
      std::this_thread::sleep_until(std::min(deadline, Clock::now() + std::chrono::milliseconds(100)));
    };
  std::size_t attempts = 0;
  while (running() && Clock::now() < deadline && attempts < limits.attempts) {
    ++attempts;
    auto future = client->async_send_request(
      std::make_shared<controller_manager_msgs::srv::ListControllers::Request>());
    const auto read_budget = std::min(deadline - Clock::now(),
      std::chrono::duration_cast<Clock::duration>(std::chrono::seconds(1)));
    if (read_budget <= Clock::duration::zero() || future.wait_for(read_budget) != std::future_status::ready) {
      const bool pending_removed = client->remove_pending_request(future);
      emit(ControllerReadinessRead{attempts, "timeout", pending_removed, elapsed(), {}});
      backoff();
      continue;
    }
    const auto response = future.get();
    if (!response) {throw std::runtime_error("controller lifecycle response missing");}
    ControllerReadinessRead read{attempts, "not_active", std::nullopt, elapsed(), {}};
    for (const auto & controller : response->controller) {
      read.controllers.emplace_back(controller.name, controller.state);
    }
    const bool active = std::all_of(required.begin(), required.end(), [&response](const auto & name) {
        return std::any_of(response->controller.begin(), response->controller.end(), [&name](const auto & controller) {
            return controller.name == name && controller.state == "active";
          });
      });
    if (active) {read.outcome = "active";}
    emit(read);
    if (active && Clock::now() < deadline) {return;}
    backoff();
  }
  throw std::runtime_error("arm, hand, and feedback controllers did not become active within readiness budget; reads=" +
    std::to_string(attempts));
}
}  // namespace panda_manipulation_cpp
