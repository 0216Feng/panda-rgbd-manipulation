#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace panda_manipulation_cpp
{
using ControllerGoalUuid = std::array<std::uint8_t, 16>;
constexpr double cancel_ack_wait_s = 5.0;
constexpr double cancel_terminal_wait_s = 5.0;

struct ControllerCancellation
{
  ControllerGoalUuid goal_uuid{};
  std::optional<int> ack_return_code;
  std::vector<ControllerGoalUuid> ack_goal_uuids;
  std::optional<ControllerGoalUuid> terminal_goal_uuid;
  std::optional<int> terminal_status;
  std::optional<int> terminal_error_code;
  std::optional<double> ack_elapsed_s;
  std::optional<double> terminal_elapsed_s;
  std::vector<std::string> transport_errors;

  bool acknowledged() const
  {
    return ack_return_code == 0 && ack_goal_uuids == std::vector<ControllerGoalUuid>{goal_uuid} &&
           valid_elapsed(ack_elapsed_s, cancel_ack_wait_s);
  }

  bool terminal_confirmed() const
  {
    return terminal_status == 5 && terminal_goal_uuid == goal_uuid && terminal_error_code.has_value() &&
           valid_elapsed(terminal_elapsed_s, cancel_terminal_wait_s);
  }

  std::vector<std::string> errors() const
  {
    std::vector<std::string> output;
    if (!acknowledged()) {output.push_back("owned-goal cancellation acknowledgement missing");}
    if (!terminal_confirmed()) {output.push_back("owned goal did not reach canceled terminal status within budget");}
    if (!transport_errors.empty()) {output.push_back("cancellation transport or deadline error");}
    return output;
  }

  bool verified() const {return errors().empty();}

private:
  static bool valid_elapsed(const std::optional<double> & value, double limit)
  {
    return value && std::isfinite(*value) && *value >= 0.0 && *value <= limit;
  }
};

// Runs on the task thread, never an executor callback. Observe both futures so a
// terminal preceding its acknowledgement does not acquire a fresh time budget.
template<class Client, class Handle, class ResultFuture, class ErrorCode>
ControllerCancellation observe_owned_controller_cancellation(
  const Client & client, const Handle & handle, ResultFuture result_future, ErrorCode error_code)
{
  using Clock = std::chrono::steady_clock;
  ControllerCancellation report;
  report.goal_uuid = handle->get_goal_id();
  const auto started = Clock::now();
  const auto elapsed = [&started]() {return std::chrono::duration<double>(Clock::now() - started).count();};
  using CancelFuture = decltype(client->async_cancel_goal(handle));
  std::optional<CancelFuture> canceled;
  std::optional<double> ack_at;
  std::optional<double> terminal_at;
  bool ack_finished = false;
  bool terminal_finished = false;
  try {
    canceled = client->async_cancel_goal(handle);
  } catch (const std::exception & error) {
    report.transport_errors.push_back(std::string("cancel request: ") + error.what());
    ack_at = elapsed();
    ack_finished = true;
  }
  if (canceled && !canceled->valid()) {
    report.transport_errors.push_back("invalid cancellation acknowledgement future");
    ack_at = elapsed();
    ack_finished = true;
  }
  if (!result_future.valid()) {
    report.transport_errors.push_back("invalid canceled terminal future");
    terminal_at = elapsed();
    terminal_finished = true;
  }
  while (true) {
    const double now = elapsed();
    if (!ack_finished && canceled->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      ack_at = now;
      report.ack_elapsed_s = now;
      ack_finished = true;
      try {
        const auto response = canceled->get();
        if (!response) {throw std::runtime_error("null cancellation response");}
        report.ack_return_code = response->return_code;
        for (const auto & goal : response->goals_canceling) {report.ack_goal_uuids.push_back(goal.goal_id.uuid);}
      } catch (const std::exception & error) {
        report.transport_errors.push_back(std::string("cancel acknowledgement: ") + error.what());
      }
    }
    if (!terminal_finished && result_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      terminal_at = now;
      terminal_finished = true;
      try {
        const auto result = result_future.get();
        report.terminal_goal_uuid = result.goal_id;
        report.terminal_status = static_cast<int>(result.code);
        if (!result.result) {throw std::runtime_error("null canceled terminal payload");}
        report.terminal_error_code = error_code(*result.result);
      } catch (const std::exception & error) {
        report.transport_errors.push_back(std::string("canceled terminal: ") + error.what());
      }
    }
    if (!ack_finished && now >= cancel_ack_wait_s) {
      ack_at = cancel_ack_wait_s;
      ack_finished = true;
      report.transport_errors.push_back("cancel acknowledgement timed out");
    }
    if (ack_at) {
      const double anchor = std::min(*ack_at, cancel_ack_wait_s);
      if (!terminal_finished && now - anchor >= cancel_terminal_wait_s) {
        terminal_at = now;
        terminal_finished = true;
        report.transport_errors.push_back("canceled terminal timed out");
      }
      if (terminal_at) {
        report.terminal_elapsed_s = std::max(0.0, *terminal_at - anchor);
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return report;
}
}  // namespace panda_manipulation_cpp
