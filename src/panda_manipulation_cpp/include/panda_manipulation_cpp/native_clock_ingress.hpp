#pragma once

#include "panda_manipulation_cpp/native_clock_reenrollment.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <mutex>

namespace panda_manipulation_cpp
{
inline std::int64_t native_clock_steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

class NativeClockIngress
{
  using Clock = rosgraph_msgs::msg::Clock;
  using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;

public:
  explicit NativeClockIngress(rclcpp::Node & node)
  {
    const auto clock = node.get_clock();
    evidence_.native_positive_seen = clock->ros_time_is_active() && clock->now().nanoseconds() > 0;
    evidence_.intact = true;
    subscription_ = node.create_subscription<Clock>(
      "/clock", rclcpp::ClockQoS(), [this, clock](Clock::ConstSharedPtr sample, const rclcpp::MessageInfo & info) {
        const auto received = native_clock_steady_ns();
        const bool native_positive = clock->ros_time_is_active() && clock->now().nanoseconds() > 0;
        const auto & stamp = sample->clock;
        Gid writer{};
        std::copy_n(info.get_rmw_message_info().publisher_gid.data, writer.size(), writer.begin());
        std::lock_guard<std::mutex> lock(mutex_);
        evidence_.native_positive_seen |= native_positive;
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000 || std::all_of(writer.begin(), writer.end(),
              [](auto value) {return value == 0;}))
        {
          evidence_.intact = false;
          return;
        }
        const auto ns = static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
        if (!evidence_.samples && ns == 0) {return;}
        if (!evidence_.samples) {
          evidence_.first_stamp_ns = ns;
          evidence_.first_receipt_ns = received;
          writer_ = writer;
        } else if (writer != writer_ || ns < evidence_.last_stamp_ns || received < evidence_.last_receipt_ns) {
          evidence_.intact = false;
        }
        evidence_.last_stamp_ns = ns;
        evidence_.last_receipt_ns = received;
        ++evidence_.samples;
      });
  }

  bool try_reenroll(rclcpp::Node & node, NativeClockReenrollment & recovery, bool before_dispatch)
  {
    const auto now = native_clock_steady_ns();
    if (!before_dispatch || !recovery.may_reenroll(now) ||
      !node.get_clock()->ros_time_is_active() || node.now().nanoseconds() != 0)
    {
      return false;
    }
    NativeRawClockEvidence snapshot;
    Gid gid{};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshot = evidence_;
      gid = writer_;
    }
    if (!snapshot.progressing_at(now)) {return false;}
    if (now < next_graph_observation_ns_) {return false;}
    next_graph_observation_ns_ = now + 100'000'000;
    const auto compatible_override = [&node](const char * name, const char * expected) {
        const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
        const auto it = overrides.find(name);
        return it == overrides.end() || (it->second.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
               it->second.get<rclcpp::ParameterType::PARAMETER_STRING>() == expected);
      };
    if (!compatible_override("qos_overrides./clock.subscription.reliability", "best_effort") ||
        !compatible_override("qos_overrides./clock.subscription.durability", "volatile"))
    {
      return false;
    }
    const auto endpoints = node.get_publishers_info_by_topic("/clock");
    if (endpoints.size() != 1 || subscription_->get_publisher_count() != 1 ||
      std::string(subscription_->get_topic_name()) != "/clock")
    {
      return false;
    }
    const auto & endpoint = endpoints.front();
    const auto qos = endpoint.qos_profile().get_rmw_qos_profile();
    const bool authority = endpoint.node_name() == "gazebo_bridge" && endpoint.node_namespace() == "/" &&
      endpoint.topic_type() == "rosgraph_msgs/msg/Clock" && endpoint.endpoint_gid() == gid &&
      qos.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT &&
      qos.durability == RMW_QOS_POLICY_DURABILITY_VOLATILE;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (writer_ != gid) {return false;}
      snapshot = evidence_;
    }
    return recovery.request(native_clock_steady_ns(), node.now().nanoseconds(), snapshot,
                            authority, true, before_dispatch);
  }

private:
  std::mutex mutex_;
  NativeRawClockEvidence evidence_;
  Gid writer_{};
  std::int64_t next_graph_observation_ns_{0};
  rclcpp::Subscription<Clock>::SharedPtr subscription_;
};
}  // namespace panda_manipulation_cpp
