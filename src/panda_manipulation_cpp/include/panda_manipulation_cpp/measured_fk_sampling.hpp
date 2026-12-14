#pragma once
#include "panda_manipulation_cpp/payload_calibration.hpp"
#include <moveit_msgs/srv/get_position_fk.hpp>

namespace panda_manipulation_cpp
{
inline constexpr const char * calibration_sampling_policy = "shared_measured_fk_sampling_v2";

inline moveit_msgs::srv::GetPositionFK::Request measured_fk_request(
  const RecoveryHandFeedback & feedback, const std_msgs::msg::Header & original)
{
  calibration_hand_feedback(feedback);
  recovery_require(original.stamp.sec >= 0 && original.stamp.nanosec < 1000000000U &&
    (original.stamp.sec > 0 || original.stamp.nanosec > 0), "FK original joint stamp missing");
  moveit_msgs::srv::GetPositionFK::Request request;
  request.header = original;request.header.frame_id = "world";
  request.fk_link_names = {"panda_hand","panda_link0"};request.robot_state.is_diff = false;
  request.robot_state.joint_state.header = original;
  request.robot_state.joint_state.name = feedback.joint_names;
  request.robot_state.joint_state.position = feedback.positions;
  request.robot_state.joint_state.velocity = feedback.velocities;
  return request;
}

struct MeasuredFkResponse
{
  Eigen::Isometry3d hand_in_base,base_in_model;
};

inline MeasuredFkResponse measured_fk_response(const moveit_msgs::srv::GetPositionFK::Response & response)
{
  recovery_require(response.error_code.val == 1 && response.fk_link_names == std::vector<std::string>{"panda_hand","panda_link0"}
    && response.pose_stamped.size() == 2, "FK service did not return successful hand/base poses");
  for (const auto & pose : response.pose_stamped) {
    recovery_require(pose.header.frame_id == "world", "FK response not in admitted world model frame");
    recovery_require(pose.header.stamp.sec >= 0 && pose.header.stamp.nanosec < 1000000000U,
      "FK response original header stamp malformed");
    readback_pose(pose.pose);
  }
  const auto hand=readback_pose(response.pose_stamped[0].pose),base=readback_pose(response.pose_stamped[1].pose);
  return {base.inverse()*hand,base};
}
}
