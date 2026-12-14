#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace panda_manipulation_cpp
{
inline const char * shared_hand_execution_spec_json()
{
  return R"({"policy":"shared_hand_execution_v1","start_time_s":0.1,"end_time_s":2.1,"snapshot_wait_s":10.0,"goal_time_tolerance_s":4.0,"result_wall_timeout_s":15.0,"endpoint_wait_s":5.0,"maximum_feedback_age_s":0.5,"endpoint_tolerance_m":0.004,"path_position_tolerance_m":0.04,"stopped_velocity_tolerance_m_s":0.02,"audit_step_m":0.001,"audit_wall_timeout_s":5.0,"action_failure_promoted":false,"hand_goal_retries":0,"collision_policy_modified":false})";
}

inline control_msgs::action::FollowJointTrajectory::Goal shared_hand_execution_goal(
  const std::vector<double> & measured_fingers, double target)
{
  if (measured_fingers.size() != 2 || (target != 0.035 && target != 0.024) ||
    std::any_of(measured_fingers.begin(), measured_fingers.end(), [](double value) {
      return !std::isfinite(value) || value < 0.0 || value > 0.040001;
    }))
  {
    throw std::runtime_error("shared hand command has invalid measured start or target");
  }
  control_msgs::action::FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = {"panda_finger_joint1", "panda_finger_joint2"};
  trajectory_msgs::msg::JointTrajectoryPoint start, end;
  start.positions = measured_fingers;
  start.time_from_start.nanosec = 100000000U;
  end.positions = {target, target};
  end.time_from_start.sec = 2;
  end.time_from_start.nanosec = 100000000U;
  goal.trajectory.points = {start, end};
  goal.goal_time_tolerance.sec = 4;
  for (const auto & name : goal.trajectory.joint_names) {
    control_msgs::msg::JointTolerance path, endpoint;
    path.name = endpoint.name = name;
    path.position = 0.04;
    endpoint.position = 0.004;
    endpoint.velocity = 0.02;
    goal.path_tolerance.push_back(path);
    goal.goal_tolerance.push_back(endpoint);
  }
  return goal;
}

inline std::vector<std::vector<double>> shared_hand_audit_samples(
  const std::vector<double> & measured, double target)
{
  if (measured.size() != 9 || std::any_of(measured.begin(), measured.end(), [](double value) {
      return !std::isfinite(value);
    }))
  {
    throw std::runtime_error("shared hand audit requires nine measured joints");
  }
  shared_hand_execution_goal({measured[7], measured[8]}, target);
  const auto intervals = static_cast<std::size_t>(std::max(1.0,
    std::ceil(std::max(std::abs(target - measured[7]), std::abs(target - measured[8])) / 0.001)));
  std::vector<std::vector<double>> samples;
  for (std::size_t index = 0; index <= intervals; ++index) {
    auto positions = measured;
    for (std::size_t finger = 7; finger < 9; ++finger) {
      positions[finger] += (target - measured[finger]) * index / intervals;
    }
    samples.push_back(std::move(positions));
  }
  return samples;
}

inline void validate_shared_hand_goals(const std::vector<double> & values)
{
  if (values != std::vector<double>{0.035, 0.024, 0.035}) {
    throw std::runtime_error("shared hand goals differ from 0.035/0.024/0.035 m");
  }
}

inline std::vector<double> bounded_rest_velocity(const std::vector<double> & raw)
{
  if (raw.size() != 7 || std::any_of(raw.begin(), raw.end(), [](double value) {
      return !std::isfinite(value) || std::abs(value) > 1e-8;
    }))
  {
    throw std::runtime_error("TOTG endpoint velocity exceeds the 1e-8 rad/s numeric correction limit");
  }
  return std::vector<double>(7, 0.0);
}

inline const char * detected_center_rejection(const geometry_msgs::msg::PoseStamped & input, double now_s)
{
  const auto & p = input.pose.position;
  const auto & q = input.pose.orientation;
  const double stamp = input.header.stamp.sec + input.header.stamp.nanosec * 1e-9;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (input.header.frame_id != "panda_link0") {return "frame";}
  if (!std::isfinite(now_s) || now_s <= 0.0) {return "receiver_clock";}
  if (stamp <= 0.0 || input.header.stamp.sec < 0 || input.header.stamp.nanosec >= 1000000000U) {
    return "header_stamp";
  }
  if (now_s < stamp) {return "header_future";}
  if (now_s - stamp > 0.5) {return "header_stale";}
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.01) {return "orientation";}
  if (
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    p.x < 0.35 || p.x > 0.65 || std::abs(p.y) > 0.3 || p.z < 0.03 || p.z > 0.05)
  {
    return "workspace";
  }
  return nullptr;
}

inline void validate_detected_center(const geometry_msgs::msg::PoseStamped & input, double now_s)
{
  if (detected_center_rejection(input, now_s)) {
    throw std::runtime_error("detected center is stale, malformed, or outside the known upright-box workspace");
  }
}

inline trajectory_msgs::msg::JointTrajectory physical_finger_trajectory(
  const trajectory_msgs::msg::JointTrajectory & source)
{
  if (source.joint_names != std::vector<std::string>{"panda_finger_joint1"} &&
    source.joint_names != std::vector<std::string>{"panda_finger_joint1", "panda_finger_joint2"})
  {
    throw std::runtime_error("unexpected MTC hand joint set");
  }
  if (source.points.size() < 2) {throw std::runtime_error("hand trajectory is incomplete");}
  auto result = source;
  const double duration = source.points.back().time_from_start.sec +
    source.points.back().time_from_start.nanosec * 1e-9;
  if (!std::isfinite(duration) || duration <= 0.0 || duration > 10.0) {
    throw std::runtime_error("hand trajectory duration is invalid");
  }
  const double scale = std::max(1.0, 2.0 / duration);
  double previous = -1.0;
  for (auto & point : result.points) {
    const double time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9;
    if (point.time_from_start.sec < 0 || point.time_from_start.nanosec >= 1000000000U ||
      time <= previous || point.positions.size() != source.joint_names.size())
    {
      throw std::runtime_error("hand trajectory timing or positions are invalid");
    }
    previous = time;
    for (const double position : point.positions) {
      if (!std::isfinite(position) || position < 0.0 || position > 0.04) {
        throw std::runtime_error("hand trajectory violates physical bounds");
      }
    }
    if (point.positions.size() == 2 && std::abs(point.positions[0] - point.positions[1]) > 1e-8) {
      throw std::runtime_error("hand trajectory is asymmetric");
    }
    if (point.positions.size() == 1) {point.positions.push_back(point.positions[0]);}
    for (auto * values : {&point.velocities, &point.accelerations, &point.effort}) {
      if (!values->empty()) {
        if (values->size() != source.joint_names.size() ||
          std::any_of(values->begin(), values->end(), [](double value) {return !std::isfinite(value);}))
        {
          throw std::runtime_error("hand trajectory derivative or effort array is invalid");
        }
        if (values->size() == 1) {values->push_back((*values)[0]);}
        if (std::abs((*values)[0] - (*values)[1]) > 1e-8) {
          throw std::runtime_error("hand trajectory derivatives are asymmetric");
        }
      }
    }
    for (double & value : point.velocities) {value /= scale;}
    for (double & value : point.accelerations) {value /= scale * scale;}
    for (double value : point.velocities) {
      if (std::abs(value) > 0.04) {throw std::runtime_error("hand velocity limit exceeded");}
    }
    for (double value : point.accelerations) {
      if (std::abs(value) > 0.2) {throw std::runtime_error("hand acceleration limit exceeded");}
    }
    if (!point.effort.empty()) {throw std::runtime_error("MTC must not bypass the bounded physical effort PID");}
    // Match the existing physical hand client: leave one controller cycle window
    // before sampling the first point instead of placing it at trajectory time zero.
    const auto nanoseconds = static_cast<int64_t>(std::llround((time * scale + 0.1) * 1e9));
    point.time_from_start.sec = static_cast<int32_t>(nanoseconds / 1000000000);
    point.time_from_start.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000);
  }
  result.joint_names = {"panda_finger_joint1", "panda_finger_joint2"};
  result.header.stamp = builtin_interfaces::msg::Time();
  return result;
}

inline moveit_msgs::msg::PlanningScene controller_scene_diff(
  moveit_msgs::msg::PlanningScene scene, bool previously_attached = false)
{
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  scene.robot_state.joint_state = sensor_msgs::msg::JointState();
  scene.robot_state.multi_dof_joint_state = sensor_msgs::msg::MultiDOFJointState();
  const bool attached = std::any_of(scene.robot_state.attached_collision_objects.begin(),
    scene.robot_state.attached_collision_objects.end(), [](const auto & object) {
      return object.object.id == "target_cube" && object.object.operation == moveit_msgs::msg::CollisionObject::ADD;
    });
  if (!attached && previously_attached) {
    moveit_msgs::msg::AttachedCollisionObject remove;
    remove.object.id = "target_cube";
    remove.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    scene.robot_state.attached_collision_objects.push_back(remove);
  }
  return scene;
}
}  // namespace panda_manipulation_cpp
