#pragma once

#include "panda_manipulation_cpp/shared_payload_contact.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>

namespace panda_manipulation_cpp
{
inline constexpr uint32_t prediction_source_components()
{
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  return Components::SCENE_SETTINGS | Components::ROBOT_STATE |
         Components::ROBOT_STATE_ATTACHED_OBJECTS | Components::WORLD_OBJECT_NAMES |
         Components::WORLD_OBJECT_GEOMETRY | Components::OCTOMAP | Components::TRANSFORMS |
         Components::ALLOWED_COLLISION_MATRIX | Components::LINK_PADDING_AND_SCALING |
         Components::OBJECT_COLORS;
}

inline bool prediction_time_parameterize(robot_trajectory::RobotTrajectory & trajectory,
  double velocity, double acceleration)
{
  if (!std::isfinite(velocity) || velocity <= 0 || velocity > 1 ||
    !std::isfinite(acceleration) || acceleration <= 0 || acceleration > 1) {return false;}
  // Jazzy TOTG requires a positive path tolerance. Its output is rechecked below.
  trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.001);
  return timing.computeTimeStamps(trajectory, velocity, acceleration);
}

inline void prediction_joint_values(const moveit_msgs::msg::RobotState & state)
{
  std::set<std::string> required{"panda_finger_joint1", "panda_finger_joint2"};
  for (int index = 1; index <= 7; ++index) {required.insert("panda_joint" + std::to_string(index));}
  const auto & joints = state.joint_state;
  if (joints.name.size() != required.size() || joints.position.size() != required.size() ||
    !state.multi_dof_joint_state.joint_names.empty())
  {throw std::invalid_argument("prediction requires all nine Panda joint positions");}
  for (std::size_t index = 0; index < joints.name.size(); ++index) {
    if (!required.erase(joints.name[index]) || !std::isfinite(joints.position[index])) {
      throw std::invalid_argument("duplicate, unknown or nonfinite prediction joint");
    }
  }
  for (const auto * values : {&joints.velocity, &joints.effort}) {
    if ((!values->empty() && values->size() != joints.name.size()) ||
      !std::all_of(values->begin(), values->end(), [](double value) {return std::isfinite(value);}))
    {throw std::invalid_argument("malformed prediction joint metadata");}
  }
  if (!state.attached_collision_objects.empty()) {
    moveit_msgs::msg::PlanningScene ownership;
    ownership.robot_state = state;
    const auto owner = readback_ownership(ownership);
    readback_box(*owner.object);
    if (!owner.attachment->touch_links.empty()) {
      throw std::invalid_argument("implicit prediction touch links are forbidden");
    }
  }
}

inline planning_scene::PlanningScenePtr prediction_source_scene(
  const moveit::core::RobotModelConstPtr & model, const moveit_msgs::msg::PlanningScene & message)
{
  if (message.is_diff || message.robot_state.is_diff || message.robot_model_name != model->getName()) {
    throw std::invalid_argument("authoritative prediction source requires a full matching robot scene");
  }
  prediction_joint_values(message.robot_state);
  auto source = std::make_shared<planning_scene::PlanningScene>(model);
  if (!source->setPlanningSceneMsg(message) || !source->getCurrentState().satisfiesBounds()) {
    throw std::invalid_argument("authoritative prediction source conversion or bounds failed");
  }
  moveit_msgs::msg::PlanningScene rebuilt;
  source->getPlanningSceneMsg(rebuilt);
  if (!(readback_acm(message.allowed_collision_matrix) == readback_acm(rebuilt.allowed_collision_matrix))) {
    throw std::invalid_argument("authoritative source reconstruction changed effective collision policy");
  }
  return source;
}

inline planning_scene::PlanningScenePtr payload_prediction_scene(
  const planning_scene::PlanningSceneConstPtr & source,
  const moveit_msgs::msg::RobotState & start,
  const moveit_msgs::msg::CollisionObject & payload,
  const std::string & source_phase, const std::string & phase)
{
  prediction_joint_values(start);
  moveit_msgs::msg::PlanningScene before;
  source->getPlanningSceneMsg(before);
  const auto original_errors = payload_phase_errors(before, source_phase);
  if (!original_errors.empty()) {throw std::invalid_argument("source phase: " + original_errors.front());}
  const auto flags = payload_phase_flags(phase);
  if (payload.id != "target_cube" ||
    (flags[0] ? payload.header.frame_id != "panda_hand" :
      payload.header.frame_id != "world" && payload.header.frame_id != "panda_link0"))
  {throw std::invalid_argument("prediction payload id or frame differs");}
  readback_box(payload);
  if (!start.attached_collision_objects.empty()) {
    if (!flags[0] || start.attached_collision_objects.front().object != payload) {
      throw std::invalid_argument("seed attachment differs from prediction payload");
    }
  }

  // Detach from the parent before changing ownership. Nothing below is published.
  auto predicted = source->diff();
  predicted->decoupleParent();
  predicted->getCurrentStateNonConst().clearAttachedBodies();
  predicted->getWorldNonConst()->removeObject("target_cube");
  auto joints_only = start;
  joints_only.attached_collision_objects.clear();
  joints_only.is_diff = true;
  if (!moveit::core::robotStateMsgToRobotState(joints_only, predicted->getCurrentStateNonConst(), false)) {
    throw std::invalid_argument("prediction state conversion failed");
  }
  predicted->getCurrentStateNonConst().update();
  if (!predicted->getCurrentState().satisfiesBounds()) {
    throw std::invalid_argument("prediction seed violates joint bounds");
  }
  if (flags[0]) {
    moveit_msgs::msg::AttachedCollisionObject body;
    body.link_name = "panda_hand";
    body.object = payload;
    if (!predicted->processAttachedCollisionObjectMsg(body)) {
      throw std::invalid_argument("private attachment failed");
    }
  } else if (!predicted->processCollisionObjectMsg(payload)) {
    throw std::invalid_argument("private world payload failed");
  }
  auto & acm = predicted->getAllowedCollisionMatrixNonConst();
  acm.setEntry("target_cube", "panda_leftfinger", flags[1]);
  acm.setEntry("target_cube", "panda_rightfinger", flags[1]);
  acm.setEntry("target_cube", "table", flags[2]);
  moveit_msgs::msg::PlanningScene after;
  predicted->getPlanningSceneMsg(after);
  const auto errors = payload_phase_errors(after, phase);
  if (!errors.empty()) {throw std::invalid_argument("predicted phase: " + errors.front());}
  return predicted;
}
}  // namespace panda_manipulation_cpp
