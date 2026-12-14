#pragma once

#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit/collision_detection/collision_matrix.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace panda_manipulation_cpp
{
// Deliberately excludes robot joint feedback and unrelated world geometry.
inline moveit_msgs::msg::PlanningScene execution_scene_scope(moveit_msgs::msg::PlanningScene scene)
{
  scene.robot_state.joint_state = sensor_msgs::msg::JointState();
  scene.robot_state.multi_dof_joint_state = sensor_msgs::msg::MultiDOFJointState();
  auto & objects = scene.world.collision_objects;
  objects.erase(std::remove_if(objects.begin(), objects.end(), [](const auto & object) {
    return object.id != "target_cube";
  }), objects.end());
  scene.world.octomap = octomap_msgs::msg::OctomapWithPose();
  scene.fixed_frame_transforms.clear();
  scene.link_padding.clear();
  scene.link_scale.clear();
  scene.object_colors.clear();
  return scene;
}

inline Eigen::Isometry3d readback_pose(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  Eigen::Quaterniond quaternion(q.w, q.x, q.y, q.z);
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !quaternion.coeffs().allFinite() || std::abs(quaternion.norm() - 1.0) > 1e-4)
  {
    throw std::runtime_error("nonfinite or nonunit payload pose");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = quaternion.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  return result;
}

inline Eigen::Isometry3d readback_box(const moveit_msgs::msg::CollisionObject & object)
{
  if (object.operation != moveit_msgs::msg::CollisionObject::ADD || object.header.frame_id.empty() ||
    object.primitives.size() != 1 || object.primitive_poses.size() != 1 ||
    !object.meshes.empty() || !object.mesh_poses.empty() || !object.planes.empty() ||
    !object.plane_poses.empty() || !object.subframe_names.empty() || !object.subframe_poses.empty())
  {
    throw std::runtime_error("payload is not one complete ADD box");
  }
  const auto & shape = object.primitives.front();
  const std::vector<double> dimensions{0.05, 0.05, 0.08};
  if (shape.type != shape_msgs::msg::SolidPrimitive::BOX || shape.dimensions.size() != 3) {
    throw std::runtime_error("unexpected payload shape");
  }
  for (std::size_t index = 0; index < dimensions.size(); ++index) {
    if (!std::isfinite(shape.dimensions[index]) || std::abs(shape.dimensions[index] - dimensions[index]) > 1e-9) {
      throw std::runtime_error("payload dimensions differ from known box");
    }
  }
  const Eigen::Isometry3d result = readback_pose(object.pose) * readback_pose(object.primitive_poses.front());
  if (!result.matrix().allFinite()) {throw std::runtime_error("nonfinite composed payload pose");}
  return result;
}

struct ReadbackOwnership
{
  const moveit_msgs::msg::CollisionObject * object;
  const moveit_msgs::msg::AttachedCollisionObject * attachment;
};

inline ReadbackOwnership readback_ownership(const moveit_msgs::msg::PlanningScene & scene)
{
  const moveit_msgs::msg::CollisionObject * world = nullptr;
  for (const auto & object : scene.world.collision_objects) {
    if (object.id != "target_cube") {continue;}
    if (world) {throw std::runtime_error("duplicate world payload");}
    world = &object;
  }
  const auto & attached = scene.robot_state.attached_collision_objects;
  if (attached.size() > 1 || (!attached.empty() && attached.front().object.id != "target_cube")) {
    throw std::runtime_error("foreign or duplicate attached ownership");
  }
  const auto * attachment = attached.empty() ? nullptr : &attached.front();
  if (static_cast<bool>(world) == static_cast<bool>(attachment)) {
    throw std::runtime_error("payload must have exactly one world or attached owner");
  }
  if (attachment) {
    const auto & links = attachment->touch_links;
    const std::set<std::string> unique(links.begin(), links.end());
    if (attachment->link_name != "panda_hand" || attachment->object.header.frame_id != "panda_hand" ||
      unique.size() != links.size() || unique.count("") != 0)
    {
      throw std::runtime_error("malformed payload attachment");
    }
  }
  return {attachment ? &attachment->object : world, attachment};
}

struct ReadbackAcm
{
  moveit_msgs::msg::AllowedCollisionMatrix message;
  std::map<std::string, std::map<std::string, bool>> entries;
  std::map<std::string, bool> defaults;
  bool operator==(const ReadbackAcm & other) const
  {
    if (defaults != other.defaults) {return false;}
    std::set<std::string> names;
    for (const auto * matrix : {this, &other}) {
      for (const auto & row : matrix->entries) {names.insert(row.first);}
      for (const auto & value : matrix->defaults) {names.insert(value.first);}
    }
    const collision_detection::AllowedCollisionMatrix first(message), second(other.message);
    for (const auto & a : names) {
      for (const auto & b : names) {
        collision_detection::AllowedCollision::Type x = collision_detection::AllowedCollision::NEVER;
        collision_detection::AllowedCollision::Type y = collision_detection::AllowedCollision::NEVER;
        first.getAllowedCollision(a, b, x);
        second.getAllowedCollision(a, b, y);
        if (x != y) {return false;}
        // MoveIt's message constructor ignores diagonals. Preserve them separately
        // so malformed extra diagonal permissions are not silently accepted.
        if (a == b) {
          const auto row = entries.find(a), other_row = other.entries.find(a);
          const bool diagonal = row != entries.end() && row->second.at(a);
          const bool other_diagonal = other_row != other.entries.end() && other_row->second.at(a);
          if (diagonal != other_diagonal) {return false;}
        }
      }
    }
    return true;
  }
};

inline ReadbackAcm readback_acm(const moveit_msgs::msg::AllowedCollisionMatrix & matrix)
{
  const auto size = matrix.entry_names.size();
  const std::set<std::string> names(matrix.entry_names.begin(), matrix.entry_names.end());
  if (size == 0 || size > 128 || names.size() != size || names.count("") || matrix.entry_values.size() != size ||
    matrix.default_entry_names.size() != matrix.default_entry_values.size() || matrix.default_entry_names.size() > 128)
  {
    throw std::runtime_error("malformed or missing ACM");
  }
  for (const auto & row : matrix.entry_values) {
    if (row.enabled.size() != size) {throw std::runtime_error("ragged ACM");}
  }
  ReadbackAcm result;
  result.message = matrix;
  for (std::size_t row = 0; row < size; ++row) {
    for (std::size_t col = 0; col < size; ++col) {
      if (matrix.entry_values[row].enabled[col] != matrix.entry_values[col].enabled[row]) {
        throw std::runtime_error("asymmetric ACM");
      }
      result.entries[matrix.entry_names[row]][matrix.entry_names[col]] = matrix.entry_values[row].enabled[col];
    }
  }
  for (std::size_t index = 0; index < matrix.default_entry_names.size(); ++index) {
    const auto & name = matrix.default_entry_names[index];
    if (name.empty() || !result.defaults.emplace(name, matrix.default_entry_values[index]).second) {
      throw std::runtime_error("duplicate or empty ACM default name");
    }
  }
  return result;
}

inline std::vector<std::string> execution_scene_errors(
  const moveit_msgs::msg::PlanningScene & expected, const moveit_msgs::msg::PlanningScene & observed)
{
  std::vector<std::string> errors;
  try {
    const auto first = readback_ownership(expected);
    const auto second = readback_ownership(observed);
    if (static_cast<bool>(first.attachment) != static_cast<bool>(second.attachment)) {
      errors.push_back("payload ownership differs");
    }
    if (first.object->header.frame_id != second.object->header.frame_id) {errors.push_back("payload frame differs");}
    const auto first_pose = readback_box(*first.object);
    const auto second_pose = readback_box(*second.object);
    if ((first_pose.translation() - second_pose.translation()).norm() > 1e-6) {errors.push_back("payload position differs");}
    if (Eigen::AngleAxisd(first_pose.linear().transpose() * second_pose.linear()).angle() > 1e-5) {
      errors.push_back("payload orientation differs");
    }
    if (first.attachment && second.attachment) {
      const auto & a = first.attachment->touch_links;
      const auto & b = second.attachment->touch_links;
      if (std::set<std::string>(a.begin(), a.end()) != std::set<std::string>(b.begin(), b.end())) {
        errors.push_back("payload touch links differ");
      }
    }
  } catch (const std::exception & error) {errors.push_back(error.what());}
  try {
    if (!(readback_acm(expected.allowed_collision_matrix) == readback_acm(observed.allowed_collision_matrix))) {
      errors.push_back("ACM entries or defaults differ");
    }
  } catch (const std::exception & error) {errors.push_back(error.what());}
  return errors;
}
}  // namespace panda_manipulation_cpp
