#pragma once
#include <moveit/planning_scene/planning_scene.hpp>
#include <chrono>
#include <stdexcept>

namespace panda_manipulation_cpp {
// Mutates only a private RobotState. Success is endpoint evidence, never path evidence.
struct ReachablePrePlace {
  std::string contact;
  unsigned corrections = 0;
};
struct PrePlaceSeedRefused : std::runtime_error {using std::runtime_error::runtime_error;};
ReachablePrePlace reachable_pre_place(const planning_scene::PlanningScene & scene,
  moveit::core::RobotState & state, const Eigen::Isometry3d & goal,
  std::chrono::steady_clock::time_point deadline);
}
