#pragma once
#include "panda_manipulation_cpp/execution_scene_readback.hpp"
#include <array>

namespace panda_manipulation_cpp
{
inline std::array<bool, 3> payload_phase_flags(const std::string & phase)
{
  if (phase == "READY_WORLD" || phase == "FINISHED_WORLD") {return {false, false, false};}
  if (phase == "APPROACH_WORLD") {return {false, true, false};}
  if (phase == "ATTACHED_LIFT" || phase == "ATTACHED_DESCENT") {return {true, true, true};}
  if (phase == "ATTACHED_TRANSFER") {return {true, true, false};}
  if (phase == "RELEASED_CLEARANCE") {return {false, true, true};}
  throw std::runtime_error("unknown payload contact phase");
}

inline std::string payload_phase_after(const std::string & stage, const std::string & previous)
{
  const std::map<std::string, std::string> phases{
    {"allow finger contact", "APPROACH_WORLD"}, {"attach payload", "ATTACHED_LIFT"},
    {"clear support contact", "ATTACHED_TRANSFER"}, {"allow place support contact", "ATTACHED_DESCENT"},
    {"detach payload", "RELEASED_CLEARANCE"}, {"clear finger contact", "FINISHED_WORLD"}};
  const auto next = phases.find(stage);
  return next == phases.end() ? previous : next->second;
}

inline std::vector<std::string> payload_phase_errors(const moveit_msgs::msg::PlanningScene & scene,
  const std::string & phase)
{
  std::vector<std::string> errors;
  try {
    const auto flags = payload_phase_flags(phase);
    const auto owner = readback_ownership(scene);
    readback_box(*owner.object);
    if (static_cast<bool>(owner.attachment) != flags[0] ||
      (!owner.attachment && owner.object->header.frame_id != "world" && owner.object->header.frame_id != "panda_link0"))
    {
      errors.push_back("phase payload owner or frame differs");
    }
    if (owner.attachment && !owner.attachment->touch_links.empty()) {
      errors.push_back("implicit touch links are forbidden by shared contact policy");
    }
    const auto raw = readback_acm(scene.allowed_collision_matrix);
    const auto default_target = raw.defaults.find("target_cube");
    if (default_target != raw.defaults.end() && default_target->second) {
      errors.push_back("positive payload default is forbidden");
    }
    std::set<std::string> names{"target_cube", "table", "panda_leftfinger", "panda_rightfinger"};
    for (const auto & row : raw.entries) {names.insert(row.first);}
    for (const auto & value : raw.defaults) {names.insert(value.first);}
    const collision_detection::AllowedCollisionMatrix acm(raw.message);
    for (const auto & name : names) {
      collision_detection::AllowedCollision::Type actual = collision_detection::AllowedCollision::NEVER;
      acm.getAllowedCollision("target_cube", name, actual);
      const bool expected = (name == "panda_leftfinger" || name == "panda_rightfinger") ? flags[1] :
        name == "table" ? flags[2] : false;
      const auto row = raw.entries.find("target_cube");
      const bool diagonal = name == "target_cube" && row != raw.entries.end() && row->second.at(name);
      if (actual != (expected ? collision_detection::AllowedCollision::ALWAYS : collision_detection::AllowedCollision::NEVER)
        || diagonal) {errors.push_back("phase payload contact differs: " + name);}
    }
  } catch (const std::exception & error) {errors.push_back(error.what());}
  return errors;
}
}  // namespace panda_manipulation_cpp
