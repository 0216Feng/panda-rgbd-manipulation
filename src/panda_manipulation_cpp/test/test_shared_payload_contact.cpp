#include <gtest/gtest.h>
#include "panda_manipulation_cpp/shared_payload_contact.hpp"

namespace
{
moveit_msgs::msg::PlanningScene scene(const std::string & phase)
{
  moveit_msgs::msg::PlanningScene result;
  const auto flags = panda_manipulation_cpp::payload_phase_flags(phase);
  moveit_msgs::msg::CollisionObject box;
  box.id = "target_cube";
  box.header.frame_id = flags[0] ? "panda_hand" : "world";
  box.pose.orientation.w = 1;
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.BOX;
  shape.dimensions = {0.05, 0.05, 0.08};
  box.primitives = {shape};
  box.primitive_poses = {pose};
  if (flags[0]) {
    moveit_msgs::msg::AttachedCollisionObject body;
    body.link_name = "panda_hand";
    body.object = box;
    result.robot_state.attached_collision_objects = {body};
  } else {result.world.collision_objects = {box};}
  collision_detection::AllowedCollisionMatrix acm;
  acm.setEntry("target_cube", "panda_leftfinger", flags[1]);
  acm.setEntry("target_cube", "panda_rightfinger", flags[1]);
  acm.setEntry("target_cube", "table", flags[2]);
  acm.getMessage(result.allowed_collision_matrix);
  return result;
}
class SharedPayloadContact : public testing::TestWithParam<std::string> {};
}

TEST_P(SharedPayloadContact, AcceptsMinimalExplicitPermissions)
{
  EXPECT_TRUE(panda_manipulation_cpp::payload_phase_errors(scene(GetParam()), GetParam()).empty());
}
TEST_P(SharedPayloadContact, RejectsMissingOwner)
{
  auto value = scene(GetParam());
  value.world.collision_objects.clear();
  value.robot_state.attached_collision_objects.clear();
  EXPECT_FALSE(panda_manipulation_cpp::payload_phase_errors(value, GetParam()).empty());
}
TEST_P(SharedPayloadContact, RejectsPalmPermission)
{
  auto value = scene(GetParam());
  collision_detection::AllowedCollisionMatrix acm(value.allowed_collision_matrix);
  acm.setEntry("target_cube", "panda_hand", true);
  acm.getMessage(value.allowed_collision_matrix);
  EXPECT_FALSE(panda_manipulation_cpp::payload_phase_errors(value, GetParam()).empty());
}
TEST_P(SharedPayloadContact, RejectsImplicitOrOverbroadPermission)
{
  auto value = scene(GetParam());
  if (!value.robot_state.attached_collision_objects.empty()) {
    value.robot_state.attached_collision_objects.front().touch_links = {"panda_hand"};
  } else {
    value.allowed_collision_matrix.default_entry_names = {"obstacle_block"};
    value.allowed_collision_matrix.default_entry_values = {true};
  }
  EXPECT_FALSE(panda_manipulation_cpp::payload_phase_errors(value, GetParam()).empty());
}
TEST(SharedPayloadContactStages, AllSixModifiersHaveFixedPhases)
{
  std::string phase = "READY_WORLD";
  for (const auto & entry : std::vector<std::pair<std::string, std::string>>{
      {"allow finger contact", "APPROACH_WORLD"}, {"attach payload", "ATTACHED_LIFT"},
      {"clear support contact", "ATTACHED_TRANSFER"}, {"allow place support contact", "ATTACHED_DESCENT"},
      {"detach payload", "RELEASED_CLEARANCE"}, {"clear finger contact", "FINISHED_WORLD"}})
  {
    phase = panda_manipulation_cpp::payload_phase_after(entry.first, phase);
    EXPECT_EQ(phase, entry.second);
    EXPECT_EQ(panda_manipulation_cpp::payload_phase_after("ordinary motion", phase), phase);
  }
  EXPECT_THROW(panda_manipulation_cpp::payload_phase_flags("unknown"), std::runtime_error);
}
INSTANTIATE_TEST_SUITE_P(SevenPhases, SharedPayloadContact, testing::Values(
    "READY_WORLD", "APPROACH_WORLD", "ATTACHED_LIFT", "ATTACHED_TRANSFER", "ATTACHED_DESCENT",
    "RELEASED_CLEARANCE", "FINISHED_WORLD"));
