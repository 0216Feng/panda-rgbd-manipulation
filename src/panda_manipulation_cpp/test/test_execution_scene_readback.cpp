#include <gtest/gtest.h>
#include "panda_manipulation_cpp/execution_scene_readback.hpp"

namespace
{
moveit_msgs::msg::PlanningScene scene(bool attached = false)
{
  moveit_msgs::msg::PlanningScene value;
  moveit_msgs::msg::CollisionObject object;
  object.id = "target_cube";
  object.header.frame_id = attached ? "panda_hand" : "panda_link0";
  object.pose.orientation.w = 1.0;
  geometry_msgs::msg::Pose pose;
  pose.position.z = attached ? 0.1 : 0.04;
  pose.orientation.w = 1.0;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {0.05, 0.05, 0.08};
  object.primitives = {box};
  object.primitive_poses = {pose};
  if (attached) {
    moveit_msgs::msg::AttachedCollisionObject attachment;
    attachment.link_name = "panda_hand";
    attachment.touch_links = {"panda_leftfinger", "panda_rightfinger"};
    attachment.object = object;
    value.robot_state.attached_collision_objects = {attachment};
  } else {value.world.collision_objects = {object};}
  value.allowed_collision_matrix.entry_names = {"target_cube", "table"};
  moveit_msgs::msg::AllowedCollisionEntry row;
  row.enabled = {false, false};
  value.allowed_collision_matrix.entry_values = {row, row};
  return value;
}
bool rejected(const moveit_msgs::msg::PlanningScene & value, bool attached = false)
{
  return !panda_manipulation_cpp::execution_scene_errors(scene(attached), value).empty();
}
}

TEST(ExecutionSceneReadback, AcceptsWorldAndAttachment)
{
  EXPECT_FALSE(rejected(scene()));
  EXPECT_FALSE(rejected(scene(true), true));
}
TEST(ExecutionSceneReadback, AcceptsEquivalentPoseCompositionAndQuaternionSign)
{
  auto value = scene();
  value.world.collision_objects[0].pose.position.z = 0.02;
  value.world.collision_objects[0].primitive_poses[0].position.z = 0.02;
  value.world.collision_objects[0].primitive_poses[0].orientation.w = -1;
  EXPECT_FALSE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsMissingWorld)
{
  auto value = scene(); value.world.collision_objects.clear(); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsDuplicateWorld)
{
  auto value = scene(); value.world.collision_objects.push_back(value.world.collision_objects[0]); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsDualOwnership)
{
  auto value = scene(true); value.world = scene().world; EXPECT_TRUE(rejected(value, true));
}
TEST(ExecutionSceneReadback, RejectsChangedOwner)
{
  EXPECT_TRUE(rejected(scene(true)));
}
TEST(ExecutionSceneReadback, RejectsForeignAttachment)
{
  auto value = scene(true); value.robot_state.attached_collision_objects[0].object.id = "other"; EXPECT_TRUE(rejected(value, true));
}
TEST(ExecutionSceneReadback, RejectsAttachmentFrameAndLink)
{
  auto value = scene(true); value.robot_state.attached_collision_objects[0].link_name = "panda_link8"; EXPECT_TRUE(rejected(value, true));
  value = scene(true); value.robot_state.attached_collision_objects[0].object.header.frame_id = "panda_link8"; EXPECT_TRUE(rejected(value, true));
}
TEST(ExecutionSceneReadback, RejectsDifferentTouchLinks)
{
  auto value = scene(true); value.robot_state.attached_collision_objects[0].touch_links.push_back("panda_hand"); EXPECT_TRUE(rejected(value, true));
}
TEST(ExecutionSceneReadback, RejectsDuplicateTouchLinks)
{
  auto value = scene(true); value.robot_state.attached_collision_objects[0].touch_links.push_back("panda_leftfinger"); EXPECT_TRUE(rejected(value, true));
}
TEST(ExecutionSceneReadback, EmptyTouchLinksAreValidOnlyWhenExpected)
{
  auto expected = scene(true);
  auto observed = expected;
  observed.robot_state.attached_collision_objects[0].touch_links.clear();
  EXPECT_FALSE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
  expected.robot_state.attached_collision_objects[0].touch_links.clear();
  EXPECT_TRUE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
}
TEST(ExecutionSceneReadback, RejectsTranslationAndRotation)
{
  auto value = scene(); value.world.collision_objects[0].pose.position.x = 2e-6; EXPECT_TRUE(rejected(value));
  value = scene(); value.world.collision_objects[0].pose.orientation.z = std::sin(1e-4);
  value.world.collision_objects[0].pose.orientation.w = std::cos(1e-4); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsNonfiniteAndZeroQuaternion)
{
  auto value = scene(); value.world.collision_objects[0].pose.position.x = std::nan(""); EXPECT_TRUE(rejected(value));
  value = scene(); value.world.collision_objects[0].pose.orientation.w = 0; EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsFiniteInputsThatOverflowDuringComposition)
{
  auto value = scene();
  value.world.collision_objects[0].pose.position.x = 1e308;
  value.world.collision_objects[0].primitive_poses[0].position.x = 1e308;
  EXPECT_FALSE(panda_manipulation_cpp::execution_scene_errors(value, value).empty());
}
TEST(ExecutionSceneReadback, RejectsDimensionsAndExtraShape)
{
  auto value = scene(); value.world.collision_objects[0].primitives[0].dimensions[1] = 0.06; EXPECT_TRUE(rejected(value));
  value = scene(); value.world.collision_objects[0].planes.emplace_back(); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsRemovedPayload)
{
  auto value = scene(); value.world.collision_objects[0].operation = 1; EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, AcmOrderingDoesNotMatter)
{
  auto expected = scene();
  expected.allowed_collision_matrix.entry_values[0].enabled[0] = true;
  auto value = expected;
  std::reverse(value.allowed_collision_matrix.entry_names.begin(), value.allowed_collision_matrix.entry_names.end());
  std::reverse(value.allowed_collision_matrix.entry_values.begin(), value.allowed_collision_matrix.entry_values.end());
  for (auto & row : value.allowed_collision_matrix.entry_values) {std::reverse(row.enabled.begin(), row.enabled.end());}
  EXPECT_TRUE(panda_manipulation_cpp::execution_scene_errors(expected, value).empty());
}
TEST(ExecutionSceneReadback, RejectsChangedAcm)
{
  auto value = scene(); value.allowed_collision_matrix.entry_values[0].enabled[1] = true;
  value.allowed_collision_matrix.entry_values[1].enabled[0] = true; EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, AcceptsOnlyEquivalentDroppedFalseRows)
{
  auto expected = scene(), observed = scene();
  observed.allowed_collision_matrix.entry_names = {"target_cube"};
  observed.allowed_collision_matrix.entry_values.resize(1);
  observed.allowed_collision_matrix.entry_values[0].enabled = {false};
  EXPECT_TRUE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
  expected.allowed_collision_matrix.entry_values[0].enabled[1] = true;
  expected.allowed_collision_matrix.entry_values[1].enabled[0] = true;
  EXPECT_FALSE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
}
TEST(ExecutionSceneReadback, DefaultTrueCannotHideMissingExplicitRejection)
{
  auto expected = scene(), observed = scene();
  for (auto * matrix : {&expected.allowed_collision_matrix, &observed.allowed_collision_matrix}) {
    matrix->default_entry_names = {"target_cube"}; matrix->default_entry_values = {true};
  }
  observed.allowed_collision_matrix.entry_names = {"target_cube"};
  observed.allowed_collision_matrix.entry_values.resize(1);
  observed.allowed_collision_matrix.entry_values[0].enabled = {false};
  EXPECT_FALSE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
}
TEST(ExecutionSceneReadback, TwoDefaultsUseMoveItConjunction)
{
  auto expected = scene(), observed = scene();
  for (auto * matrix : {&expected.allowed_collision_matrix, &observed.allowed_collision_matrix}) {
    matrix->default_entry_names = {"target_cube", "table"}; matrix->default_entry_values = {true, false};
  }
  observed.allowed_collision_matrix.entry_names = {"target_cube"};
  observed.allowed_collision_matrix.entry_values.resize(1);
  observed.allowed_collision_matrix.entry_values[0].enabled = {false};
  EXPECT_TRUE(panda_manipulation_cpp::execution_scene_errors(expected, observed).empty());
}
TEST(ExecutionSceneReadback, RejectsMalformedAcm)
{
  auto value = scene(); value.allowed_collision_matrix.entry_values[0].enabled.clear(); EXPECT_TRUE(rejected(value));
  value = scene(); value.allowed_collision_matrix.entry_names[1] = "target_cube"; EXPECT_TRUE(rejected(value));
  value = scene(); value.allowed_collision_matrix.entry_values[0].enabled[1] = true; EXPECT_TRUE(rejected(value));
  value = scene(); value.allowed_collision_matrix = moveit_msgs::msg::AllowedCollisionMatrix(); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, RejectsChangedAndMalformedDefaults)
{
  auto value = scene(); value.allowed_collision_matrix.default_entry_names = {"target_cube"};
  value.allowed_collision_matrix.default_entry_values = {true}; EXPECT_TRUE(rejected(value));
  value.allowed_collision_matrix.default_entry_values.clear(); EXPECT_TRUE(rejected(value));
}
TEST(ExecutionSceneReadback, ScopeRetainsForeignAttachmentButExcludesUnrelatedWorld)
{
  auto value = scene(); auto other = value.world.collision_objects[0]; other.id = "table";
  value.world.collision_objects.push_back(other);
  value.robot_state.attached_collision_objects = scene(true).robot_state.attached_collision_objects;
  value.robot_state.attached_collision_objects[0].object.id = "other";
  value.robot_state.joint_state.position = {1.0};
  auto scoped = panda_manipulation_cpp::execution_scene_scope(value);
  EXPECT_EQ(scoped.world.collision_objects.size(), 1U);
  EXPECT_EQ(scoped.robot_state.attached_collision_objects.size(), 1U);
  EXPECT_TRUE(scoped.robot_state.joint_state.position.empty());
  EXPECT_TRUE(rejected(scoped));
}
