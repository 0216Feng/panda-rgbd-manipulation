#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include "panda_manipulation_cpp/recovery_source_rpc.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include "panda_manipulation_cpp/path_constraint_check.hpp"
#include "panda_manipulation_cpp/panda_quality_margin.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <atomic>
#include <thread>
#include <mutex>

using namespace panda_manipulation_cpp;

TEST(ReverseGraspMargin, PreservesConservativeJointDomainsAndOriginalMinimum)
{
  std::array<double,7> q{0.,0.,0.,-2.,0.,1.5,0.};
  EXPECT_GE(panda_quality_margin(q.data()),reverse_grasp_minimum_margin);
  q[3]=.0175;
  EXPECT_EQ(panda_quality_margin(q.data()),0.);
  q[3]=-.075;
  EXPECT_LT(panda_quality_margin(q.data()),reverse_grasp_minimum_margin);
  q[3]=-.10;
  EXPECT_GE(panda_quality_margin(q.data()),reverse_grasp_minimum_margin);
}

namespace
{
moveit_msgs::msg::CollisionObject box(const std::string & name, const std::string & frame = "world")
{
  moveit_msgs::msg::CollisionObject result;
  result.id = name;
  result.header.frame_id = frame;
  result.pose.orientation.w = 1;
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  pose.position.x = 0.52;
  pose.position.z = 0.76;
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.BOX;
  shape.dimensions = {0.05, 0.05, 0.08};
  result.primitives = {shape};
  result.primitive_poses = {pose};
  return result;
}
class PredictionScene : public testing::Test
{
protected:
  void SetUp() override
  {
    std::string xml = "<robot name='fixture'><link name='world'/><link name='panda_link0'/>"
      "<joint name='mount' type='fixed'><parent link='world'/><child link='panda_link0'/></joint>";
    for (int i = 1; i <= 7; ++i) {
      const auto suffix = std::to_string(i);
      xml += "<link name='panda_link" + suffix + "'/><joint name='panda_joint" + suffix +
        "' type='revolute'><parent link='panda_link" + std::to_string(i - 1) +
        "'/><child link='panda_link" + suffix + "'/><axis xyz='0 0 1'/>"
        "<limit lower='-3' upper='3' effort='10' velocity='1'/></joint>";
    }
    xml += "<link name='panda_hand'/><joint name='hand_mount' type='fixed'>"
      "<parent link='panda_link7'/><child link='panda_hand'/></joint>";
    for (const auto & side : std::vector<std::pair<std::string, std::string>>{
        {"1", "left"}, {"2", "right"}}) {
      xml += "<link name='panda_" + side.second + "finger'/><joint name='panda_finger_joint" +
        side.first + "' type='prismatic'><parent link='panda_hand'/><child link='panda_" + side.second +
        "finger'/><axis xyz='0 1 0'/><limit lower='0' upper='0.04' effort='10' velocity='1'/></joint>";
    }
    xml += "</robot>";
    auto urdf = urdf::parseURDF(xml);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(urdf);
    ASSERT_TRUE(srdf->initString(*urdf, "<robot name='fixture'><group name='panda_arm'>"
        "<chain base_link='panda_link0' tip_link='panda_link7'/></group></robot>"));
    model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    source = std::make_shared<planning_scene::PlanningScene>(model);
    source->getCurrentStateNonConst().setToDefaultValues();
    ASSERT_TRUE(source->processCollisionObjectMsg(box("target_cube")));
    ASSERT_TRUE(source->processCollisionObjectMsg(box("obstacle_block")));
    ASSERT_TRUE(source->processCollisionObjectMsg(box("table")));
    auto & acm = source->getAllowedCollisionMatrixNonConst();
    acm.setEntry("target_cube", "panda_leftfinger", true);
    acm.setEntry("target_cube", "panda_rightfinger", true);
    acm.setEntry("target_cube", "table", false);
    acm.setEntry("panda_link1", "panda_link2", true);
    acm.setDefaultEntry("unrelated", false);
    moveit::core::robotStateToRobotStateMsg(source->getCurrentState(), seed);
  }
  moveit::core::RobotModelPtr model;
  planning_scene::PlanningScenePtr source;
  moveit_msgs::msg::RobotState seed;
};

moveit_msgs::msg::Constraints orientation_path(double yaw_tolerance=.05)
{
  moveit_msgs::msg::Constraints result;
  moveit_msgs::msg::OrientationConstraint item;
  item.header.frame_id="panda_link0";item.link_name="panda_hand";item.orientation.w=1.;item.weight=1.;
  item.absolute_x_axis_tolerance=item.absolute_y_axis_tolerance=.05;
  item.absolute_z_axis_tolerance=yaw_tolerance;item.parameterization=item.ROTATION_VECTOR;
  result.orientation_constraints.push_back(item);return result;
}
}

TEST_F(PredictionScene, EmptyPathConstraintsPreserveDefaultBehavior)
{
  PathConstraintCheck check(*source,moveit_msgs::msg::Constraints{});
  EXPECT_FALSE(check.active());EXPECT_TRUE(check.satisfied(source->getCurrentState()));
}

TEST_F(PredictionScene, MoveItConstraintChecksIntermediateStateNotOnlyEndpoints)
{
  PathConstraintCheck check(*source,orientation_path());
  auto state=source->getCurrentState();
  EXPECT_TRUE(check.active());EXPECT_TRUE(check.satisfied(state));
  state.setVariablePosition("panda_joint1",.2);state.update();
  EXPECT_FALSE(check.satisfied(state));
  state.setVariablePosition("panda_joint1",0.);state.update();
  EXPECT_TRUE(check.satisfied(state));
}

TEST_F(PredictionScene, FreeYawDoesNotRemoveOtherAxesConstraint)
{
  auto request=orientation_path(3.141592653589793);
  PathConstraintCheck yaw(*source,request);auto state=source->getCurrentState();
  state.setVariablePosition("panda_joint1",1.);state.update();EXPECT_TRUE(yaw.satisfied(state));
  request.orientation_constraints[0].orientation.x=std::sin(.1);
  request.orientation_constraints[0].orientation.w=std::cos(.1);
  PathConstraintCheck tilt(*source,request);EXPECT_FALSE(tilt.satisfied(state));
}

TEST_F(PredictionScene, InvalidPathOrientationFailsClosed)
{
  auto request=orientation_path();request.orientation_constraints[0].link_name="missing_link";
  EXPECT_THROW(PathConstraintCheck(*source,request),std::invalid_argument);
  request=orientation_path();request.orientation_constraints[0].orientation.w=0.;
  EXPECT_THROW(PathConstraintCheck(*source,request),std::invalid_argument);
  request=orientation_path();request.orientation_constraints[0].weight=0.;
  EXPECT_THROW(PathConstraintCheck(*source,request),std::invalid_argument);
  request=orientation_path();request.orientation_constraints[0].absolute_x_axis_tolerance=-.1;
  EXPECT_THROW(PathConstraintCheck(*source,request),std::invalid_argument);
}

TEST_F(PredictionScene, AttachmentIsPrivateAndRemovesDuplicateWorldOwner)
{
  moveit_msgs::msg::PlanningScene before;
  source->getPlanningSceneMsg(before);
  auto predicted = payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT");
  moveit_msgs::msg::PlanningScene after, unchanged;
  predicted->getPlanningSceneMsg(after);
  source->getPlanningSceneMsg(unchanged);
  EXPECT_EQ(before, unchanged);
  EXPECT_TRUE(payload_phase_errors(after, "ATTACHED_LIFT").empty());
  EXPECT_FALSE(predicted->getWorld()->hasObject("target_cube"));
  EXPECT_TRUE(predicted->getWorld()->hasObject("obstacle_block"));
  const auto & predicted_poses = predicted->getWorld()->getObject("obstacle_block")->shape_poses_;
  const auto & original_poses = source->getWorld()->getObject("obstacle_block")->shape_poses_;
  ASSERT_EQ(predicted_poses.size(), original_poses.size());
  for (std::size_t index = 0; index < original_poses.size(); ++index) {
    EXPECT_TRUE(predicted_poses[index].matrix().isApprox(original_poses[index].matrix(), 1e-12));
  }
  auto permission = collision_detection::AllowedCollision::NEVER;
  EXPECT_TRUE(predicted->getAllowedCollisionMatrix().getAllowedCollision("panda_link1", "panda_link2", permission));
  EXPECT_EQ(permission, collision_detection::AllowedCollision::ALWAYS);
}

TEST_F(PredictionScene, SharedArmTimingUsesPhaseLawAndPreservesGeometricEndpoints)
{
  const auto * group=model->getJointModelGroup("panda_arm");
  for (const auto & name : group->getVariableNames()) {
    auto bounds=model->getVariableBounds(name);
    bounds.acceleration_bounded_=true;
    bounds.min_acceleration_=-1.;bounds.max_acceleration_=1.;
    model->getJointModel(name)->setVariableBounds(name,bounds);
  }
  auto first=source->getCurrentState();
  auto last=first;last.setVariablePosition("panda_joint1",.2);last.update();
  robot_trajectory::RobotTrajectory fast(model,"panda_arm"),slow(model,"panda_arm");
  fast.addSuffixWayPoint(first,0.);fast.addSuffixWayPoint(last,0.);
  slow=fast;
  const auto fast_report=apply_shared_arm_timing(fast,"READY_WORLD");
  const auto slow_report=apply_shared_arm_timing(slow,"ATTACHED_TRANSFER");
  EXPECT_DOUBLE_EQ(fast_report.spec.velocity,.1);
  EXPECT_DOUBLE_EQ(slow_report.spec.velocity,.03);
  EXPECT_GT(slow_report.duration_s,fast_report.duration_s);
  EXPECT_DOUBLE_EQ(slow.getFirstWayPoint().getVariablePosition("panda_joint1"),0.);
  EXPECT_NEAR(slow.getLastWayPoint().getVariablePosition("panda_joint1"),.2,1e-9);
  std::vector<double> velocities;
  slow.getLastWayPoint().copyJointGroupVelocities(group,velocities);
  ASSERT_EQ(velocities.size(),7u);
  EXPECT_TRUE(std::all_of(velocities.begin(),velocities.end(),[](double v){return v==0.;}));
  slow.getFirstWayPoint().copyJointGroupVelocities(group,velocities);
  EXPECT_EQ(velocities,slow_report.raw_start_velocities);
}

TEST_F(PredictionScene, SharedTimingRejectsUnknownPhaseAndIncompleteMotion)
{
  EXPECT_THROW(arm_timing_spec("unknown"),std::invalid_argument);
  robot_trajectory::RobotTrajectory empty(model,"panda_arm");
  EXPECT_THROW(apply_shared_arm_timing(empty,"READY_WORLD"),std::invalid_argument);
  empty.addSuffixWayPoint(source->getCurrentState(),0.);
  EXPECT_THROW(apply_shared_arm_timing(empty,"READY_WORLD"),std::invalid_argument);
}

TEST_F(PredictionScene, RetimingAuditPreservesEveryDistinctOriginalSample)
{
  using Positions=std::vector<double>;
  const auto * group=model->getJointModelGroup("panda_arm");
  auto positions=[&](const moveit::core::RobotState & point) {
    const auto * values=point.getVariablePositions();
    return Positions(values,values+model->getVariableCount());
  };
  auto first=source->getCurrentState();
  auto middle=first;middle.setVariablePosition("panda_joint1",.067);
  auto fingers=middle;fingers.setVariablePosition("panda_finger_joint1",1e-12);
  robot_trajectory::RobotTrajectory trajectory(model,"panda_arm");
  for (const auto * point : {&first,&middle,&middle,&fingers,&first}) {
    trajectory.addSuffixWayPoint(*point,.02);
  }
  std::vector<Positions> original;
  for (std::size_t i=0;i<trajectory.getWayPointCount();++i) {
    const auto & start=trajectory.getWayPoint(i?i-1:0);
    const auto & end=trajectory.getWayPoint(i);
    const auto steps=std::max(1,static_cast<int>(std::ceil(start.distance(end,group)/.02)));
    for (int step=0;step<=steps;++step) {
      auto point=start;start.interpolate(end,static_cast<double>(step)/steps,point);point.update();
      original.push_back(positions(point));
    }
  }
  std::vector<Positions> observed;
  std::size_t deadline_checks=0;
  visit_distinct_arm_samples(trajectory,[&](){++deadline_checks;},
    [&](const moveit::core::RobotState & point){observed.push_back(positions(point));});
  EXPECT_EQ(deadline_checks,original.size());
  original.erase(std::unique(original.begin(),original.end()),original.end());
  EXPECT_EQ(observed,original);
  ASSERT_GT(observed.size(),3u);
  EXPECT_GT(deadline_checks,observed.size());
  EXPECT_EQ(observed.front(),positions(first));
  EXPECT_EQ(observed.back(),positions(first));
  EXPECT_NE(std::find(observed.begin(),observed.end(),positions(fingers)),observed.end());
}

TEST_F(PredictionScene, RetimingAuditChecksDeadlineOnDuplicateSamples)
{
  robot_trajectory::RobotTrajectory trajectory(model,"panda_arm");
  trajectory.addSuffixWayPoint(source->getCurrentState(),0.);
  trajectory.addSuffixWayPoint(source->getCurrentState(),.02);
  int checks=0,visited=0;
  EXPECT_THROW(visit_distinct_arm_samples(trajectory,[&]() {
      if (++checks==2) {throw std::runtime_error("test deadline");}
    },[&](const moveit::core::RobotState &){++visited;}),std::runtime_error);
  EXPECT_EQ(checks,2);
  EXPECT_EQ(visited,1);
}

TEST(SharedArmTimingProfile, AllSevenContactPhasesHaveExplicitScales)
{
  for (const auto & item : std::vector<std::pair<std::string,double>>{
      {"READY_WORLD",.1},{"APPROACH_WORLD",.05},{"ATTACHED_LIFT",.03},{"ATTACHED_TRANSFER",.03},
      {"ATTACHED_DESCENT",.01},{"RELEASED_CLEARANCE",.05},{"FINISHED_WORLD",.1}}) {
    EXPECT_DOUBLE_EQ(arm_timing_spec(item.first).velocity,item.second);
    EXPECT_DOUBLE_EQ(arm_timing_spec(item.first).acceleration,item.second);
  }
}

TEST_F(PredictionScene, AuthoritativeSourceRetainsFullGeometryAndUnrelatedPolicy)
{
  moveit_msgs::msg::PlanningScene raw;
  source->getPlanningSceneMsg(raw);
  auto acquired = prediction_source_scene(model, raw);
  moveit_msgs::msg::PlanningScene replay;
  acquired->getPlanningSceneMsg(replay);
  EXPECT_TRUE(payload_phase_errors(replay, "APPROACH_WORLD").empty());
  for (const auto & name : {"target_cube", "table", "obstacle_block"}) {
    EXPECT_TRUE(acquired->getWorld()->hasObject(name));
  }
  EXPECT_TRUE(readback_acm(raw.allowed_collision_matrix) == readback_acm(replay.allowed_collision_matrix));
  EXPECT_EQ(prediction_source_components(), 1023U);
}

TEST_F(PredictionScene, AuthoritativeSourceRejectsDiffOrForeignModel)
{
  for (int defect = 0; defect < 3; ++defect) {
    moveit_msgs::msg::PlanningScene raw;
    source->getPlanningSceneMsg(raw);
    if (defect == 0) {raw.is_diff = true;}
    if (defect == 1) {raw.robot_state.is_diff = true;}
    if (defect == 2) {raw.robot_model_name = "foreign";}
    EXPECT_THROW(prediction_source_scene(model, raw), std::invalid_argument) << defect;
  }
}

TEST_F(PredictionScene, AuthoritativeSourceRejectsIncompleteNonfiniteOrUnboundedState)
{
  for (int defect = 0; defect < 4; ++defect) {
    moveit_msgs::msg::PlanningScene raw;
    source->getPlanningSceneMsg(raw);
    if (defect == 0) {raw.robot_state.joint_state.name.pop_back();}
    if (defect == 1) {raw.robot_state.joint_state.position[0] = std::numeric_limits<double>::quiet_NaN();}
    if (defect == 2) {raw.robot_state.joint_state.name[1] = raw.robot_state.joint_state.name[0];}
    if (defect == 3) {raw.robot_state.joint_state.position[0] = 100;}
    EXPECT_THROW(prediction_source_scene(model, raw), std::invalid_argument) << defect;
  }
}

TEST_F(PredictionScene, MissingOwnerInFullSourceIsNotRepairedForPrediction)
{
  source->getWorldNonConst()->removeObject("target_cube");
  moveit_msgs::msg::PlanningScene raw;
  source->getPlanningSceneMsg(raw);
  auto acquired = prediction_source_scene(model, raw);
  EXPECT_THROW(payload_prediction_scene(acquired, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument);
}

TEST_F(PredictionScene, AllSevenPredictionsPreserveSource)
{
  moveit_msgs::msg::PlanningScene before;
  source->getPlanningSceneMsg(before);
  for (const auto & phase : {"READY_WORLD", "APPROACH_WORLD", "ATTACHED_LIFT", "ATTACHED_TRANSFER",
      "ATTACHED_DESCENT", "RELEASED_CLEARANCE", "FINISHED_WORLD"}) {
    auto value = payload_prediction_scene(source, seed,
      box("target_cube", payload_phase_flags(phase)[0] ? "panda_hand" : "world"), "APPROACH_WORLD", phase);
    moveit_msgs::msg::PlanningScene result, actual_source;
    value->getPlanningSceneMsg(result);
    source->getPlanningSceneMsg(actual_source);
    EXPECT_TRUE(payload_phase_errors(result, phase).empty()) << phase;
    EXPECT_EQ(actual_source, before);
  }
}

TEST_F(PredictionScene, ReleaseFromLoadedSceneLeavesOneWorldOwner)
{
  auto loaded = payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_TRANSFER");
  auto released = payload_prediction_scene(loaded, seed, box("target_cube"),
    "ATTACHED_TRANSFER", "RELEASED_CLEARANCE");
  EXPECT_NE(loaded->getCurrentState().getAttachedBody("target_cube"), nullptr);
  EXPECT_EQ(released->getCurrentState().getAttachedBody("target_cube"), nullptr);
  EXPECT_TRUE(released->getWorld()->hasObject("target_cube"));
}

TEST_F(PredictionScene, RejectsUnsafeSourceRatherThanRepairingIt)
{
  source->getAllowedCollisionMatrixNonConst().setEntry("target_cube", "panda_hand", true);
  EXPECT_THROW(payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument);
}

TEST_F(PredictionScene, RejectsPayloadChangesAndAmbiguousSeed)
{
  auto payload = box("target_cube", "panda_hand");
  payload.primitives.front().dimensions.front() = 0.06;
  EXPECT_THROW(payload_prediction_scene(source, seed, payload,
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::runtime_error);
  payload = box("target_cube", "world");
  EXPECT_THROW(payload_prediction_scene(source, seed, payload,
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument);
  moveit_msgs::msg::AttachedCollisionObject foreign;
  foreign.link_name = "panda_hand";
  foreign.object = box("foreign", "panda_hand");
  seed.attached_collision_objects = {foreign};
  EXPECT_THROW(payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::runtime_error);
}

TEST_F(PredictionScene, RejectsMissingDuplicateAndNonfiniteJoints)
{
  for (int defect = 0; defect < 5; ++defect) {
    auto state = seed;
    if (defect == 0) {state.joint_state.name.pop_back();}
    if (defect == 1) {state.joint_state.name[1] = state.joint_state.name[0];}
    if (defect == 2) {state.joint_state.position[0] = std::numeric_limits<double>::quiet_NaN();}
    if (defect == 3) {state.joint_state.position[0] = 100;}
    if (defect == 4) {state.joint_state.velocity = {1};}
    EXPECT_THROW(payload_prediction_scene(source, state, box("target_cube", "panda_hand"),
      "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument) << defect;
  }
}

TEST_F(PredictionScene, RejectsSeedGeometryMismatchAndTouchBypass)
{
  auto payload = box("target_cube", "panda_hand");
  moveit_msgs::msg::AttachedCollisionObject body;
  body.link_name = "panda_hand";
  body.object = payload;
  body.object.primitive_poses.front().position.x += 0.01;
  seed.attached_collision_objects = {body};
  EXPECT_THROW(payload_prediction_scene(source, seed, payload,
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument);
  body.object = payload;
  body.touch_links = {"panda_hand"};
  seed.attached_collision_objects = {body};
  EXPECT_THROW(payload_prediction_scene(source, seed, payload,
    "APPROACH_WORLD", "ATTACHED_LIFT"), std::invalid_argument);
}

TEST_F(PredictionScene, PositiveTotgToleranceProducesTimedMotion)
{
  for (int index = 1; index <= 7; ++index) {
    const auto name = "panda_joint" + std::to_string(index);
    auto bounds = model->getVariableBounds(name);
    bounds.acceleration_bounded_ = true;
    bounds.min_acceleration_ = -1;
    bounds.max_acceleration_ = 1;
    model->getJointModel(name)->setVariableBounds(name, bounds);
  }
  robot_trajectory::RobotTrajectory trajectory(model, "panda_arm");
  auto state = source->getCurrentState();
  trajectory.addSuffixWayPoint(state, 0);
  state.setVariablePosition("panda_joint1", 0.1);
  state.update();
  trajectory.addSuffixWayPoint(state, 0);
  EXPECT_TRUE(prediction_time_parameterize(trajectory, 0.1, 0.1));
  EXPECT_GT(trajectory.getDuration(), 0);
  EXPECT_GE(trajectory.getWayPointCount(), 2u);
  EXPECT_NEAR(trajectory.getLastWayPoint().getVariablePosition("panda_joint1"), 0.1, 1e-6);
  EXPECT_FALSE(prediction_time_parameterize(trajectory, 0, 0.1));
  EXPECT_FALSE(prediction_time_parameterize(trajectory, 0.1, std::numeric_limits<double>::quiet_NaN()));
}

TEST_F(PredictionScene, AttachmentDiffMustNotRemoveWorldOwnerTwice)
{
  auto expected = payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT");
  moveit_msgs::msg::PlanningScene full;
  expected->getPlanningSceneMsg(full);
  moveit_msgs::msg::PlanningScene update;
  update.is_diff = true;
  update.robot_state.is_diff = true;
  update.robot_state.attached_collision_objects = full.robot_state.attached_collision_objects;
  update.allowed_collision_matrix = full.allowed_collision_matrix;
  auto duplicate_remove = update;
  moveit_msgs::msg::CollisionObject removal;
  removal.id = "target_cube";
  removal.header.frame_id = "world";
  removal.operation = removal.REMOVE;
  duplicate_remove.world.collision_objects = {removal};
  auto rejected = source->diff();
  rejected->decoupleParent();
  EXPECT_FALSE(rejected->setPlanningSceneDiffMsg(duplicate_remove));
  EXPECT_NE(rejected->getCurrentState().getAttachedBody("target_cube"), nullptr);
  auto accepted = source->diff();
  accepted->decoupleParent();
  ASSERT_TRUE(accepted->setPlanningSceneDiffMsg(update));
  moveit_msgs::msg::PlanningScene actual;
  accepted->getPlanningSceneMsg(actual);
  EXPECT_TRUE(execution_scene_errors(full, actual).empty());
  EXPECT_TRUE(payload_phase_errors(actual, "ATTACHED_LIFT").empty());
  EXPECT_TRUE(source->getWorld()->hasObject("target_cube"));
}

TEST_F(PredictionScene, RollbackDiffReplacesAttachedOwnerWithMeasuredWorldBox)
{
  auto attached = payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
    "APPROACH_WORLD", "ATTACHED_LIFT");
  moveit_msgs::msg::PlanningScene before;
  attached->getPlanningSceneMsg(before);
  moveit_msgs::msg::PlanningScene update;
  update.is_diff = true;
  update.robot_state.is_diff = true;
  moveit_msgs::msg::AttachedCollisionObject removal;
  removal.link_name = "panda_hand";
  removal.object.id = "target_cube";
  removal.object.operation = removal.object.REMOVE;
  update.robot_state.attached_collision_objects = {removal};
  auto measured = box("target_cube", "world");
  measured.primitive_poses.front().position.x = 0;
  measured.primitive_poses.front().position.z = 0;
  measured.pose.position.x = 0.53;
  measured.pose.position.z = 0.76;
  update.world.collision_objects = {measured};
  auto expected = source->diff();
  expected->decoupleParent();
  ASSERT_TRUE(expected->processCollisionObjectMsg(measured));
  expected->getAllowedCollisionMatrixNonConst().setEntry("target_cube", "table", false);
  moveit_msgs::msg::PlanningScene full;
  expected->getPlanningSceneMsg(full);
  update.allowed_collision_matrix = full.allowed_collision_matrix;
  ASSERT_TRUE(attached->setPlanningSceneDiffMsg(update));
  EXPECT_EQ(attached->getCurrentState().getAttachedBody("target_cube"), nullptr);
  moveit_msgs::msg::PlanningScene after;
  attached->getPlanningSceneMsg(after);
  EXPECT_TRUE(execution_scene_errors(full, after).empty());
  EXPECT_TRUE(payload_phase_errors(after, "APPROACH_WORLD").empty());
  EXPECT_EQ(before.robot_state.attached_collision_objects.size(), 1u);
  EXPECT_TRUE(source->getWorld()->hasObject("target_cube"));
}

namespace
{
class RecoverySourceRpc : public PredictionScene
{
protected:
  using Service = moveit_msgs::srv::GetPlanningScene;
  enum Mode {valid, late, diff, nonfinite, duplicate, wrong_acm, wrong_model};

  void SetUp() override
  {
    PredictionScene::SetUp();
    ASSERT_TRUE(source);
    source = payload_prediction_scene(source, seed, box("target_cube", "panda_hand"),
      "APPROACH_WORLD", "ATTACHED_LIFT");
    source->getPlanningSceneMsg(raw);
    ASSERT_TRUE(payload_phase_errors(raw, "ATTACHED_LIFT").empty());
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("native_source_rpc_transport");
    group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    endpoint = "/native_source_rpc_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count());
    executor = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
    executor->add_node(node);
    spin = std::thread([this]() {executor->spin();});
  }

  void TearDown() override
  {
    if (executor) {executor->cancel();}
    if (spin.joinable()) {spin.join();}
    if (executor && node) {executor->remove_node(node);}
    service.reset();
    group.reset();
    node.reset();
    executor.reset();
    rclcpp::shutdown();
  }

  void serve(Mode mode)
  {
    active = mode;
    service = node->create_service<Service>(endpoint,
      [this](std::shared_ptr<rmw_request_id_t> header, const Service::Request::SharedPtr request,
        Service::Response::SharedPtr response) {
        {
          std::lock_guard<std::mutex> lock(identity_mutex);
          received_gid = source_guid(header->writer_guid);
          received_sequence = header->sequence_number;
        }
        ++calls;
        if (request->components.components != 1023u) {wrong_components = true;}
        const auto mode = active.load();
        if (mode == late) {std::this_thread::sleep_for(std::chrono::milliseconds(2500));}
        response->scene = raw;
        if (mode == diff || mode == late) {response->scene.is_diff = true;}
        if (mode == nonfinite) {response->scene.robot_state.joint_state.position[0] = NAN;}
        if (mode == duplicate) {
          response->scene.robot_state.joint_state.name[1] = response->scene.robot_state.joint_state.name[0];
        }
        if (mode == wrong_acm) {
          collision_detection::AllowedCollisionMatrix acm(raw.allowed_collision_matrix);
          acm.setEntry("target_cube", "panda_link1", true);
          acm.getMessage(response->scene.allowed_collision_matrix);
        }
        if (mode == wrong_model) {response->scene.robot_model_name = "other_model";}
        ++completed;
      }, rclcpp::ServicesQoS(), group);
  }

  RecoverySourceSnapshot read()
  {return acquire_recovery_source(node, model, raw, endpoint);}

  void reject(const std::string & expected)
  {
    try {read(); FAIL() << "invalid source was accepted";}
    catch (const std::exception & error) {EXPECT_EQ(error.what(), expected);}
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::Service<Service>::SharedPtr service;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spin;
  std::string endpoint;
  moveit_msgs::msg::PlanningScene raw;
  std::atomic<Mode> active{valid};
  std::atomic<int> calls{0}, completed{0};
  std::atomic<bool> wrong_components{false};
  std::mutex identity_mutex;
  std::string received_gid;
  int64_t received_sequence{0};
};
}

TEST_F(RecoverySourceRpc, FullSceneUsesExactComponentsAndPreservesAttachedOwner)
{
  serve(valid);
  const auto result = read();
  EXPECT_EQ(result.message, raw);
  EXPECT_LE(result.wall_s, 2.05);
  EXPECT_EQ(calls, 1);
  EXPECT_FALSE(wrong_components);
  moveit_msgs::msg::PlanningScene rebuilt;
  result.reconstructed->getPlanningSceneMsg(rebuilt);
  EXPECT_TRUE(payload_phase_errors(rebuilt, "ATTACHED_LIFT").empty());
  EXPECT_TRUE(execution_scene_errors(execution_scene_scope(raw), execution_scene_scope(rebuilt)).empty());
}

TEST_F(RecoverySourceRpc, MissingServiceFailsAtFixedDeadline)
{
  const auto started = std::chrono::steady_clock::now();
  reject("native rollback source service unavailable");
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  EXPECT_GE(elapsed, 1.9);
  EXPECT_LE(elapsed, 2.3);
  EXPECT_EQ(calls, 0);
}

TEST_F(RecoverySourceRpc, TraceBindsActualClientGidAndOwnedRequestSequence)
{
  serve(valid);
  RecoverySourceTrace trace;
  const auto result = acquire_recovery_source(node, model, raw, endpoint, &trace);
  EXPECT_EQ(result.message, raw);
  EXPECT_TRUE(trace.available);
  EXPECT_TRUE(trace.submitted);
  EXPECT_FALSE(trace.pending_removed);
  EXPECT_GT(trace.request_sequence, 0);
  EXPECT_EQ(trace.client_gid.size(), 32u);
  EXPECT_NE(trace.client_gid, std::string(32, '0'));
  std::lock_guard<std::mutex> lock(identity_mutex);
  EXPECT_EQ(trace.request_header_gid, received_gid);
  EXPECT_NE(trace.client_gid, trace.request_header_gid);
  EXPECT_EQ(trace.request_sequence, received_sequence);
}

TEST_F(RecoverySourceRpc, TimeoutDiscardsLateMalformedResponseBeforeNewRead)
{
  serve(late);
  reject("native rollback source acquisition timed out");
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(completed, 0);
  active = valid;
  const auto fresh = read();
  EXPECT_EQ(fresh.message, raw);
  EXPECT_FALSE(fresh.message.is_diff);
  EXPECT_EQ(calls, 2);
  EXPECT_FALSE(wrong_components);
}

TEST_F(RecoverySourceRpc, DiffSceneCannotSubstituteForAuthoritativeSource)
{
  serve(diff);
  reject("authoritative prediction source requires a full matching robot scene");
}

TEST_F(RecoverySourceRpc, NonfiniteJointResponseFailsClosed)
{
  serve(nonfinite);
  reject("duplicate, unknown or nonfinite prediction joint");
}

TEST_F(RecoverySourceRpc, DuplicateJointResponseFailsClosed)
{
  serve(duplicate);
  reject("duplicate, unknown or nonfinite prediction joint");
}

TEST_F(RecoverySourceRpc, WrongAttachedCollisionPolicyCannotBeAdmitted)
{
  serve(wrong_acm);
  reject("native rollback source owner/ACM differs");
}

TEST_F(RecoverySourceRpc, SourceFailureCannotMutateCallerScene)
{
  serve(wrong_model);
  reject("authoritative prediction source requires a full matching robot scene");
  moveit_msgs::msg::PlanningScene after;
  source->getPlanningSceneMsg(after);
  EXPECT_EQ(after, raw);
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(payload_phase_errors(after, "ATTACHED_LIFT").empty());
}
