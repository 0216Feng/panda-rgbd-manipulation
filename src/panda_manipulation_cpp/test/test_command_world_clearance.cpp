#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/native_transfer_wall_fit.hpp"
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <vector>

namespace {
planning_scene::PlanningScenePtr scene(bool solid=true,bool plane=true,bool extra_link=false)
{
  const std::string xml=std::string(R"(<robot name="clearance"><link name="base"/><link name="link"><collision><geometry><sphere radius="0.1"/></geometry></collision></link><joint name="joint" type="revolute"><parent link="base"/><child link="link"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>)")+
    (extra_link?R"(<link name="other"><collision><geometry><sphere radius="0.05"/></geometry></collision></link><joint name="other_fixed" type="fixed"><parent link="link"/><child link="other"/><origin xyz="0.2 0 0"/></joint>)":"")+"</robot>";
  auto urdf=urdf::parseURDF(xml);auto srdf=std::make_shared<srdf::Model>();
  srdf->initString(*urdf,"<robot name='clearance'><group name='panda_arm'><joint name='joint'/></group></robot>");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);auto value=std::make_shared<planning_scene::PlanningScene>(model);
  value->getCurrentStateNonConst().setToDefaultValues();value->getCurrentStateNonConst().update();
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  if (solid) {pose.translation().x()=.5;value->getWorldNonConst()->addToObject("box",std::make_shared<shapes::Box>(.1,.1,.1),pose);}
  if (plane) {pose=Eigen::Isometry3d::Identity();pose.translation().z()=-.5;value->getWorldNonConst()->addToObject("floor",std::make_shared<shapes::Plane>(0.,0.,1.,0.),pose);}
  return value;
}
}
TEST(CommandWorldClearance, FiniteSolidMinimumIncludesNamedPairAndDoesNotChangeSource)
{
  auto value=scene();const auto ids=value->getWorld()->getObjectIds();
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");query.observe(value->getCurrentState());
  const auto result=query.report();EXPECT_NEAR(result.distance,.35,1e-6);EXPECT_EQ(result.robot_body,"link");EXPECT_EQ(result.world_object,"box");
  EXPECT_EQ(result.samples,1u);EXPECT_EQ(result.sample_index,0u);EXPECT_EQ(value->getWorld()->getObjectIds(),ids);
}
TEST(CommandWorldClearance, SearchDistanceUsesTheSameMetricWithoutChangingCommandCoverage)
{
  auto value=scene();const auto ids=value->getWorld()->getObjectIds();
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");
  const auto search=query.measure(value->getCurrentState());
  EXPECT_NEAR(search.distance,.35,1e-6);EXPECT_EQ(search.world_object,"box");
  EXPECT_THROW(query.report(),std::runtime_error);
  query.observe(value->getCurrentState());
  EXPECT_DOUBLE_EQ(query.report().distance,search.distance);
  EXPECT_EQ(query.report().samples,1u);EXPECT_EQ(value->getWorld()->getObjectIds(),ids);
}

TEST(CommandWorldClearance, WaypointAuditSharesBoundariesAndKeepsInteriorSamples)
{
  std::vector<double> samples;
  for (std::size_t waypoint=0;waypoint<3;++waypoint) {
    panda_manipulation_cpp::visit_command_audit_waypoint(waypoint,2,[&](double fraction) {
      const auto prior=waypoint?waypoint-1:0;
      samples.push_back(prior+fraction*(waypoint-prior));
    });
  }
  EXPECT_EQ(samples,(std::vector<double>{0.,.5,1.,1.5,2.}));
}

TEST(CommandWorldClearance, DenseRetimingFitsOriginalCapacityWithoutDuplicateBoundaries)
{
  auto value=scene(true,false);
  moveit::core::RobotState sample(value->getCurrentState());
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm",6.,[](){return 10.;});
  const auto waypoint_count=std::size_t{2500};  // Two checks per waypoint would exceed 4096.
  for (std::size_t i=0;i<waypoint_count;++i) {
    panda_manipulation_cpp::visit_command_audit_waypoint(i,1,[&](double fraction) {
      EXPECT_DOUBLE_EQ(fraction,1.);
      sample.setVariablePosition("joint",static_cast<double>(i)*.0005);
      sample.update();
      query.observe(sample);
    });
  }
  EXPECT_EQ(query.report().samples,waypoint_count);
  EXPECT_NEAR(query.report().distance,.35,1e-6);
}

TEST(CommandWorldClearance, TooManyChecksStillFailClosed)
{
  auto value=scene(true,false);
  moveit::core::RobotState sample(value->getCurrentState());
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm",6.,[](){return 10.;});
  for (std::size_t i=0;i<4096;++i) {
    sample.setVariablePosition("joint",static_cast<double>(i)*.0005);
    sample.update();
    query.observe(sample);
  }
  sample.setVariablePosition("joint",2.048);
  sample.update();
  EXPECT_THROW(query.observe(sample),std::runtime_error);
  EXPECT_EQ(query.report().samples,4096u);
}

TEST(CommandWorldClearance, TransferFitKeepsTheOriginalWallDeadline)
{
  using panda_manipulation_cpp::native_arm_result_wall_s;
  using panda_manipulation_cpp::native_transfer_fits_wall_deadline;
  EXPECT_DOUBLE_EQ(native_arm_result_wall_s,60.);
  EXPECT_TRUE(native_transfer_fits_wall_deadline(9.35362792));
  EXPECT_FALSE(native_transfer_fits_wall_deadline(57.468465274));
  EXPECT_FALSE(native_transfer_fits_wall_deadline(33.));
  EXPECT_FALSE(native_transfer_fits_wall_deadline(0.));
  EXPECT_FALSE(native_transfer_fits_wall_deadline(std::numeric_limits<double>::quiet_NaN()));
}

TEST(CommandWorldClearance, SearchDistinguishesSubFloorClearanceFromCollision)
{
  auto value=scene(true,false);value->getWorldNonConst()->removeObject("box");
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();pose.translation().x()=.155;
  value->getWorldNonConst()->addToObject("box",std::make_shared<shapes::Box>(.1,.1,.1),pose);
  EXPECT_FALSE(value->isStateColliding(value->getCurrentState()));
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");
  EXPECT_NEAR(query.measure(value->getCurrentState()).distance,.005,1e-6);
}
TEST(CommandWorldClearance, PlaneOnlyUsesActualShapeProjectionWithoutDeletingSourcePlane)
{
  auto value=scene(false,true);panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");query.observe(value->getCurrentState());
  EXPECT_NEAR(query.report().distance,.4,1e-6);EXPECT_EQ(query.report().world_object,"floor");EXPECT_TRUE(value->getWorld()->hasObject("floor"));
}
TEST(CommandWorldClearance, EmptyWorldAndEmptyCoverageFailClosed)
{
  auto value=scene(false,false);panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");
  EXPECT_THROW(query.report(),std::runtime_error);
  EXPECT_THROW(query.observe(value->getCurrentState()),std::runtime_error);
}
TEST(CommandWorldClearance, PenetratingWorldCannotBePromotedByAValidMetricLabel)
{
  auto value=scene(true,false);value->getWorldNonConst()->removeObject("box");
  value->getWorldNonConst()->addToObject("box",std::make_shared<shapes::Box>(.1,.1,.1),Eigen::Isometry3d::Identity());
  panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm");EXPECT_THROW(query.observe(value->getCurrentState()),std::runtime_error);
}
TEST(CommandWorldClearance, WallAllowanceAndGroupAreBounded)
{
  auto value=scene();double now=10.;panda_manipulation_cpp::CommandWorldClearance query(*value,"panda_arm",6.,[&](){return now;});
  now=16.;EXPECT_THROW(query.observe(value->getCurrentState()),std::runtime_error);
  EXPECT_THROW(panda_manipulation_cpp::CommandWorldClearance(*value,"missing"),std::invalid_argument);
  EXPECT_THROW(panda_manipulation_cpp::CommandWorldClearance(*value,"panda_arm",7.),std::invalid_argument);
}

TEST(CommandWorldClearance, ScopedLinkDoesNotChangeDefaultWholeGroupDistanceOrWorld)
{
  auto value=scene(true,true,true);const auto ids=value->getWorld()->getObjectIds();double now=10.;
  panda_manipulation_cpp::CommandWorldClearance whole(*value,"panda_arm");whole.observe(value->getCurrentState());
  panda_manipulation_cpp::CommandWorldClearance palm(*value,"panda_arm",6.,[&](){return now;},"link");
  palm.observe(value->getCurrentState());
  EXPECT_NEAR(whole.report().distance,.2,1e-6);EXPECT_EQ(whole.report().robot_body,"other");
  EXPECT_NEAR(palm.report().distance,.35,1e-6);EXPECT_EQ(palm.report().robot_body,"link");
  EXPECT_EQ(value->getWorld()->getObjectIds(),ids);
  EXPECT_THROW(panda_manipulation_cpp::CommandWorldClearance(*value,"panda_arm",6.,[&](){return now;},"missing"),std::invalid_argument);
  EXPECT_THROW(panda_manipulation_cpp::CommandWorldClearance(*value,"panda_arm",6.,[&](){return now;},"base"),std::invalid_argument);
}

TEST(CommandWorldClearance, ScopedLinkRetainsItsAttachedPayloadDistance)
{
  auto value=scene();moveit_msgs::msg::AttachedCollisionObject body;
  body.link_name="link";body.object.id="target_cube";body.object.header.frame_id="link";
  body.object.pose.orientation.w=1.;body.object.pose.position.x=.25;
  shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={.05};
  geometry_msgs::msg::Pose pose;pose.orientation.w=1.;body.object.primitives={sphere};body.object.primitive_poses={pose};
  ASSERT_TRUE(value->processAttachedCollisionObjectMsg(body));double now=10.;
  panda_manipulation_cpp::CommandWorldClearance palm(*value,"panda_arm",6.,[&](){return now;},"link");
  palm.observe(value->getCurrentState());
  EXPECT_NEAR(palm.report().distance,.15,1e-6);EXPECT_EQ(palm.report().robot_body,"target_cube");
  value->getAllowedCollisionMatrixNonConst().setEntry("target_cube","box",true);
  panda_manipulation_cpp::CommandWorldClearance allowed(*value,"panda_arm",6.,[&](){return now;},"link");
  allowed.observe(value->getCurrentState());
  EXPECT_NEAR(allowed.report().distance,.35,1e-6);EXPECT_EQ(allowed.report().robot_body,"link");
}
