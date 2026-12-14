#include "panda_manipulation_cpp/native_arm_cancel_probe.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace panda_manipulation_cpp;
namespace {
sensor_msgs::msg::JointState sample()
{
  sensor_msgs::msg::JointState m;m.name=panda_start_joint_names();m.position=std::vector<double>(9,0.);
  m.velocity=std::vector<double>(9,0.);m.position[2]=.02;m.header.stamp.sec=2;return m;
}
}
TEST(NativeArmCancelProbe, SingleArmJointCanTriggerWithoutFingerMotion)
{auto value=validate_arm_cancel_motion(sample(),2.01,.01,std::vector<double>(9,0.),1000000000,.5);EXPECT_DOUBLE_EQ(value.displacement[2],.02);}
TEST(NativeArmCancelProbe, BelowThresholdCannotBecomeTimedTrigger)
{auto m=sample();m.position[2]=.009;EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,std::vector<double>(9,0.),1000000000,.5),std::runtime_error);}
TEST(NativeArmCancelProbe, StaleFutureAndNonadvancingFeedbackRejected)
{
  auto m=sample();const std::vector<double> start(9,0.);
  EXPECT_THROW(validate_arm_cancel_motion(m,2.6,.01,start,1000000000,.5),std::runtime_error);
  EXPECT_THROW(validate_arm_cancel_motion(m,1.9,.01,start,1000000000,.5),std::runtime_error);
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,start,2000000000,.5),std::runtime_error);
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.51,start,1000000000,.5),std::runtime_error);
}
TEST(NativeArmCancelProbe, MalformedMissingDuplicateAndNonfiniteRejected)
{
  auto m=sample();const std::vector<double> start(9,0.);m.name[0]=m.name[1];
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,start,1000000000,.5),std::runtime_error);
  m=sample();m.name.pop_back();EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,start,1000000000,.5),std::runtime_error);
  m=sample();m.velocity[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,start,1000000000,.5),std::runtime_error);
}
TEST(NativeArmCancelProbe, OriginalWallLimitAndStartAreMandatory)
{
  const auto m=sample();const std::vector<double> start(9,0.);
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,start,1000000000,2.),std::runtime_error);
  EXPECT_THROW(validate_arm_cancel_motion(m,2.01,.01,{},1000000000,.5),std::runtime_error);
  EXPECT_THROW(validate_arm_cancel_motion(m,std::numeric_limits<double>::infinity(),.01,start,1000000000,.5),std::runtime_error);
}
