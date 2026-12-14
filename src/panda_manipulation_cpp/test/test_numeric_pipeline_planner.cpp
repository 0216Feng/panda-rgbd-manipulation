#include "panda_manipulation_cpp/numeric_pipeline_planner.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(NumericPipelinePlanner, CallCapIsFiveOrLessThanRemaining)
{
  using panda_manipulation_cpp::bounded_numeric_timeout;
  EXPECT_DOUBLE_EQ(bounded_numeric_timeout(10.,40.),5.);
  EXPECT_DOUBLE_EQ(bounded_numeric_timeout(4.,40.),4.);
  EXPECT_DOUBLE_EQ(bounded_numeric_timeout(10.,2.),2.);
}

TEST(NumericPipelinePlanner, NonfiniteZeroAndExpiredCallsCannotReachSdk)
{
  using panda_manipulation_cpp::bounded_numeric_timeout;
  EXPECT_THROW(bounded_numeric_timeout(0.,40.),std::runtime_error);
  EXPECT_THROW(bounded_numeric_timeout(5.,0.),std::runtime_error);
  EXPECT_THROW(bounded_numeric_timeout(std::numeric_limits<double>::infinity(),40.),std::runtime_error);
  EXPECT_THROW(bounded_numeric_timeout(5.,std::numeric_limits<double>::quiet_NaN()),std::runtime_error);
}

TEST(NumericPipelinePlanner, InstalledSdkPropertyUsesExactUnsignedOneAndFiveSecondTimeout)
{
  rclcpp::init(0,nullptr);
  auto node=std::make_shared<rclcpp::Node>("numeric_planner_contract_test");
  {
    panda_manipulation_cpp::NumericPipelinePlanner planner(node,"RRTConnectkConfigDefault",[](){return 40.;},
      [](double,double,unsigned,double,double){});
    EXPECT_EQ(planner.properties().get<unsigned>("num_planning_attempts"),1u);
    EXPECT_DOUBLE_EQ(planner.properties().get<double>("timeout"),5.);
  }
  node.reset();rclcpp::shutdown();
}
