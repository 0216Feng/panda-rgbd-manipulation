#include "controller_manager_test_common.hpp"
#include "test_controller/test_controller.hpp"
#include <rcl/time.h>

const std::string clock_robot=R"(<robot name="clock_probe">
  <link name="base"/><link name="tip"/>
  <joint name="joint1" type="prismatic"><parent link="base"/><child link="tip"/>
    <axis xyz="0 1 0"/><limit lower="0" upper="0.04" effort="20" velocity="0.2"/>
  </joint>
  <ros2_control name="ClockHardware" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="joint1"><command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0</param></state_interface>
    </joint>
  </ros2_control>
</robot>)";

class ClockProbe : public test_controller::TestController
{
public:
  std::vector<std::pair<int64_t,int64_t>> samples;
  controller_interface::return_type update(const rclcpp::Time & time,const rclcpp::Duration & period) override
  {
    samples.emplace_back(time.nanoseconds(),period.nanoseconds());
    return TestController::update(time,period);
  }
};

template<bool Simulation>
class ClockFixture : public ControllerManagerFixture<controller_manager::ControllerManager>
{
public:
  ClockFixture() : ControllerManagerFixture(clock_robot,"",
      {rclcpp::Parameter("use_sim_time",Simulation),rclcpp::Parameter("update_rate",250)}) {}
  void freeze(int64_t stamp)
  {
    ASSERT_EQ(RCL_RET_OK,rcl_enable_ros_time_override(cm_->get_clock()->get_clock_handle()));
    ASSERT_EQ(RCL_RET_OK,rcl_set_ros_time_override(cm_->get_clock()->get_clock_handle(),stamp));
    ASSERT_EQ(stamp,cm_->now().nanoseconds());
  }
  void activate()
  {
    probe=std::make_shared<ClockProbe>();
    probe->set_state_interface_configuration({controller_interface::interface_configuration_type::NONE});
    cm_->add_controller(probe,test_controller::TEST_CONTROLLER_NAME,test_controller::TEST_CONTROLLER_CLASS_NAME);
    ASSERT_EQ(controller_interface::return_type::OK,cm_->configure_controller(test_controller::TEST_CONTROLLER_NAME));
    switch_test_controllers({test_controller::TEST_CONTROLLER_NAME},{},STRICT);
    ASSERT_EQ(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,probe->get_lifecycle_state().id());
    probe->samples.clear();
  }
  std::shared_ptr<ClockProbe> probe;
};
using PandaSimulationClock=ClockFixture<true>;
using PandaSystemClock=ClockFixture<false>;

TEST_F(PandaSimulationClock,FrozenRosClockCannotReplaceAdvancingSimulationStep)
{
  constexpr int64_t base=44000000000;
  freeze(base);time_=rclcpp::Time(base,RCL_ROS_TIME);activate();
  for (int index=1;index<=4;++index)
  {
    cm_->update(rclcpp::Time(base+index*4000000,RCL_ROS_TIME),rclcpp::Duration(0,4000000));
  }
  ASSERT_EQ(4u,probe->samples.size());
  for (int index=0;index<4;++index)
  {
    RecordProperty("sample_"+std::to_string(index),std::to_string(probe->samples[index].first)+","+
        std::to_string(probe->samples[index].second));
    EXPECT_EQ(base+(index+1)*4000000,probe->samples[index].first);
    EXPECT_EQ(4000000,probe->samples[index].second);
  }
}

TEST_F(PandaSimulationClock,ZeroTimeRetainsRosClockFallback)
{
  constexpr int64_t base=44000000000;
  freeze(base);time_=rclcpp::Time(base,RCL_ROS_TIME);activate();
  freeze(base+4000000);
  cm_->update(rclcpp::Time(0,0,RCL_ROS_TIME),rclcpp::Duration(0,4000000));
  ASSERT_EQ(1u,probe->samples.size());
  EXPECT_EQ(base+4000000,probe->samples[0].first);
  EXPECT_EQ(4000000,probe->samples[0].second);
}

TEST_F(PandaSystemClock,HardwareStillUsesRosTimeForControllerAndSteadyPeriod)
{
  activate();
  const auto before=cm_->now().nanoseconds();
  cm_->update(rclcpp::Time(int64_t{123},RCL_STEADY_TIME),rclcpp::Duration(0,4000000));
  const auto after=cm_->now().nanoseconds();
  ASSERT_EQ(1u,probe->samples.size());
  EXPECT_GE(probe->samples[0].first,before);
  EXPECT_LE(probe->samples[0].first,after);
  EXPECT_GT(probe->samples[0].second,0);
}

TEST_F(PandaSimulationClock,RepeatedInputIsNotArtificiallyAdvanced)
{
  constexpr int64_t base=44000000000;
  freeze(base);time_=rclcpp::Time(base,RCL_ROS_TIME);activate();
  const rclcpp::Time step(base+4000000,RCL_ROS_TIME);
  cm_->update(step,rclcpp::Duration(0,4000000));
  cm_->update(step,rclcpp::Duration(0,4000000));
  ASSERT_EQ(2u,probe->samples.size());
  EXPECT_EQ(probe->samples[0].first,probe->samples[1].first);
  EXPECT_EQ(0,probe->samples[1].second);
}
