#include "panda_manipulation_cpp/native_bounded_hand_runtime.hpp"

#include <gtest/gtest.h>
#include <rcl/time.h>

#include <atomic>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <thread>
#include <unistd.h>

using namespace panda_manipulation_cpp;
using namespace std::chrono_literals;
using ListControllers=controller_manager_msgs::srv::ListControllers;

class NativeHandTransport : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // The fake services use the real task names on a separate loopback domain.
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE","LOCALHOST",1);
    setenv("ROS_DOMAIN_ID",std::to_string(100+(getpid()%100)).c_str(),1);
    unsetenv("ROS_DISCOVERY_SERVER");
    unsetenv("ROS_STATIC_PEERS");
    rclcpp::init(0,nullptr);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    controller=std::make_shared<rclcpp::Node>("panda_hand_controller");
    worker=std::make_shared<rclcpp::Node>("bounded_hand_transport_test");
    clock=worker->get_clock();
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()),RCL_RET_OK);
    set_clock(1000000000LL);
    epoch=std::chrono::steady_clock::now();
    controller->declare_parameter("joints",std::vector<std::string>{"panda_finger_joint1","panda_finger_joint2"});
    controller->declare_parameter("command_interfaces",std::vector<std::string>{"effort"});
    controller->declare_parameter("state_interfaces",std::vector<std::string>{"position","velocity"});
    controller->declare_parameter("interpolation_method","splines");
    controller->declare_parameter("open_loop_control",false);
    controller->declare_parameter("interpolate_from_desired_state",false);
    for (const auto * joint:{"panda_finger_joint1","panda_finger_joint2"}) {
      const auto field=std::string("gains.")+joint+'.';
      controller->declare_parameter(field+"p",1200.);
      controller->declare_parameter(field+"i",0.);
      controller->declare_parameter(field+"d",4.);
      controller->declare_parameter(field+"u_clamp_min",-20.);
      controller->declare_parameter(field+"u_clamp_max",20.);
      controller->declare_parameter(field+"error_deadband",0.);
      controller->declare_parameter(field+"ff_velocity_scale",0.);
      controller->declare_parameter(field+"antiwindup_strategy","legacy");
    }
    list=controller->create_service<ListControllers>("/controller_manager/list_controllers",
      [this](const ListControllers::Request::SharedPtr,ListControllers::Response::SharedPtr response) {
        auto & row=response->controller.emplace_back();
        row.name="panda_hand_controller";row.state="active";
        row.type="joint_trajectory_controller/JointTrajectoryController";
        row.claimed_interfaces={"panda_finger_joint1/effort",wrong_interface ? "panda_finger_joint2/position" : "panda_finger_joint2/effort"};
      });
    publisher=controller->create_publisher<State>("/panda_hand_controller/controller_state",10);
    timer=controller->create_wall_timer(8ms,[this]() {
      const auto now=1000000000LL+std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now()-epoch).count();
      set_clock(now);
      auto state=current_state(now+feedback_clock_offset_ns.load());
      if (duplicate_changed.load()) {
        state.header.stamp=rclcpp::Time(last_stamp.load(),RCL_ROS_TIME);
        state.output.effort[0]-=.1;
      } else {
        last_stamp.store(static_cast<int64_t>(state.header.stamp.sec)*1000000000LL+state.header.stamp.nanosec);
      }
      publisher->publish(state);
    });
    runtime=std::make_unique<NativeBoundedHandRuntime>(*worker);
    executor.add_node(worker);executor.add_node(controller);
    spin=std::thread([this]() {executor.spin();});
    budget.start();
  }

  void TearDown() override
  {
    executor.cancel();
    if (spin.joinable()) {spin.join();}
    runtime.reset();executor.remove_node(worker);executor.remove_node(controller);
    timer.reset();publisher.reset();list.reset();worker.reset();controller.reset();
  }

  using State=control_msgs::msg::JointTrajectoryControllerState;

  void set_clock(int64_t stamp)
  {
    // The fixture models one simulation clock, not the host's adjustable wall clock.
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    if (rcl_set_ros_time_override(clock->get_clock_handle(),stamp)!=RCL_RET_OK) {
      throw std::runtime_error("could not set the test simulation clock");
    }
  }

  State current_state(int64_t stamp)
  {
    State s;
    s.header.stamp=rclcpp::Time(stamp,RCL_ROS_TIME);
    s.joint_names={"panda_finger_joint1","panda_finger_joint2"};
    const bool close=closed.load();
    const auto ref=close?.024:.035;
    s.reference.positions={ref,ref};s.reference.velocities={0.,0.};
    s.feedback.positions={ref+.001,ref+.001};s.feedback.velocities={0.,0.};
    s.error.positions={-.001,-.001};s.error.velocities={0.,0.};
    s.output.effort=std::vector<double>(2,-1.2+(close?-3.:0.));
    const auto count=++sample_count;
    const auto burst=speed_burst_after.load();
    if (burst>0 && count>=burst) {
      s.feedback.velocities[0]=.003;
      s.error.velocities[0]=-.003;
      s.output.effort[0]-=.012;
    }
    return s;
  }

  std::vector<double> measured(bool close) const
  {
    return {0.,-.785,0.,-2.356,0.,1.571,.785,close?.025:.036,close?.025:.036};
  }

  void simulated_terminal(const NativeBoundedHandRuntime::Prepared & cmd, bool close, uint8_t token)
  {
    runtime->before_hand_send(cmd,cmd.goal);
    rclcpp_action::GoalUUID id{};id.fill(token);
    runtime->accepted_hand(id);
    closed.store(close);
    runtime->verify_terminal(budget);
  }

  static constexpr int64_t scripted_epoch_ns=10000000000LL;

  void send_scripted_feedback(int64_t stamp)
  {
    publisher->publish(current_state(stamp));
    if (!publisher->wait_for_all_acked(100ms)) {throw std::runtime_error("scripted feedback was not delivered");}
    executor.spin_all(25ms);
  }

  NativeBoundedHandRuntime::Prepared prepare_scripted_open()
  {
    const auto end=std::chrono::steady_clock::now()+2s;
    while (!executor.is_spinning() || publisher->get_subscription_count()!=1) {
      if (std::chrono::steady_clock::now()>=end) {throw std::runtime_error("isolated transport fixture unavailable");}
      std::this_thread::sleep_for(2ms);
    }
    executor.cancel();
    spin.join();
    timer->cancel();
    set_clock(scripted_epoch_ns);
    send_scripted_feedback(scripted_epoch_ns);
    spin=std::thread([this] {executor.spin();});
    auto prepared=runtime->prepare(measured(false),.035,budget);
    executor.cancel();
    spin.join();
    return prepared;
  }

  std::future<void> begin_scripted_wait(const NativeBoundedHandRuntime::Prepared & prepared)
  {
    send_scripted_feedback(scripted_epoch_ns+1000000);
    auto wait=std::async(std::launch::async,[this,&prepared] {
        runtime->await_first_open_clock_alignment(prepared,prepared.goal,budget);
      });
    const auto end=std::chrono::steady_clock::now()+100ms;
    while (runtime->report().find("\"first_open_clock_alignment\"")==std::string::npos) {
      if (std::chrono::steady_clock::now()>=end || wait.wait_for(0ms)==std::future_status::ready) {
        throw std::runtime_error("no quarantined frame observed in the scripted wait");
      }
      std::this_thread::sleep_for(1ms);
    }
    return wait;
  }

  rclcpp::Node::SharedPtr controller,worker;
  rclcpp::Clock::SharedPtr clock;
  std::chrono::steady_clock::time_point epoch;
  std::unique_ptr<NativeBoundedHandRuntime> runtime;
  rclcpp::Publisher<State>::SharedPtr publisher;
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Service<ListControllers>::SharedPtr list;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::thread spin;
  std::atomic<bool> closed{false},wrong_interface{false},duplicate_changed{false};
  std::atomic<int64_t> last_stamp{0};
  std::atomic<int64_t> feedback_clock_offset_ns{0};
  std::atomic<int> sample_count{0},speed_burst_after{0};
  ComputationBudget budget;
};

TEST_F(NativeHandTransport, PreservesReservationWhileHeldAndRestoresOnlyAfterVerifiedZero)
{
  const auto close=runtime->prepare(measured(false),.024,budget);
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
  EXPECT_NO_THROW(simulated_terminal(close,true,1));
  EXPECT_THROW(runtime->finish(budget,true),std::runtime_error);
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
  const auto release=runtime->prepare(measured(true),.035,budget);
  EXPECT_NO_THROW(simulated_terminal(release,false,2));
  EXPECT_NO_THROW(runtime->finish(budget,true));
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),20.);
  EXPECT_NE(runtime->report().find("\"restoration_verified\":true"),std::string::npos);
}

TEST_F(NativeHandTransport, WrongClaimedInterfacePreventsChangingAnyClamp)
{
  wrong_interface=true;
  EXPECT_THROW(runtime->prepare(measured(false),.024,budget),std::runtime_error);
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),20.);
}

TEST_F(NativeHandTransport, ArmStopKeepsTheVerifiedOpenReservationWithoutRestoring)
{
  const auto open=runtime->prepare(measured(false),.035,budget);
  EXPECT_THROW(runtime->retain_for_arm_stop(),std::runtime_error);
  ASSERT_NO_THROW(simulated_terminal(open,false,1));
  ASSERT_NO_THROW(runtime->retain_for_arm_stop());
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
  EXPECT_NE(runtime->report().find("reservation_retained_for_arm_stop"),std::string::npos);
  EXPECT_NE(runtime->report().find("\"restoration_verified\":false"),std::string::npos);
}

TEST_F(NativeHandTransport, SameStampChangedTelemetryRefusesThePreparedCommand)
{
  const auto open=runtime->prepare(measured(false),.035,budget);
  duplicate_changed=true;
  const auto end=std::chrono::steady_clock::now()+500ms;
  while (std::chrono::steady_clock::now()<end) {
    try {runtime->check_live();} catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find("identical stamp"),std::string::npos);
      EXPECT_THROW(runtime->before_hand_send(open,open.goal),std::runtime_error);
      EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
      return;
    }
    std::this_thread::sleep_for(2ms);
  }
  FAIL() << "same-stamp changed telemetry did not close hand admission";
}

TEST_F(NativeHandTransport, CapturesFirstRejectedReleaseSampleWithoutPromotingFailure)
{
  const auto close=runtime->prepare(measured(false),.024,budget);
  ASSERT_NO_THROW(simulated_terminal(close,true,1));
  const auto release=runtime->prepare(measured(true),.035,budget);
  speed_burst_after=sample_count.load()+38;
  EXPECT_THROW(simulated_terminal(release,false,2),std::runtime_error);
  const auto report=runtime->report();
  EXPECT_NE(report.find("\"violation_masks\":[8,0]"),std::string::npos);
  EXPECT_NE(report.find("\"goal_uuid_hex\":\"02020202020202020202020202020202\""),std::string::npos);
  EXPECT_NE(report.find("\"rejected\":{\"stamp_ns\":"),std::string::npos);
  EXPECT_THROW(runtime->finish(budget,true),std::runtime_error);
  EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
}

TEST_F(NativeHandTransport, InitialOpenRequiresNewlyReceivedClockAlignedFeedback)
{
  const auto open=prepare_scripted_open();
  auto wait=begin_scripted_wait(open);
  set_clock(scripted_epoch_ns+2000000);
  send_scripted_feedback(scripted_epoch_ns+2000000);
  ASSERT_NO_THROW(wait.get());
  EXPECT_EQ(runtime->report().find("hand_command_dispatched"),std::string::npos);
  EXPECT_FALSE(budget.paused());
  ASSERT_NO_THROW(runtime->before_hand_send(open,open.goal));
  EXPECT_NE(runtime->report().find("\"admitted\":{\"stamp_ns\":10002000000"),std::string::npos);
}

TEST_F(NativeHandTransport, ClockCatchupAndDuplicateCannotAuthorizeInitialOpen)
{
  const auto open=prepare_scripted_open();
  auto wait=begin_scripted_wait(open);
  set_clock(scripted_epoch_ns+1000000);
  send_scripted_feedback(scripted_epoch_ns+1000000);
  EXPECT_THROW(wait.get(),std::runtime_error);
  EXPECT_THROW(runtime->before_hand_send(open,open.goal),std::runtime_error);
  EXPECT_EQ(runtime->report().find("hand_command_dispatched"),std::string::npos);
}

TEST_F(NativeHandTransport, InitialOpenWindowCannotBeReentered)
{
  const auto open=prepare_scripted_open();
  ASSERT_NO_THROW(runtime->await_first_open_clock_alignment(open,open.goal,budget));
  EXPECT_THROW(runtime->await_first_open_clock_alignment(open,open.goal,budget),std::runtime_error);
  EXPECT_EQ(runtime->report().find("hand_command_dispatched"),std::string::npos);
}

TEST_F(NativeHandTransport, FarFutureTelemetryStillRefusesLiveCheck)
{
  const auto open=runtime->prepare(measured(false),.035,budget);
  feedback_clock_offset_ns=700000000;
  const auto end=std::chrono::steady_clock::now()+500ms;
  while (std::chrono::steady_clock::now()<end) {
    try {runtime->check_live();} catch (const std::runtime_error & error) {
      EXPECT_NE(std::string(error.what()).find("far ahead of the simulation clock"),std::string::npos);
      EXPECT_THROW(runtime->before_hand_send(open,open.goal),std::runtime_error);
      EXPECT_DOUBLE_EQ(controller->get_parameter("gains.panda_finger_joint1.u_clamp_max").as_double(),17.);
      return;
    }
    std::this_thread::sleep_for(2ms);
  }
  FAIL() << "far-future telemetry did not trip the unchanged runtime boundary";
}
