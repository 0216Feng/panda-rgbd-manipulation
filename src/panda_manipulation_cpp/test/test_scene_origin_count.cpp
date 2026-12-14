#include "panda_manipulation_cpp/transfer_scene_permission.hpp"
#include "panda_manipulation_cpp/scene_origin_clock.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <chrono>
#include <initializer_list>
#include <thread>

TEST(SceneOriginGraph, SameNameIsNotServerMultiplicity)
{
  using namespace std::chrono_literals;
  using Service=std_srvs::srv::Trigger;
  auto context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
  rclcpp::NodeOptions options;options.context(context).use_global_arguments(false)
    .start_parameter_services(false).start_parameter_event_publisher(false);
  const std::string ns="/scene_origin_graph_fixture",endpoint=ns+"/probe";
  auto a=std::make_shared<rclcpp::Node>("provider",ns,options);
  auto b=std::make_shared<rclcpp::Node>("provider",ns,options);
  const auto callback=[](Service::Request::SharedPtr,Service::Response::SharedPtr){};
  const auto sees=[&](size_t n){
    const auto until=std::chrono::steady_clock::now()+3s;
    do {
      if(a->count_services(endpoint)==n) {return true;}
      std::this_thread::sleep_for(20ms);
    } while(std::chrono::steady_clock::now()<until);
    return false;
  };
  auto first=a->create_service<Service>(endpoint,callback);EXPECT_TRUE(sees(1));
  auto second=b->create_service<Service>(endpoint,callback);EXPECT_TRUE(sees(2));
  second.reset();EXPECT_TRUE(sees(1));
  first.reset();b.reset();a.reset();context->shutdown("graph fixture finished");
}

TEST(SceneOriginClock, WaitsForActualCatchupRatherThanAcceptingFutureState)
{
  using panda_manipulation_cpp::confirm_scene_origin_clock;
  const auto stamps={75080000000LL,75081000000LL,75083000000LL,75084000000LL};
  auto next=stamps.begin();
  const auto observed=confirm_scene_origin_clock(75084000000LL,75080000000LL,
    [&]() -> std::optional<std::int64_t> {
      if (next==stamps.end()) {return std::nullopt;}
      return *next++;
    });
  ASSERT_TRUE(observed);
  EXPECT_EQ(*observed,75084000000LL);
  EXPECT_EQ(next,stamps.end());
}

TEST(SceneOriginClock, RefusesTimeoutAndObservedRegression)
{
  using panda_manipulation_cpp::confirm_scene_origin_clock;
  EXPECT_FALSE(confirm_scene_origin_clock(104,100,[] {return std::optional<std::int64_t>{};}));
  const auto stamps={101,100,104};
  auto next=stamps.begin();
  EXPECT_FALSE(confirm_scene_origin_clock(104,100,[&]() -> std::optional<std::int64_t> {return *next++;}));
  EXPECT_EQ(next,stamps.end()-1);
}

TEST(TransferScenePermission, SerializedDefaultDenyDoesNotRequireAnExplicitEntry)
{
  using collision_detection::AllowedCollisionMatrix;
  moveit_msgs::msg::AllowedCollisionMatrix message;
  message.entry_names={"table","target_cube","panda_leftfinger"};
  message.entry_values.resize(3);
  message.entry_values[0].enabled={false,false,false};
  message.entry_values[1].enabled={false,false,true};
  message.entry_values[2].enabled={false,true,false};
  const AllowedCollisionMatrix matrix(message);
  auto type=collision_detection::AllowedCollision::NEVER;
  EXPECT_FALSE(matrix.getEntry("table","target_cube",type));
  EXPECT_TRUE(panda_manipulation_cpp::transfer_support_contact_forbidden(matrix));
}

TEST(TransferScenePermission, RejectsExplicitAndDefaultAllowances)
{
  collision_detection::AllowedCollisionMatrix matrix;
  matrix.setEntry("table","target_cube",true);
  EXPECT_FALSE(panda_manipulation_cpp::transfer_support_contact_forbidden(matrix));
  matrix.removeEntry("table","target_cube");
  matrix.setDefaultEntry("target_cube",true);
  EXPECT_FALSE(panda_manipulation_cpp::transfer_support_contact_forbidden(matrix));
  matrix.setEntry("table","target_cube",false);
  EXPECT_TRUE(panda_manipulation_cpp::transfer_support_contact_forbidden(matrix));
}

TEST(TransferScenePermission, RejectsConditionalAllowance)
{
  collision_detection::AllowedCollisionMatrix matrix;
  collision_detection::DecideContactFn condition=[](collision_detection::Contact&) {return false;};
  matrix.setEntry("table","target_cube",condition);
  EXPECT_FALSE(panda_manipulation_cpp::transfer_support_contact_forbidden(matrix));
}
