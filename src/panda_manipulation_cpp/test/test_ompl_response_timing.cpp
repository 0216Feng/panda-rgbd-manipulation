#include "panda_manipulation_cpp/ompl_response_timing.hpp"
#include "panda_manipulation_cpp/private_orientation_space.hpp"
#include "panda_manipulation_cpp/private_transfer_response.hpp"
#include "panda_manipulation_cpp/nominal_timing_retry.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace panda_manipulation_cpp;

TEST(NominalTimingRetry,TagOnlyDelegateFailureWithAPath)
{
  using Codes=moveit_msgs::msg::MoveItErrorCodes;
  Codes value;value.val=Codes::FAILURE;
  tag_timing_failure(value,false);EXPECT_TRUE(value.source.empty());
  tag_timing_failure(value,true);EXPECT_EQ(value.source,nominal_timing_failure_source);
  value=Codes();value.val=Codes::INVALID_MOTION_PLAN;
  tag_timing_failure(value,true);EXPECT_TRUE(value.source.empty());
}

TEST(NominalTimingRetry,RequireTypedNominalSparseFailureAndOriginalRemainingBudget)
{
  using Codes=moveit_msgs::msg::MoveItErrorCodes;
  Codes value;value.val=Codes::FAILURE;
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"APPROACH_WORLD","ATTACHED_TRANSFER",true,value,2.),0.);
  tag_timing_failure(value,true);
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"APPROACH_WORLD","ATTACHED_TRANSFER",true,value,2.),2.);
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(false,"APPROACH_WORLD","ATTACHED_TRANSFER",true,value,2.),0.);
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"ATTACHED_TRANSFER","ATTACHED_TRANSFER",true,value,2.),0.);
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"APPROACH_WORLD","ATTACHED_DESCENT",true,value,2.),0.);
  EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"APPROACH_WORLD","ATTACHED_TRANSFER",false,value,2.),0.);
  for (double budget : {.15,0.,-.1,5.1,std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_DOUBLE_EQ(nominal_timing_retry_budget(true,"APPROACH_WORLD","ATTACHED_TRANSFER",true,value,budget),0.);
  }
}

class OmplResponseTimingTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {if (!rclcpp::ok()) {rclcpp::init(0,nullptr);}}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  rclcpp::Node::SharedPtr node()
  {
    auto result=std::make_shared<rclcpp::Node>("timing_contract_test");
    result->declare_parameter("ompl.totg.path_tolerance",arm_timing_path_tolerance);
    result->declare_parameter("ompl.totg.resample_dt",arm_timing_resample_dt);
    result->declare_parameter("ompl.totg.min_angle_change",arm_timing_min_angle);
    result->declare_parameter("ompl.response_adapters",strict_ompl_response_adapters);
    result->declare_parameter("ompl.panda_arm.longest_valid_segment_fraction",ompl_edge_fraction_limit);
    return result;
  }
};

TEST_F(OmplResponseTimingTest,AcceptsStrictProfileWithoutWritingParameters)
{
  auto value=node();const auto before=value->get_parameter("ompl.response_adapters");
  const auto report=verify_ompl_response_timing(*value);
  EXPECT_DOUBLE_EQ(report.path_tolerance,0.00001);EXPECT_DOUBLE_EQ(report.resample_dt,0.02);
  EXPECT_DOUBLE_EQ(report.min_angle_change,0.000001);EXPECT_FALSE(report.display);
  EXPECT_EQ(value->get_parameter("ompl.response_adapters"),before);
}
TEST_F(OmplResponseTimingTest,AcceptsDisplayOnlyAfterBothValidationPasses)
{
  auto value=node();auto adapters=strict_ompl_response_adapters;
  adapters.push_back("default_planning_response_adapters/DisplayMotionPath");
  value->set_parameter(rclcpp::Parameter("ompl.response_adapters",adapters));
  EXPECT_TRUE(verify_ompl_response_timing(*value).display);
}
TEST_F(OmplResponseTimingTest,RejectsLegacyToleranceAndDynamicChanges)
{
  for (const auto * key : {"ompl.totg.path_tolerance","ompl.totg.resample_dt","ompl.totg.min_angle_change"}) {
    auto value=node();value->set_parameter(rclcpp::Parameter(key,0.1));
    EXPECT_THROW(verify_ompl_response_timing(*value),std::invalid_argument);
  }
}
TEST_F(OmplResponseTimingTest,RejectsNonfiniteValues)
{
  auto value=node();value->set_parameter(rclcpp::Parameter("ompl.totg.path_tolerance",std::numeric_limits<double>::quiet_NaN()));
  EXPECT_THROW(verify_ompl_response_timing(*value),std::invalid_argument);
}
TEST_F(OmplResponseTimingTest,RejectsMissingPreValidation)
{
  auto value=node();auto adapters=strict_ompl_response_adapters;adapters.erase(adapters.begin());
  value->set_parameter(rclcpp::Parameter("ompl.response_adapters",adapters));
  EXPECT_THROW(verify_ompl_response_timing(*value),std::invalid_argument);
}
TEST_F(OmplResponseTimingTest,RejectsMissingParameters)
{
  auto value=std::make_shared<rclcpp::Node>("missing_timing_contract");
  EXPECT_THROW(verify_ompl_response_timing(*value),std::exception);
}
TEST_F(OmplResponseTimingTest,RejectsCoarseEdgeResolutionAndPreservesStricterValues)
{
  auto value=node();value->set_parameter(rclcpp::Parameter("ompl.panda_arm.longest_valid_segment_fraction",0.001));
  EXPECT_THROW(verify_ompl_response_timing(*value),std::invalid_argument);
  value->set_parameter(rclcpp::Parameter("ompl.panda_arm.longest_valid_segment_fraction",0.00001));
  EXPECT_DOUBLE_EQ(verify_ompl_response_timing(*value).edge_fraction,0.00001);
}
TEST_F(OmplResponseTimingTest,VerifiesActualManagerConfigurationStrings)
{
  EXPECT_DOUBLE_EQ(verify_ompl_manager_edge_fraction("0.000100",0.0001),0.0001);
  EXPECT_DOUBLE_EQ(verify_ompl_manager_edge_fraction("1e-5",0.0001),0.00001);
}
TEST_F(OmplResponseTimingTest,RejectsInvalidOrCoarseManagerSettings)
{
  for (const auto * text : {"0.001","0","-1","nan","inf","0.0001garbage","invalid"}) {
    EXPECT_THROW(verify_ompl_manager_edge_fraction(text,0.0001),std::exception);
  }
}

TEST_F(OmplResponseTimingTest,PrivateOrientationDefaultsToJointSpaceBeforeManagerCreation)
{
  auto value=node();declare_private_orientation_space(*value);
  EXPECT_TRUE(value->get_parameter(private_orientation_space_parameter).as_bool());
  EXPECT_NO_THROW(verify_private_orientation_parameter(*value));
}
TEST_F(OmplResponseTimingTest,PrivateOrientationDoesNotOverwriteExplicitFalseButRefusesIt)
{
  auto value=node();value->declare_parameter(private_orientation_space_parameter,false);
  declare_private_orientation_space(*value);
  EXPECT_FALSE(value->get_parameter(private_orientation_space_parameter).as_bool());
  EXPECT_THROW(verify_private_orientation_parameter(*value),std::exception);
}
TEST_F(OmplResponseTimingTest,PrivateOrientationUsesTheSameBooleanParserAsOmpl)
{
  EXPECT_EQ(verify_private_orientation_manager({{"enforce_joint_model_state_space","1"}}),"1");
  EXPECT_NO_THROW(verify_private_orientation_manager({{"enforce_joint_model_state_space","1"},
    {"enforce_constrained_state_space","0"}}));
  for (const auto * value : {"0","true","false","invalid",""}) {
    EXPECT_THROW(verify_private_orientation_manager({{"enforce_joint_model_state_space",value}}),std::exception);
  }
}
TEST_F(OmplResponseTimingTest,PrivateOrientationRejectsMissingOrOverriddenManagerConfiguration)
{
  EXPECT_THROW(verify_private_orientation_manager({}),std::exception);
  EXPECT_THROW(verify_private_orientation_manager({{"enforce_joint_model_state_space","1"},
    {"enforce_constrained_state_space","1"}}),std::exception);
}

namespace
{
moveit_msgs::msg::MotionPlanRequest sparse_transfer_request()
{
  moveit_msgs::msg::MotionPlanRequest request;
  request.group_name="panda_arm";request.planner_id="RRTConnectkConfigDefault";
  request.goal_constraints.resize(1);
  auto & joints=request.goal_constraints.front().joint_constraints;
  joints.resize(7);
  for (std::size_t i=0;i<joints.size();++i) {joints[i].joint_name="panda_joint"+std::to_string(i+1);}
  request.path_constraints.name="gravity_preserving_loaded_transfer_v1";
  auto & orientation=request.path_constraints.orientation_constraints.emplace_back();
  orientation.header.frame_id="panda_link0";orientation.link_name="panda_hand";
  orientation.parameterization=moveit_msgs::msg::OrientationConstraint::ROTATION_VECTOR;
  return request;
}
}  // namespace

TEST(PrivateSparseTransfer,RequiresExplicitOptInAndTheLoadedTransferPhase)
{
  const auto request=sparse_transfer_request();
  EXPECT_TRUE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
  EXPECT_FALSE(use_sparse_transfer_response(false,"ATTACHED_TRANSFER",request));
  for (const auto * phase : {"ATTACHED_LIFT","ATTACHED_DESCENT","APPROACH_WORLD","FINISHED_WORLD"}) {
    EXPECT_FALSE(use_sparse_transfer_response(true,phase,request));
  }
}

TEST(PrivateSparseTransfer,DoesNotAlterOtherPlannersOrConstraintTypes)
{
  auto request=sparse_transfer_request();
  request.planner_id="PRMkConfigDefault";
  EXPECT_FALSE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
  request=sparse_transfer_request();request.path_constraints.orientation_constraints.clear();
  EXPECT_FALSE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
  request=sparse_transfer_request();request.path_constraints.position_constraints.resize(1);
  EXPECT_FALSE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
  request=sparse_transfer_request();request.goal_constraints.front().joint_constraints.front().joint_name="panda_joint7";
  EXPECT_FALSE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
  request=sparse_transfer_request();request.goal_constraints.front().orientation_constraints.resize(1);
  EXPECT_FALSE(use_sparse_transfer_response(true,"ATTACHED_TRANSFER",request));
}

TEST(PrivateSparseTransfer,CloneChangesOnlyReturnedPathInterpolation)
{
  const std::map<std::string,std::string> baseline{{"type","geometric::RRTConnect"},{"range","0"},
    {"longest_valid_segment_fraction","0.0001"},{"enforce_joint_model_state_space","1"}};
  auto sparse=sparse_transfer_settings(baseline);
  EXPECT_EQ(sparse.at("interpolate"),"0");
  sparse.erase("interpolate");EXPECT_EQ(sparse,baseline);
  EXPECT_THROW(sparse_transfer_settings({{"type","geometric::PRM"}}),std::invalid_argument);
}

TEST(PrivateSparseTransfer,CorridorCannotReplaceOtherManagersOrRunWithoutSparseScope)
{
  EXPECT_NO_THROW(require_private_corridor_opt_in(true,{stock_ompl_plugin}));
  EXPECT_THROW(require_private_corridor_opt_in(false,{stock_ompl_plugin}),std::invalid_argument);
  EXPECT_THROW(require_private_corridor_opt_in(true,{private_corridor_plugin}),std::invalid_argument);
  EXPECT_THROW(require_private_corridor_opt_in(true,{stock_ompl_plugin,private_corridor_plugin}),std::invalid_argument);
}

TEST(PrivateSparseTransfer,BoundedJointAndCorridorOptionsAreExclusiveAndGuarded)
{
  EXPECT_STREQ(private_transfer_search_plugin(true,false,true,{stock_ompl_plugin}),private_bounded_joint_plugin);
  EXPECT_STREQ(private_transfer_search_plugin(true,true,false,{stock_ompl_plugin}),private_corridor_plugin);
  EXPECT_THROW(private_transfer_search_plugin(true,true,true,{stock_ompl_plugin}),std::invalid_argument);
  EXPECT_THROW(private_transfer_search_plugin(false,false,true,{stock_ompl_plugin}),std::invalid_argument);
  EXPECT_THROW(private_transfer_search_plugin(true,false,true,{private_corridor_plugin}),std::invalid_argument);
}

TEST(PrivateSparseTransfer,SampleLimitIsScopedAndWallBudgetAlwaysWins)
{
  EXPECT_EQ(private_path_limit(4096,false,true),PrivatePathLimit::none);
  EXPECT_EQ(private_path_limit(4097,false,true),PrivatePathLimit::transfer_samples);
  EXPECT_EQ(private_path_limit(4097,false,false),PrivatePathLimit::budget);
  EXPECT_EQ(private_path_limit(4097,true,true),PrivatePathLimit::budget);
  EXPECT_EQ(private_path_limit(1,true,true),PrivatePathLimit::budget);
}

TEST(PrivateSparseTransfer,ShorteningIsOnlyForOverlongPathsAndUsesOriginalTime)
{
  EXPECT_DOUBLE_EQ(private_shortening_allowance(4.5,4.),0.);
  EXPECT_DOUBLE_EQ(private_shortening_allowance(5.2,.15),0.);
  EXPECT_DOUBLE_EQ(private_shortening_allowance(5.2,.25),.10);
  EXPECT_DOUBLE_EQ(private_shortening_allowance(5.2,4.),.60);
  EXPECT_DOUBLE_EQ(private_shortening_allowance(std::numeric_limits<double>::infinity(),4.),0.);
  EXPECT_TRUE(private_path_is_shorter(4.4,5.2));
  EXPECT_FALSE(private_path_is_shorter(5.2,5.2));
  EXPECT_FALSE(private_path_is_shorter(5.3,5.2));
  EXPECT_FALSE(private_path_is_shorter(0.,5.2));
}

TEST(OmplResponseTiming, SegmentTimeProxyRanksByJointVelocityNotLength)
{
  using panda_manipulation_cpp::private_joint_segment_time_proxy;
  const std::array<double,7> start{};
  const std::array<double,7> slow_move{.2,0.,0.,0.,0.,0.,0.};
  const std::array<double,7> faster_move{0.,.6,0.,0.,0.,0.,0.};
  std::array<double,7> limits{.05,.3,.1,.1,.1,.1,.1};
  EXPECT_DOUBLE_EQ(private_joint_segment_time_proxy(start.data(),slow_move.data(),limits),4.);
  EXPECT_DOUBLE_EQ(private_joint_segment_time_proxy(start.data(),faster_move.data(),limits),2.);
  limits[0]=0.;
  EXPECT_THROW(private_joint_segment_time_proxy(start.data(),slow_move.data(),limits),std::invalid_argument);
}
