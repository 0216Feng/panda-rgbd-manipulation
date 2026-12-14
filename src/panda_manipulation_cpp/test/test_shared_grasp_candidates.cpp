#include "panda_manipulation_cpp/shared_grasp_candidates.hpp"
#include <gtest/gtest.h>
#include "panda_manipulation_cpp/shared_nominal_geometry.hpp"
#include "panda_manipulation_cpp/controlled_target_snapshot.hpp"
#include "panda_manipulation_cpp/grasp_selection_bias.hpp"

#include <limits>

TEST(GraspSelectionBias, FrozenFamiliesHaveFiniteSeparateCosts)
{
  geometry_msgs::msg::Quaternion q;
  q.x=1.;q.w=0.;
  EXPECT_DOUBLE_EQ(panda_manipulation_cpp::grasp_pose_bias(q).cost,0.);
  q.x=std::cos(10.*3.141592653589793/180.);
  q.z=std::sin(10.*3.141592653589793/180.);
  EXPECT_DOUBLE_EQ(panda_manipulation_cpp::grasp_pose_bias(q).cost,1000.);
  q.z=-q.z;
  EXPECT_DOUBLE_EQ(panda_manipulation_cpp::grasp_pose_bias(q).cost,1000.);
}

TEST(GraspSelectionBias, MalformedAndUnfrozenFamiliesFailClosed)
{
  geometry_msgs::msg::Quaternion q;
  EXPECT_THROW(panda_manipulation_cpp::grasp_pose_bias(q),std::invalid_argument);
  q.w=1.;
  EXPECT_THROW(panda_manipulation_cpp::grasp_pose_bias(q),std::invalid_argument);
  q.x=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(panda_manipulation_cpp::grasp_pose_bias(q),std::invalid_argument);
}

TEST(GraspSelectionBias, PolicyAndCostCannotSilentlyChange)
{
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_grasp_bias_policy("none",1000.));
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_grasp_bias_policy("upright_cost_bias_v1",1000.));
  EXPECT_THROW(panda_manipulation_cpp::validate_grasp_bias_policy("unknown",1000.),std::invalid_argument);
  EXPECT_THROW(panda_manipulation_cpp::validate_grasp_bias_policy("upright_cost_bias_v1",999.),std::invalid_argument);
}

namespace
{
std::vector<std::string> ids()
{
  std::vector<std::string> result;
  for (int index = 0; index < 24; ++index) {result.push_back("candidate_" + std::to_string(index));}
  return result;
}

std::vector<double> values()
{
  std::vector<double> result;
  for (int index = 0; index < 24; ++index) {
    result.insert(result.end(), {0.0, 0.0, 0.115, 1.0, 0.0, 0.0, 0.0});
  }
  return result;
}
}  // namespace

TEST(SharedGraspCandidates, ExactLiteralPosesAndObjectFrameSurviveReadback)
{
  const auto poses = panda_manipulation_cpp::shared_grasp_candidates(ids(), values());
  ASSERT_EQ(poses.size(), 24u);
  for (const auto & pose : poses) {
    EXPECT_EQ(pose.header.frame_id, "target_cube");
    EXPECT_DOUBLE_EQ(pose.pose.position.z, 0.115);
    EXPECT_DOUBLE_EQ(pose.pose.orientation.x, 1.0);
  }
}

TEST(SharedGraspCandidates, InventoryAndIdentityFailClosed)
{
  auto names = ids();
  names.pop_back();
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(names, values()), std::invalid_argument);
  names = ids();
  names[1] = names[0];
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(names, values()), std::invalid_argument);
  names = ids();
  names[0] = "";
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(names, values()), std::invalid_argument);
  auto poses = values();
  poses.pop_back();
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(ids(), poses), std::invalid_argument);
}

TEST(SharedNominalGeometry, ExactValuesAreRequiredWithoutMutatingInput)
{
  const std::vector<double> values{.115, .08, .03, .12, .09, .12, .12, .005, 1.};
  const auto before = values;
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_nominal_geometry(values));
  EXPECT_EQ(values, before);
  for (std::size_t i = 0; i < values.size(); ++i) {
    auto changed = values;
    changed[i] += .001;
    EXPECT_THROW(panda_manipulation_cpp::validate_nominal_geometry(changed), std::invalid_argument);
  }
}

TEST(SharedNominalGeometry, MissingAndNonfiniteValuesFailClosed)
{
  EXPECT_THROW(panda_manipulation_cpp::validate_nominal_geometry({}), std::invalid_argument);
  auto changed = std::vector<double>{.115, .08, .03, .12, .09, .12, .12, .005, 1.};
  changed[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(panda_manipulation_cpp::validate_nominal_geometry(changed), std::invalid_argument);
}

TEST(ControlledTarget, ExactPositionAndNonFreshProvenanceAreRequired)
{
  const std::string sample=R"({"frame_id":"panda_link0","position":{"x":0.52,"y":0,"z":0.04}})";
  std::string text=R"({"snapshot_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","body":{"policy":"controlled_rgbd_target_snapshot_v1","source":"captured_rgbd_markerless","fresh_detection_claimed":false,"selected_pose":)"+sample+",\"samples\":[";
  for (int i=0;i<10;++i) {if(i)text+=','; text+="{\"pose\":"+sample+"}";}
  text+="]}}";
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_controlled_target(text,{.52,0.,.04}));
  EXPECT_THROW(panda_manipulation_cpp::validate_controlled_target(text,{.53,0.,.04}),std::invalid_argument);
  auto fresh=text;
  fresh.replace(fresh.find("false"),5,"true");
  EXPECT_THROW(panda_manipulation_cpp::validate_controlled_target(fresh,{.52,0.,.04}),std::invalid_argument);
  EXPECT_THROW(panda_manipulation_cpp::validate_controlled_target("{}",{.52,0.,.04}),std::invalid_argument);
}

TEST(ControlledTarget, CapturedLongDecimalsRoundTripExactly)
{
  const std::string sample=R"({"frame_id":"panda_link0","position":{"x":0.5221169283758754,"y":-0.042185333820399684,"z":0.04054959058692234}})";
  std::string text=R"({"snapshot_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","body":{"policy":"controlled_rgbd_target_snapshot_v1","source":"captured_rgbd_markerless","fresh_detection_claimed":false,"selected_pose":)"+sample+",\"samples\":[";
  for (int i=0;i<10;++i) {if(i)text+=',';text+="{\"pose\":"+sample+"}";}
  text+="]}}";
  const std::vector<double> original{
    0x1.0b52e8f81fed9p-1, -0x1.59950ea424880p-5, 0x1.4c2ea7adfc134p-5};
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_controlled_target(text,original));
  for (std::size_t axis=0;axis<original.size();++axis) {
    for (const double direction : {std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}) {
      auto adjacent=original;
      adjacent[axis]=std::nextafter(original[axis],direction);
      EXPECT_NE(adjacent[axis],original[axis]);
      EXPECT_THROW(panda_manipulation_cpp::validate_controlled_target(text,adjacent),std::invalid_argument);
    }
  }
}

TEST(ControlledTarget, LastObservationMustStillMatchTheExactSelectedPose)
{
  const std::string original=R"({"frame_id":"panda_link0","position":{"x":0.5221169283758754,"y":-0.042185333820399684,"z":0.04054959058692234}})";
  const std::string adjacent=R"({"frame_id":"panda_link0","position":{"x":0.5221169283758754,"y":-0.04218533382039968,"z":0.04054959058692234}})";
  std::string text=R"({"snapshot_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","body":{"policy":"controlled_rgbd_target_snapshot_v1","source":"captured_rgbd_markerless","fresh_detection_claimed":false,"selected_pose":)"+original+",\"samples\":[";
  for (int i=0;i<10;++i) {if(i)text+=',';text+="{\"pose\":"+(i==9?adjacent:original)+"}";}
  text+="]}}";
  EXPECT_THROW(panda_manipulation_cpp::validate_controlled_target(text,
    {0x1.0b52e8f81fed9p-1,-0x1.59950ea424880p-5,0x1.4c2ea7adfc134p-5}),std::invalid_argument);
}

TEST(SharedGraspCandidates, NonfiniteGeometryAndInvalidQuaternionFailClosed)
{
  for (const auto invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    for (std::size_t index = 0; index < 7; ++index) {
      auto poses = values();
      poses[index] = invalid;
      EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(ids(), poses), std::invalid_argument);
    }
  }
  auto poses = values();
  poses[3] = 0.0;
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(ids(), poses), std::invalid_argument);
  poses = values();
  poses[2] = 0.04;
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(ids(), poses), std::invalid_argument);
  poses = values();
  poses[0] = 0.10;
  EXPECT_THROW(panda_manipulation_cpp::shared_grasp_candidates(ids(), poses), std::invalid_argument);
}
