#include "panda_manipulation_cpp/outside_branch_stage.hpp"
#include <gtest/gtest.h>

TEST(OutsideBranchStage, TargetIsUnitAndApproachBisectsVerticalAndPalmAxis)
{
  using namespace panda_manipulation_cpp;
  const auto msg=centered_stock_hand(.05016622692346573);
  ASSERT_EQ(msg.header.frame_id,"target_cube");
  const auto & p=msg.pose;
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  ASSERT_NEAR(q.norm(),1.,1e-12);
  EXPECT_EQ(p.orientation.w,0.);
  EXPECT_NEAR(p.position.x-.119/std::sqrt(2.),-.0073777916957790055,1e-12);
  const Eigen::Vector3d toward=q*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ();
  EXPECT_NEAR((toward.normalized()-outside_approach_axis()).norm(),0.,1e-12);
  EXPECT_THROW(centered_stock_hand(.044),std::invalid_argument);
  EXPECT_NEAR(centered_stock_hand(.05016622692346573,.06596215069293976).pose.position.z-p.position.z,
    .0044561558341231645,1e-12);
  EXPECT_THROW(centered_stock_hand(.05016622692346573,.04),std::invalid_argument);
  const auto pitched=centered_stock_hand(.05016622692346573,.06596215069293976,true).pose;
  EXPECT_NEAR(pitched.position.x,.0698184902995415,1e-12);
  EXPECT_NEAR(pitched.position.z,.09504038417388472,1e-12);
  EXPECT_NEAR(pitched.orientation.x,std::cos(M_PI/9),1e-12);
  EXPECT_NEAR(pitched.orientation.z,-std::sin(M_PI/9),1e-12);
  EXPECT_NEAR(outside_approach_axis(true).x(),-std::sin(M_PI/9),1e-12);
  EXPECT_THROW(centered_stock_hand(.05016622692346573,0.,true),std::invalid_argument);
  const auto branches=propose_hand_branches({.54+p.position.x,.10,.04+p.position.z,q.x(),q.y(),q.z(),q.w()},
    {-2.8973,-1.7628,-2.8973,-3.0718,-2.8973,-.0175,-2.8973},
    {2.8973,1.7628,2.8973,-.0698,2.8973,3.7525,2.8973});
  EXPECT_FALSE(branches.empty());
}

TEST(OutsideBranchStage, ReleaseRefinementPreservesOriginalSlots)
{
  using namespace panda_manipulation_cpp;
  const std::array<double,7> pose={.5767679153,-.3,.1296018628,std::cos(M_PI/8),0.,-std::sin(M_PI/8),0.};
  const std::array<double,7> lo={-2.8973,-1.7628,-2.8973,-3.0718,-2.8973,-.0175,-2.8973};
  const std::array<double,7> hi={2.8973,1.7628,2.8973,-.0698,2.8973,3.7525,2.8973};
  for (const auto & b:propose_hand_branches(pose,lo,hi)) {EXPECT_LT(b.wrist_index,9);}
  bool found=false;
  for (const auto & b:propose_release_midpoints(pose,lo,hi)) {
    ASSERT_GE(b.wrist_index,9);ASSERT_LT(b.wrist_index,17);
    EXPECT_NEAR(b.joints[6],lo[6]+(.15+.1*(b.wrist_index-9))*(hi[6]-lo[6]),1e-10);
    found|=b.wrist_index==13 && b.branch==2;
  }
  EXPECT_TRUE(found);
}
