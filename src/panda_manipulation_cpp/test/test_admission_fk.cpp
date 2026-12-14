#include "panda_manipulation_cpp/admission_fk.hpp"
#include <gtest/gtest.h>

namespace {
std::string model() {
  std::string s="<robot name='fixture'><link name='panda_link0'/>";
  for (int i=1;i<=7;++i) {
    const auto n=std::to_string(i);
    s+="<link name='panda_link"+n+"'/><joint name='panda_joint"+n+"' type='revolute'><parent link='panda_link"+
      std::to_string(i-1)+"'/><child link='panda_link"+n+"'/><axis xyz='0 0 1'/><limit lower='-3' upper='3' effort='1' velocity='1'/></joint>";
  }
  return s+"<link name='panda_hand'/><joint name='mount' type='fixed'><parent link='panda_link7'/><child link='panda_hand'/>"
    "<origin xyz='0 0 0.4'/></joint></robot>";
}
std::string witness(const std::string & pose,int stamp=7) {
  return R"({"joint_state":{"stamp_ns":7,"positions":[0,0,0,0,0,0,0,0,0]},"endpoint_fk":{"policy":"measured_panda_hand_fk_v1","link":"panda_hand","frame_id":"panda_link0","joint_stamp_ns":)"
    +std::to_string(stamp)+",\"moveit_pose\":"+pose+"}}";
}
}
TEST(AdmissionFk, VerifiesTransformInBaseFrameWithEitherQuaternionSign) {
  auto e=panda_manipulation_cpp::check_admission_fk(witness("[0,0,0.4,0,0,0,-1]"),model());
  EXPECT_NEAR(e[0],0.,1e-12);EXPECT_NEAR(e[1],0.,1e-12);
}
TEST(AdmissionFk, RejectsMovedGoalWrongStampAndInvalidRotation) {
  for(const auto & s:{witness("[0,0,0.4001,0,0,0,1]"),witness("[0,0,0.4,0,0,0,1]",8),
                      witness("[0,0,0.4,0,0,0,0]"),witness("[0,0,0.4,1,0,0,0]")}) {
    EXPECT_THROW(panda_manipulation_cpp::check_admission_fk(s,model()),std::runtime_error);
  }
}
