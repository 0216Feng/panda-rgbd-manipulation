#include "panda_manipulation_cpp/payload_calibration.hpp"
#include "panda_manipulation_cpp/postplan_hold.hpp"
#include "panda_manipulation_cpp/grasp_contact_surfaces.hpp"
#include <gtest/gtest.h>

TEST(PayloadContactSurfaces, EachProfileRequiresItsExactOpposedNames)
{
  using namespace panda_manipulation_cpp;
  auto stock = grasp_contact_surfaces(false);
  auto pads = grasp_contact_surfaces(true);
  EXPECT_EQ(grasp_contact_side(target_contact_surface, stock[0], false), 0);
  EXPECT_EQ(grasp_contact_side(pads[1], target_contact_surface, true), 1);
  EXPECT_EQ(grasp_contact_side(target_contact_surface, stock[1], true), -1);
  EXPECT_EQ(grasp_contact_side(pads[0], "table", true), -1);
  EXPECT_EQ(grasp_contact_side(target_contact_surface, pads[0], false), -1);
}
#include "panda_manipulation_cpp/measured_fk_sampling.hpp"
#include "panda_manipulation_cpp/payload_settling.hpp"
#include "panda_manipulation_cpp/payload_settling_reset.hpp"
#include "panda_manipulation_cpp/calibration_refresh.hpp"
#include <tf2_eigen/tf2_eigen.hpp>
#include <limits>

using panda_manipulation_cpp::calibrated_attachment;
namespace
{
geometry_msgs::msg::Pose pose(double z)
{
  geometry_msgs::msg::Pose value;
  value.orientation.w = 1.;
  value.position.z = z;
  return value;
}

TEST(CalibrationRefresh, OnlyTypedGeometricRejectionRefreshesOnceInOriginalBudget)
{
  double now=0.;panda_manipulation_cpp::ComputationBudget budget([&](){return now;});budget.start();
  int planned=0,discarded=0;
  const int result=panda_manipulation_cpp::plan_with_calibration_refresh(budget,[&](){
      ++planned;now+=3.;if (planned==1) {throw panda_manipulation_cpp::CalibrationPoseStabilityRejection();} return 7;
    },[&](double remaining){++discarded;EXPECT_DOUBLE_EQ(remaining,37.);now+=2.;});
  EXPECT_EQ(result,7);EXPECT_EQ(planned,2);EXPECT_EQ(discarded,1);
  EXPECT_DOUBLE_EQ(budget.check(),32.);
}

TEST(PostplanHold, RefusalFrameSurvivesLaterHealthyCallbacks)
{
  struct Name {std::string name;};
  struct Contact {Name collision1,collision2;};
  std::vector<Contact> contacts{{{"target"},{"right"}}};
  panda_manipulation_cpp::PostplanLossWitness witness;
  witness.observe(contacts,1.,12,99,true,true,false);
  EXPECT_FALSE(witness.last());
  witness.observe(contacts,1.01,12,100,false,true,false);
  contacts[0].collision2.name="changed";
  witness.observe(contacts,1.02,12,101,true,true,false);
  ASSERT_TRUE(witness.last());const auto & lost=*witness.last();
  EXPECT_EQ(lost.sequence,2u);EXPECT_DOUBLE_EQ(lost.receipt,1.01);
  EXPECT_EQ(lost.nanosec,100u);EXPECT_EQ(lost.count,1u);
  ASSERT_EQ(lost.pairs.size(),1u);EXPECT_EQ(lost.pairs.front().second,"right");
  contacts.resize(40,contacts.front());
  witness.observe(contacts,1.03,12,102,true,true,true);
  EXPECT_EQ(witness.last()->count,40u);EXPECT_EQ(witness.last()->pairs.size(),32u);
  contacts.clear();
  witness.observe(contacts,1.04,12,103,false,false,false);
  EXPECT_EQ(witness.last()->count,0u);EXPECT_TRUE(witness.last()->pairs.empty());
}

TEST(PostplanHold, MovingFingerNeedsNewBilateralStationarySamples)
{
  using namespace panda_manipulation_cpp;
  RecoveryHandFeedback ref{panda_start_joint_names(),std::vector<double>(9,0.),std::vector<double>(9,0.),.001,.002};
  ref.positions[7]=ref.positions[8]=.0251;
  RecoveryPoseSample obj{1,1.,{"world",pose(.79)}};
  const PostplanObservation initial{1010000000,1.01,1.011,1.009,true,true,{2,1.008,obj.pose},ref};
  auto moving=initial;moving.feedback.velocities[7]=-.004469;moving.feedback.positions[7]-=.000065;
  PostplanHold window(1.005,ref,obj);
  EXPECT_FALSE(window.observe(moving));EXPECT_FALSE(window.observe(moving));
  auto next=initial;next.stamp_ns+=5000000;next.received+=.005;next.checked+=.005;
  EXPECT_FALSE(window.observe(next));EXPECT_FALSE(window.observe(next));
  auto last=next;last.stamp_ns+=11000000;last.received+=.011;last.checked+=.011;
  EXPECT_FALSE(window.observe(last)); // Sensor pair has not advanced.
  last.stamp_ns+=1000000;last.received+=.001;last.checked+=.001;
  last.object.sequence++;last.object.received_monotonic_s+=.015;last.contact_received+=.015;
  EXPECT_TRUE(window.observe(last));
  for (int i=0;i<6;++i) {
    PostplanHold reject(1.005,ref,obj);auto bad=initial;
    if (i==0) {bad.right=false;}
    if (i==1) {bad.checked+=.15;}
    if (i==2) {bad.feedback.positions[7]+=.0002;}
    if (i==3) {bad.object.pose.pose.position.x+=.003;}
    if (i==4) {bad.feedback.velocities[0]=.021;}
    if (i==5) {bad.feedback.velocities[7]=std::numeric_limits<double>::quiet_NaN();}
    EXPECT_ANY_THROW(reject.observe(bad));
  }
}

TEST(CalibrationRefresh, SecondDriftAndUntypedFailuresCannotBecomeUnboundedRetry)
{
  double now=0.;panda_manipulation_cpp::ComputationBudget budget([&](){return now;});budget.start();
  int calls=0,discards=0;
  EXPECT_THROW(panda_manipulation_cpp::plan_with_calibration_refresh(budget,[&]()->int{
    ++calls;throw panda_manipulation_cpp::CalibrationPoseStabilityRejection();},[&](double){++discards;}),
    panda_manipulation_cpp::CalibrationPoseStabilityRejection);
  EXPECT_EQ(calls,2);EXPECT_EQ(discards,1);
  calls=discards=0;
  EXPECT_THROW(panda_manipulation_cpp::plan_with_calibration_refresh(budget,[&]()->int{
    ++calls;throw std::invalid_argument("stale feedback");},[&](double){++discards;}),std::invalid_argument);
  EXPECT_EQ(calls,1);EXPECT_EQ(discards,0);
}

TEST(CalibrationRefresh, ExhaustedBudgetNeverDiscardsOrRestarts)
{
  double now=0.;panda_manipulation_cpp::ComputationBudget budget([&](){return now;});budget.start();
  int discards=0;
  EXPECT_THROW(panda_manipulation_cpp::plan_with_calibration_refresh(budget,[&]()->int{
    now=40.;throw panda_manipulation_cpp::CalibrationPoseStabilityRejection();},[&](double){++discards;}),std::runtime_error);
  EXPECT_EQ(discards,0);EXPECT_TRUE(budget.exhausted());
}

TEST(CalibrationRefresh, FreshStationaryFeedbackCannotHideRobotDriftAcrossRefresh)
{
  panda_manipulation_cpp::RecoveryHandFeedback value;
  value.joint_names=panda_manipulation_cpp::panda_start_joint_names();
  value.positions=std::vector<double>(9,0.);value.positions[7]=value.positions[8]=.024;
  value.velocities=std::vector<double>(9,0.);value.header_age_s=value.receipt_age_s=.01;
  auto changed=value;changed.positions[0]=.0009;
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_refresh_hold(value,changed));
  changed.positions[0]=.0011;
  EXPECT_THROW(panda_manipulation_cpp::validate_refresh_hold(value,changed),std::invalid_argument);
  changed=value;changed.positions[7]+=.00011;
  EXPECT_THROW(panda_manipulation_cpp::validate_refresh_hold(value,changed),std::invalid_argument);
}
}

TEST(PayloadCalibration, TranslationFeedbackRemovesMountingReferenceAndPreservesPrior)
{
  const auto result = calibrated_attachment(pose(.93), pose(.8), pose(-.1), {0.,0.,.76}, {0.,0.,.79});
  EXPECT_NEAR(result.object_in_hand.translation().z(), -.1, 1e-12);
  EXPECT_NEAR(result.measured_object_world.translation().z(), .83, 1e-12);
  EXPECT_NEAR(result.translation_delta_m, 0., 1e-12);
}

TEST(PayloadCalibration, NonIdentityHandAndObjectRotationsComposeCorrectly)
{
  Eigen::Isometry3d hand = Eigen::Isometry3d::Identity(), object = hand;
  hand.translation() = Eigen::Vector3d(.52, .02, .9);
  hand.linear() = Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  object.translation() = Eigen::Vector3d(.52, .02, .8);
  object.linear() = Eigen::AngleAxisd(.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Isometry3d local = hand.inverse()*object;
  const auto result = calibrated_attachment(tf2::toMsg(hand),tf2::toMsg(object),tf2::toMsg(local),
    { .52,.02,.76 }, { .52,.02,.76 });
  EXPECT_LT((result.object_in_hand.matrix()-local.matrix()).norm(), 1e-12);
}

TEST(PayloadCalibration, CommonWorldTranslationDoesNotChangeLocalCalibration)
{
  auto first = calibrated_attachment(pose(.93),pose(.8),pose(-.1),{0.,0.,.76},{0.,0.,.79});
  auto second = calibrated_attachment(pose(1.93),pose(1.8),pose(-.1),{0.,0.,1.76},{0.,0.,1.79});
  EXPECT_LT((first.object_in_hand.matrix()-second.object_in_hand.matrix()).norm(),1e-12);
}

TEST(PayloadCalibration, SmallMeasuredOffsetChangesTheAttachmentNotTheOrientationPrior)
{
  const auto result = calibrated_attachment(pose(.93),pose(.8),pose(-.1),{0.,0.,.76},{.003,-.002,.79});
  EXPECT_NEAR(result.object_in_hand.translation().x(),.003,1e-12);
  EXPECT_NEAR(result.object_in_hand.translation().y(),-.002,1e-12);
  EXPECT_NEAR(result.translation_delta_m,std::hypot(.003,.002),1e-12);
  EXPECT_LT((result.object_in_hand.linear()-Eigen::Matrix3d::Identity()).norm(),1e-12);
}

TEST(PayloadCalibration, NonfiniteWorldPositionsFailClosed)
{
  const double nan=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(calibrated_attachment(pose(.93),pose(.8),pose(-.1),{nan,0.,.76},{0.,0.,.79}),std::invalid_argument);
  EXPECT_THROW(calibrated_attachment(pose(.93),pose(.8),pose(-.1),{0.,0.,.76},{0.,nan,.79}),std::invalid_argument);
}

TEST(PayloadCalibration, InvalidPoseQuaternionFailsClosed)
{
  auto hand=pose(.93);hand.orientation.w=.5;
  EXPECT_THROW(calibrated_attachment(hand,pose(.8),pose(-.1),{0.,0.,.76},{0.,0.,.79}),std::runtime_error);
}

TEST(PayloadCalibration, ExcessCorrectionCannotBeApplied)
{
  EXPECT_THROW(calibrated_attachment(pose(.93),pose(.8),pose(-.1),{0.,0.,.76},{.020001,0.,.79}),std::invalid_argument);
}

TEST(PayloadCalibration, NominalLocalTransformParticipatesInTheAdmissionEnvelope)
{
  EXPECT_THROW(calibrated_attachment(pose(.93),pose(.8),pose(.1),{0.,0.,.76},{0.,0.,.79}),std::invalid_argument);
}

TEST(PayloadPoseCalibration, NoncommutingBaseRotationAndMeasuredDeltaPreserveInitialPrior)
{
  for (const double angle : {-.33161255787892263, .33161255787892263}) {
    Eigen::Isometry3d hand = Eigen::Isometry3d::Identity(), prior = hand, base = hand;
    hand.translation() = Eigen::Vector3d(.52, .02, .93);
    hand.linear() = Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
    prior.translation() = Eigen::Vector3d(.52, .02, .8);
    prior.linear() = Eigen::AngleAxisd(.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    base.linear() = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    base.translation().z() = .72;
    const Eigen::Isometry3d nominal_local = hand.inverse()*prior;
    const Eigen::Isometry3d initial = base*prior;
    Eigen::Isometry3d current = initial;
    current.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX())*initial.linear();
    current.translation().x() += .003;
    const auto result = panda_manipulation_cpp::calibrated_attachment_pose(tf2::toMsg(hand),
      tf2::toMsg(prior),tf2::toMsg(nominal_local),tf2::toMsg(base.inverse()*initial),tf2::toMsg(base.inverse()*current));
    Eigen::Isometry3d expected = prior;
    expected.translation() += base.linear().transpose()*Eigen::Vector3d(.003,0.,0.);
    expected.linear() = base.linear().transpose()*current.linear()*initial.linear().transpose()*base.linear()*prior.linear();
    EXPECT_LT((result.measured_object_world.matrix()-expected.matrix()).norm(),1e-12);
    EXPECT_LT(((hand*result.object_in_hand).matrix()-expected.matrix()).norm(),1e-12);
    EXPECT_NEAR(result.orientation_delta_rad,std::abs(angle),1e-12);
    EXPECT_NEAR(result.translation_delta_m,.003,1e-12);
  }
}

TEST(PayloadPoseCalibration, RotationAndTranslationLimitsFailClosed)
{
  auto measured = pose(.8);
  measured.orientation.x = std::sin(.53/2.); measured.orientation.w = std::cos(.53/2.);
  EXPECT_THROW(panda_manipulation_cpp::calibrated_attachment_pose(pose(.9),pose(.8),pose(-.1),
    pose(.8),measured),std::invalid_argument);
  measured = pose(.8);measured.position.x = .020001;
  EXPECT_THROW(panda_manipulation_cpp::calibrated_attachment_pose(pose(.9),pose(.8),pose(-.1),
    pose(.8),measured),std::invalid_argument);
  measured = pose(.8);measured.orientation.w = .5;
  EXPECT_THROW(panda_manipulation_cpp::calibrated_attachment_pose(pose(.9),pose(.8),pose(-.1),
    pose(.8),measured),std::runtime_error);
  measured = pose(.8);measured.position.x = std::numeric_limits<double>::infinity();
  EXPECT_THROW(panda_manipulation_cpp::calibrated_attachment_pose(pose(.9),pose(.8),pose(-.1),
    pose(.8),measured),std::runtime_error);
}

TEST(PayloadPoseCalibration, QuaternionSignIsNotPhysicalRotation)
{
  auto measured = pose(.8);measured.orientation.w = -1.;
  const auto result = panda_manipulation_cpp::calibrated_attachment_pose(pose(.9),pose(.8),pose(-.1),pose(.8),measured);
  EXPECT_NEAR(result.orientation_delta_rad,0.,1e-12);
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8),measured));
}

TEST(PayloadPoseCalibration, StabilityRejectsIndependentAngularAndLinearDrift)
{
  auto measured = pose(.8);measured.position.x = .0019;
  measured.orientation.x = std::sin(.016/2.);measured.orientation.w = std::cos(.016/2.);
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8),measured));
  measured.position.x = .0021;
  EXPECT_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8),measured),std::invalid_argument);
  measured.position.x = 0.;measured.orientation.x = std::sin(.018/2.);measured.orientation.w = std::cos(.018/2.);
  EXPECT_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8),measured),std::invalid_argument);
}

TEST(PayloadPoseCalibration, StabilityDeltaReportsBothExactInputsWithoutAdmittingThem)
{
  auto current = pose(.8);
  current.position.x = .003; current.position.y = .004;
  current.orientation.x = std::sin(.08 / 2.); current.orientation.w = std::cos(.08 / 2.);
  const auto delta = panda_manipulation_cpp::calibration_pose_stability_delta(pose(.8), current);
  EXPECT_NEAR(delta.translation_m, .005, 1e-12);
  EXPECT_NEAR(delta.orientation_rad, .08, 1e-12);
  EXPECT_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8), current), std::invalid_argument);
}

TEST(PayloadPoseCalibration, StabilityDeltaIsSymmetricAndQuaternionSignInvariant)
{
  auto current = pose(.8004); current.orientation.z = std::sin(.003); current.orientation.w = std::cos(.003);
  const auto forward = panda_manipulation_cpp::calibration_pose_stability_delta(pose(.8), current);
  const auto reverse = panda_manipulation_cpp::calibration_pose_stability_delta(current, pose(.8));
  current.orientation.z *= -1.; current.orientation.w *= -1.;
  const auto flipped = panda_manipulation_cpp::calibration_pose_stability_delta(pose(.8), current);
  EXPECT_DOUBLE_EQ(forward.translation_m, reverse.translation_m);
  EXPECT_NEAR(forward.orientation_rad, reverse.orientation_rad, 1e-12);
  EXPECT_DOUBLE_EQ(forward.translation_m, flipped.translation_m);
  EXPECT_NEAR(forward.orientation_rad, flipped.orientation_rad, 1e-12);
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8), current));
}

TEST(PayloadPoseCalibration, DiagnosticCannotTurnInvalidOrNonfinitePosesIntoNumericDeltas)
{
  for (const bool corrupt_reference : {false, true}) {
    auto first = pose(.8), second = pose(.8);
    auto & invalid = corrupt_reference ? first : second;
    invalid.position.y = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(panda_manipulation_cpp::calibration_pose_stability_delta(first, second), std::runtime_error);
    invalid = pose(.8); invalid.orientation.w = .5;
    EXPECT_THROW(panda_manipulation_cpp::calibration_pose_stability_delta(first, second), std::runtime_error);
  }
}

TEST(PayloadPoseCalibration, GeometryOnlyGuardRetainsTwoMillimetreBoundary)
{
  auto current = pose(.8); current.position.x = .002;
  EXPECT_DOUBLE_EQ(panda_manipulation_cpp::calibration_pose_stability_delta(pose(.8), current).translation_m, .002);
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8), current));
  current.position.x = std::nextafter(.002, 1.);
  EXPECT_THROW(panda_manipulation_cpp::validate_calibration_pose_stability(pose(.8), current), std::invalid_argument);
}

namespace
{
panda_manipulation_cpp::RecoveryHandFeedback closed_feedback()
{
  // Measured endpoint of the preserved failed physical calibration attempt.
  return {panda_manipulation_cpp::panda_start_joint_names(),
    {-.019380259,.357369954,.017911543,-2.325005953,-.014132936,2.682283653,.795466374,.025132512,.025132416},
    {-.000000443,-.000086158,.000002535,-.000011912,.000003367,-.000074245,-.000002467,.00000362,-.00000378},
    .002,.00458};
}
}

TEST(PayloadCalibrationFeedback, ActualHeldSnapshotDoesNotUseRecoveryOpenAdmission)
{
  const auto value=closed_feedback();
  EXPECT_NO_THROW(panda_manipulation_cpp::calibration_hand_feedback(value));
  EXPECT_THROW(panda_manipulation_cpp::recovery_hand_feedback(value,.15),std::invalid_argument);
}

TEST(PayloadCalibrationFeedback, OpenHandRetainsRecoveryAdmissionButCannotCalibrateHeldObject)
{
  auto value=closed_feedback();value.positions[7]=value.positions[8]=.035;
  EXPECT_NO_THROW(panda_manipulation_cpp::recovery_hand_feedback(value,.15));
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
}

TEST(PayloadCalibrationFeedback, StaleMovingAndIncompleteFeedbackFailClosed)
{
  auto value=closed_feedback();value.header_age_s=.150001;
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
  value=closed_feedback();value.velocities[7]=.002001;
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
  value=closed_feedback();value.positions.pop_back();
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
}

TEST(PayloadCalibrationFeedback, MissingNameAndNonfiniteFeedbackFailClosed)
{
  auto value=closed_feedback();value.joint_names[0]="unknown_joint";
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
  value=closed_feedback();value.positions[0]=std::numeric_limits<double>::infinity();
  EXPECT_THROW(panda_manipulation_cpp::calibration_hand_feedback(value),std::invalid_argument);
}

TEST(MeasuredFkSampling, RequestPreservesOriginalHeaderAndCanonicalNineJoints)
{
  const auto feedback=closed_feedback();std_msgs::msg::Header header;
  header.stamp.sec=2;header.stamp.nanosec=123;header.frame_id="base_link";
  const auto request=panda_manipulation_cpp::measured_fk_request(feedback,header);
  EXPECT_EQ(request.header.stamp,header.stamp);EXPECT_EQ(request.header.frame_id,"world");
  EXPECT_EQ(request.robot_state.joint_state.header,header);
  EXPECT_EQ(request.robot_state.joint_state.name,feedback.joint_names);
  EXPECT_EQ(request.robot_state.joint_state.position,feedback.positions);
  EXPECT_EQ(request.robot_state.joint_state.velocity,feedback.velocities);
  EXPECT_FALSE(request.robot_state.is_diff);EXPECT_TRUE(request.robot_state.attached_collision_objects.empty());
  EXPECT_EQ(request.fk_link_names,(std::vector<std::string>{"panda_hand","panda_link0"}));
}

TEST(MeasuredFkSampling, MissingOrMalformedOriginalStampAndMovingHandFailClosed)
{
  auto feedback=closed_feedback();std_msgs::msg::Header header;
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_request(feedback,header),std::invalid_argument);
  header.stamp.sec=2;header.stamp.nanosec=1000000000U;
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_request(feedback,header),std::invalid_argument);
  header.stamp.nanosec=0;feedback.velocities[0]=.021;
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_request(feedback,header),std::invalid_argument);
}

TEST(MeasuredFkSampling, OneSuccessfulModelFramePoseIsRequired)
{
  moveit_msgs::srv::GetPositionFK::Response response;
  response.error_code.val=1;response.fk_link_names={"panda_hand","panda_link0"};response.pose_stamped.resize(2);
  response.pose_stamped[0].header.frame_id=response.pose_stamped[1].header.frame_id="world";
  response.pose_stamped[0].pose=pose(.905);response.pose_stamped[1].pose=pose(.72);
  EXPECT_NO_THROW(panda_manipulation_cpp::measured_fk_response(response));
  EXPECT_NEAR(panda_manipulation_cpp::measured_fk_response(response).hand_in_base.translation().z(),.185,1e-12);
  response.error_code.val=-1;
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_response(response),std::invalid_argument);
  response.error_code.val=1;response.fk_link_names={"other"};
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_response(response),std::invalid_argument);
}

TEST(MeasuredFkSampling, WrongFrameCountAndInvalidQuaternionCannotBeUsed)
{
  moveit_msgs::srv::GetPositionFK::Response response;
  response.error_code.val=1;response.fk_link_names={"panda_hand","panda_link0"};response.pose_stamped.resize(2);
  response.pose_stamped[0].header.frame_id="panda_link0";response.pose_stamped[0].pose=pose(.905);
  response.pose_stamped[1].header.frame_id="world";response.pose_stamped[1].pose=pose(.72);
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_response(response),std::invalid_argument);
  response.pose_stamped[0].header.frame_id="world";response.pose_stamped[0].pose.orientation.w=.5;
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_response(response),std::runtime_error);
  response.pose_stamped.clear();
  EXPECT_THROW(panda_manipulation_cpp::measured_fk_response(response),std::invalid_argument);
}

namespace
{
panda_manipulation_cpp::RecoveryPoseSample settling_sample(double at, uint64_t sequence, double angle = 0.)
{
  auto value = pose(.79);
  value.orientation.x = std::sin(angle/2.); value.orientation.w = std::cos(angle/2.);
  return {sequence, at, {"world", value}};
}
}

TEST(PayloadSettling, StableObservationCannotSkipTheMinimumHold)
{
  panda_manipulation_cpp::PayloadSettlingWindow window(0.);
  for (uint64_t i = 0; i < 20; ++i) {EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1), closed_feedback(), i*.05));}
  EXPECT_TRUE(window.observe(settling_sample(1., 21), closed_feedback(), 1.));
  EXPECT_TRUE(window.accepted()); EXPECT_EQ(window.observations().size(), 21u);
}

TEST(PayloadSettling, DelayedRotationMustSettleWithinOriginalReferenceLimits)
{
  panda_manipulation_cpp::PayloadSettlingWindow window(0.);
  for (uint64_t i = 0; i <= 20; ++i) {
    EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1, i*.05 < .85 ? 0. : .03316), closed_feedback(), i*.05));
  }
  bool accepted = false;
  for (uint64_t i = 21; i <= 24; ++i) {
    accepted = window.observe(settling_sample(i*.05, i+1, .03316), closed_feedback(), i*.05);
    if (accepted) {break;}
  }
  EXPECT_TRUE(accepted);
}

TEST(PayloadSettling, StaleMovingAndRelabelledSamplesFailClosed)
{
  panda_manipulation_cpp::PayloadSettlingWindow window(0.);
  EXPECT_FALSE(window.observe(settling_sample(0., 1), closed_feedback(), 0.));
  EXPECT_THROW(window.observe(settling_sample(.05, 1), closed_feedback(), .05), std::invalid_argument);
  auto moving = closed_feedback();moving.velocities[0] = .0201;
  EXPECT_THROW(window.observe(settling_sample(.05, 2), moving, .05), std::invalid_argument);
  EXPECT_THROW(window.observe(settling_sample(.05, 2), closed_feedback(), .21), std::invalid_argument);
  EXPECT_THROW(window.observe(settling_sample(2.001, 3), closed_feedback(), 2.001), std::invalid_argument);
}

TEST(PayloadSettling, SparseSamplesCannotFabricateTheStableWindow)
{
  panda_manipulation_cpp::PayloadSettlingWindow window(0.);
  uint64_t sequence = 0;
  for (const double at : {0., .1, .2, .4, .5, .6, .8, .9, 1.}) {
    EXPECT_FALSE(window.observe(settling_sample(at, ++sequence), closed_feedback(), at));
  }
}

TEST(PayloadSettling, CalibrationBridgeRejectsNewMotionAndStaleness)
{
  const panda_manipulation_cpp::PayloadSettlingObservation last{settling_sample(1.,21),closed_feedback(),1.};
  auto sample = settling_sample(1.05,22);
  EXPECT_NO_THROW(panda_manipulation_cpp::validate_settling_bridge(last,sample,closed_feedback(),1.05));
  sample.pose.pose.position.x += .0006;
  EXPECT_THROW(panda_manipulation_cpp::validate_settling_bridge(last,sample,closed_feedback(),1.05),std::invalid_argument);
  sample = settling_sample(1.05,22,.0053);
  EXPECT_THROW(panda_manipulation_cpp::validate_settling_bridge(last,sample,closed_feedback(),1.05),std::invalid_argument);
  EXPECT_THROW(panda_manipulation_cpp::validate_settling_bridge(last,settling_sample(1.05,22),closed_feedback(),1.21),std::invalid_argument);
}

TEST(PayloadSettlingReset, AllNineSignedSpeedExcursionsResetAndRetainHistory)
{
  for (std::size_t joint = 0; joint < 9; ++joint) {
    for (const double sign : {-1., 1.}) {
      panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
      for (uint64_t i = 0; i < 11; ++i) {
        EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1), closed_feedback(), i*.05));
      }
      auto moving = closed_feedback();
      moving.velocities[joint] = sign * (joint < 7 ? .020001 : .003679383297414074);
      EXPECT_FALSE(window.observe(settling_sample(.55, 12), moving, .55));
      ASSERT_EQ(window.observations().size(), 12u);
      EXPECT_EQ(window.reset_count(), 1u);
      EXPECT_FALSE(window.active_start().has_value());
      EXPECT_EQ(window.observations().back().reset_reason, "finite_speed");
      EXPECT_EQ(window.observations().back().observation.feedback.velocities, moving.velocities);
      for (uint64_t i = 12; i < 20; ++i) {
        EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1), closed_feedback(), i*.05));
      }
      EXPECT_TRUE(window.observe(settling_sample(1., 21), closed_feedback(), 1.));
      EXPECT_EQ(window.active_start(), std::optional<std::size_t>(12u));
      EXPECT_EQ(window.observations().size(), 21u);
      EXPECT_FALSE(window.failed());
    }
  }
}

TEST(PayloadSettlingReset, LateMotionCannotReuseEarlierStableSamples)
{
  panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
  for (uint64_t i = 0; i < 19; ++i) {
    EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1), closed_feedback(), i*.05));
  }
  auto moving = closed_feedback(); moving.velocities[7] = .003;
  EXPECT_FALSE(window.observe(settling_sample(.95, 20), moving, .95));
  uint64_t sequence = 20;
  for (const double at : {1., 1.05, 1.1, 1.15, 1.2, 1.25}) {
    EXPECT_FALSE(window.observe(settling_sample(at, ++sequence), closed_feedback(), at));
  }
  EXPECT_TRUE(window.observe(settling_sample(1.3, ++sequence), closed_feedback(), 1.3));
  EXPECT_EQ(window.active_start(), std::optional<std::size_t>(20u));
}

TEST(PayloadSettlingReset, ContinuousMotionCannotExtendTheOriginalDeadline)
{
  panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
  auto moving = closed_feedback(); moving.velocities[7] = .003;
  for (uint64_t i = 0; i <= 40; ++i) {
    EXPECT_FALSE(window.observe(settling_sample(i*.05, i+1), moving, i*.05));
  }
  EXPECT_THROW(window.observe(settling_sample(2.001, 42), closed_feedback(), 2.001), std::invalid_argument);
  EXPECT_TRUE(window.failed()); EXPECT_FALSE(window.accepted());
  EXPECT_EQ(window.observations().size(), 41u);
}

TEST(PayloadSettlingReset, NonfiniteStaleAndRelabelledInputsPermanentlyFail)
{
  for (int fault = 0; fault < 6; ++fault) {
    panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
    EXPECT_FALSE(window.observe(settling_sample(0., 1), closed_feedback(), 0.));
    auto sample = settling_sample(.05, 2); auto feedback = closed_feedback();
    if (fault == 0) {feedback.velocities[7] = std::numeric_limits<double>::quiet_NaN();}
    if (fault == 1) {feedback.positions[7] = std::numeric_limits<double>::infinity();}
    if (fault == 2) {feedback.header_age_s = .150001;}
    if (fault == 3) {feedback.receipt_age_s = .150001;}
    if (fault == 4) {sample.sequence = 1;}
    if (fault == 5) {feedback.positions[7] = .035;}
    EXPECT_THROW(window.observe(sample, feedback, .05), std::invalid_argument);
    EXPECT_TRUE(window.failed()); EXPECT_EQ(window.observations().size(), 1u);
    EXPECT_THROW(window.observe(settling_sample(.1, 3), closed_feedback(), .1), std::invalid_argument);
  }
}

TEST(PayloadSettlingReset, PositionDriftInvalidatesTheCurrentStableSegment)
{
  panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
  EXPECT_FALSE(window.observe(settling_sample(0., 1), closed_feedback(), 0.));
  auto feedback = closed_feedback(); feedback.positions[0] += .001001;
  EXPECT_FALSE(window.observe(settling_sample(.05, 2), feedback, .05));
  EXPECT_EQ(window.reset_count(), 1u);
  EXPECT_EQ(window.observations().back().reset_reason, "finite_position_drift");
  EXPECT_FALSE(window.active_start().has_value());
}

TEST(PayloadSettlingReset, RuntimeStopOrBudgetFailureCannotBeFollowedByAdmission)
{
  panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
  EXPECT_FALSE(window.observe(settling_sample(0.,1),closed_feedback(),0.));
  window.reject("runtime budget exhausted");
  EXPECT_TRUE(window.failed());
  EXPECT_EQ(window.failure_reason(),"runtime budget exhausted");
  EXPECT_THROW(window.observe(settling_sample(.05,2),closed_feedback(),.05),std::invalid_argument);
}

TEST(PayloadSettlingReset, WaitingRowsConsumeTheSameCapacityAndExactSpeedLimitIsAllowed)
{
  panda_manipulation_cpp::PayloadSettlingResetWindow window(0.);
  auto feedback = closed_feedback(); feedback.velocities[7] = .003;
  for (int i = 0; i < 128; ++i) {EXPECT_FALSE(window.observe(settling_sample(0., 1), feedback, 0.));}
  EXPECT_THROW(window.observe(settling_sample(0., 1), feedback, 0.), std::invalid_argument);
  EXPECT_TRUE(window.failed()); EXPECT_EQ(window.observations().size(), 128u);
  panda_manipulation_cpp::PayloadSettlingResetWindow exact(0.);
  feedback.velocities[7] = .002;
  for (uint64_t i = 0; i < 20; ++i) {
    EXPECT_FALSE(exact.observe(settling_sample(i*.05, i+1), feedback, i*.05));
  }
  EXPECT_TRUE(exact.observe(settling_sample(1., 21), feedback, 1.));
  EXPECT_EQ(exact.reset_count(), 0u);
}
