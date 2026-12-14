#pragma once
#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include <geometric_shapes/shapes.h>

// A conservative private collision test. The actual robot/world and payload schema are validated
// before this step. Only translation varies; this certificate cannot establish positive contact.
inline void install_translation_envelope(planning_scene::PlanningScene & scene,
  const moveit_msgs::msg::CollisionObject & nominal,
  const std::vector<moveit_msgs::msg::CollisionObject> & boxes)
{
  using panda_manipulation_cpp::readback_box;
  if (nominal.id!="target_cube" || nominal.header.frame_id!="panda_hand" || boxes.size()!=27)
    {throw std::invalid_argument("expected fixed-orientation hand payload family");}
  const Eigen::Isometry3d ref=readback_box(nominal);
  Eigen::Vector3d lo=Eigen::Vector3d::Zero(),hi=lo;
  std::vector<Eigen::Isometry3d> poses;
  for (const auto & box : boxes) {
    const Eigen::Isometry3d p=readback_box(box);
    auto equal=box;equal.pose.position=nominal.pose.position;
    if (equal!=nominal || (p.linear()-ref.linear()).norm()>1e-10) {
      throw std::invalid_argument("payload family differs beyond translation");
    }
    const Eigen::Vector3d offset=ref.inverse()*p.translation();
    lo=lo.cwiseMin(offset);hi=hi.cwiseMax(offset);poses.push_back(p);
  }
  const Eigen::Vector3d width=hi-lo;
  if (width.minCoeff()<=0 || width.maxCoeff()>.006) {throw std::invalid_argument("unbounded or degenerate envelope");}
  moveit_msgs::msg::PlanningScene before,after;
  scene.getPlanningSceneMsg(before);
  if (before.robot_state.attached_collision_objects.size()!=1) {throw std::invalid_argument("expected one attachment");}
  auto body=before.robot_state.attached_collision_objects.front();
  if (body.link_name!="panda_hand" || body.object.id!=nominal.id || !body.touch_links.empty()) {
    throw std::invalid_argument("unexpected attachment or touch permissions");
  }
  body.object=nominal;
  // Translating the object wrapper translates the primitive by the same vector in the hand frame.
  const Eigen::Vector3d shift=ref.linear()*((lo+hi)/2.);
  body.object.pose.position.x+=shift.x();body.object.pose.position.y+=shift.y();body.object.pose.position.z+=shift.z();
  for (int j=0;j<3;++j) {body.object.primitives.front().dimensions[j]+=width[j]+2e-9;}
  scene.getCurrentStateNonConst().clearAttachedBody(nominal.id);
  if (!scene.processAttachedCollisionObjectMsg(body)) {throw std::runtime_error("private envelope installation failed");}
  scene.getCurrentStateNonConst().update();scene.getPlanningSceneMsg(after);
  if (before.allowed_collision_matrix!=after.allowed_collision_matrix || before.world!=after.world ||
      before.robot_state.joint_state.position!=after.robot_state.joint_state.position ||
      before.link_padding!=after.link_padding || before.link_scale!=after.link_scale ||
      after.robot_state.attached_collision_objects.size()!=1) {throw std::runtime_error("envelope changed scene scope");}
  const auto & state=scene.getCurrentState();const auto * actual=state.getAttachedBody(nominal.id);
  if (!actual || actual->getShapes().size()!=1 || actual->getShapes()[0]->type!=shapes::BOX ||
      !actual->getTouchLinks().empty()) {throw std::runtime_error("invalid installed envelope");}
  const auto * shape=static_cast<const shapes::Box *>(actual->getShapes()[0].get());
  const Eigen::Isometry3d installed=state.getGlobalLinkTransform("panda_hand").inverse()*actual->getGlobalCollisionBodyTransforms()[0];
  const Eigen::Vector3d half(shape->size[0]/2,shape->size[1]/2,shape->size[2]/2);
  for (const auto & pose:poses) {
    for (const int x:{-1,1}) for (const int y:{-1,1}) for (const int z:{-1,1}) {
      const auto & dims=nominal.primitives.front().dimensions;
      const Eigen::Vector3d v=installed.inverse()*(pose*Eigen::Vector3d(x*dims[0]/2,y*dims[1]/2,z*dims[2]/2));
      if (!v.allFinite() || (v.cwiseAbs()-half).maxCoeff()>0.) {throw std::runtime_error("installed box misses original vertex");}
    }
  }
}
