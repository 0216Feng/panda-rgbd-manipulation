#pragma once
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include "panda_manipulation_cpp/shared_payload_contact.hpp"

namespace panda_manipulation_cpp
{
// Generators clone their monitored scene, not the adjacent propagation stage.
// Adapt only contact permissions before ComputeIK sees the generated state.
class ContactPhaseGenerator : public moveit::task_constructor::WrapperBase
{
public:
  ContactPhaseGenerator(moveit::task_constructor::Stage::pointer child, std::string phase,bool forward_ik_frame=true)
  : WrapperBase("generated " + phase + " contacts", std::move(child)), phase_(std::move(phase)), forward_ik_frame_(forward_ik_frame) {}

  void onNewSolution(const moveit::task_constructor::SolutionBase & solution) override
  {
    namespace mtc = moveit::task_constructor;
    if (solution.isFailure()) {liftSolution(solution); return;}
    auto scene = solution.end()->scene()->diff();
    const auto flags = payload_phase_flags(phase_);
    auto & acm = scene->getAllowedCollisionMatrixNonConst();
    for (const auto & finger : {"panda_leftfinger", "panda_rightfinger"}) {
      acm.setEntry("target_cube", finger, flags[1]);
    }
    acm.setEntry("target_cube", "table", flags[2]);
    moveit_msgs::msg::PlanningScene snapshot;
    scene->getPlanningSceneMsg(snapshot);
    if (!payload_phase_errors(snapshot, phase_).empty()) {
      throw std::runtime_error("generated contact phase rejected before IK");
    }
    mtc::InterfaceState state(scene);
    state.properties().set("target_pose",
      solution.end()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose"));
    if (phase_ == "ATTACHED_DESCENT" && forward_ik_frame_) {
      state.properties().set("ik_frame",
        solution.end()->properties().get<geometry_msgs::msg::PoseStamped>("ik_frame"));
    }
    mtc::SubTrajectory generated;
    generated.setCost(solution.cost());
    spawn(std::move(state), std::move(generated));
  }

private:
  std::string phase_;
  bool forward_ik_frame_;
};
}  // namespace panda_manipulation_cpp
