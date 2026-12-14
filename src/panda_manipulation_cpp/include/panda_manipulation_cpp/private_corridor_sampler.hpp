#pragma once

#include "panda_manipulation_cpp/path_constraint_check.hpp"
#include <moveit/constraint_samplers/default_constraint_samplers.hpp>
#include <moveit/ompl_interface/detail/constrained_sampler.hpp>
#include <moveit/ompl_interface/model_based_planning_context.hpp>
#include <ompl/base/goals/GoalLazySamples.h>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <atomic>

namespace panda_manipulation_cpp
{
struct SamplerCounts {std::atomic<std::size_t> attempts{0}, accepted{0}, fallback{0};};

class MixedCorridorSampler final : public ompl::base::StateSampler
{
public:
  MixedCorridorSampler(ompl_interface::ModelBasedPlanningContext & context,
    const moveit_msgs::msg::Constraints & original, const moveit_msgs::msg::Constraints & bias,
    std::shared_ptr<SamplerCounts> counts)
  : StateSampler(context.getOMPLSimpleSetup()->getStateSpace().get()),
    scene_(context.getPlanningScene()), start_(context.getCompleteInitialRobotState()),
    model_space_(*context.getOMPLStateSpace()), predicate_(*scene_,original),
    corridor_(scene_,context.getGroupName()), counts_(std::move(counts))
  {
    const auto & manager=context.getSpecification().constraint_sampler_manager_;
    if (!manager) {throw std::runtime_error("stock constraint sampler manager unavailable");}
    auto sampler=manager->selectSampler(scene_,context.getGroupName(),original);
    if (!sampler) {throw std::runtime_error("stock attitude sampler unavailable");}
    fallback_=std::make_shared<ompl_interface::ConstrainedSampler>(&context,sampler);
    if (!corridor_.configure(bias)) {throw std::runtime_error("corridor IK sampler unavailable");}
    corridor_.setIKTimeout(.010);
  }

  void sampleUniform(ompl::base::State * state) override
  {
    if ((calls_++ % 3)!=2) {
      ++counts_->attempts;
      auto sampled=start_;
      if (corridor_.sample(sampled,start_,1)) {
        sampled.update();
        if (sampled.satisfiesBounds() && predicate_.satisfied(sampled) && !scene_->isStateColliding(sampled)) {
          model_space_.copyToOMPLState(state,sampled);
          state->as<ompl_interface::ModelBasedStateSpace::StateType>()->clearKnownInformation();
          ++counts_->accepted;return;
        }
      }
    }
    ++counts_->fallback;fallback_->sampleUniform(state);
  }
  void sampleUniformNear(ompl::base::State * state,const ompl::base::State * near,double distance) override
  {++counts_->fallback;fallback_->sampleUniformNear(state,near,distance);}
  void sampleGaussian(ompl::base::State * state,const ompl::base::State * mean,double deviation) override
  {++counts_->fallback;fallback_->sampleGaussian(state,mean,deviation);}

private:
  planning_scene::PlanningSceneConstPtr scene_;
  moveit::core::RobotState start_;
  const ompl_interface::ModelBasedStateSpace & model_space_;
  panda_manipulation_cpp::PathConstraintCheck predicate_;
  constraint_samplers::IKConstraintSampler corridor_;
  std::shared_ptr<SamplerCounts> counts_;
  ompl::base::StateSamplerPtr fallback_;
  std::size_t calls_=0;
};

inline moveit_msgs::msg::Constraints corridor_bias(const planning_scene::PlanningScene & scene,
  const moveit::core::RobotState & start,const moveit_msgs::msg::MotionPlanRequest & request)
{
  const auto & original=request.path_constraints;
  if (original.orientation_constraints.size()!=1 || original.orientation_constraints.front().link_name!="panda_hand" ||
      original.orientation_constraints.front().header.frame_id!="panda_link0" ||
      !original.position_constraints.empty() || !original.joint_constraints.empty() ||
      !original.visibility_constraints.empty() || request.goal_constraints.size()!=1 ||
      request.goal_constraints.front().joint_constraints.size()!=7) {
    throw std::runtime_error("unexpected corridor sampling request");
  }
  auto target=start;
  for (const auto & joint : request.goal_constraints.front().joint_constraints) {
    if (!std::isfinite(joint.position)) {throw std::runtime_error("nonfinite joint goal");}
    target.setVariablePosition(joint.joint_name,joint.position);
  }
  target.update();
  const auto frame=scene.getFrameTransform("panda_link0").inverse();
  const Eigen::Vector3d a=frame*start.getGlobalLinkTransform("panda_hand").translation();
  const Eigen::Vector3d b=frame*target.getGlobalLinkTransform("panda_hand").translation();
  const Eigen::Vector3d lo=a.cwiseMin(b)-Eigen::Vector3d(.10,.10,.02);
  const Eigen::Vector3d hi=a.cwiseMax(b)+Eigen::Vector3d(.10,.10,.16);
  if (!lo.allFinite() || !hi.allFinite()) {throw std::runtime_error("nonfinite corridor");}
  auto bias=original;
  auto & constraint=bias.position_constraints.emplace_back();
  constraint.header.frame_id="panda_link0";constraint.link_name="panda_hand";constraint.weight=1.;
  auto & box=constraint.constraint_region.primitives.emplace_back();
  box.type=shape_msgs::msg::SolidPrimitive::BOX;box.dimensions={hi.x()-lo.x(),hi.y()-lo.y(),hi.z()-lo.z()};
  auto & pose=constraint.constraint_region.primitive_poses.emplace_back();
  pose.position.x=(lo.x()+hi.x())/2.;pose.position.y=(lo.y()+hi.y())/2.;pose.position.z=(lo.z()+hi.z())/2.;
  pose.orientation.w=1.;
  return bias;
}
}  // namespace panda_manipulation_cpp
