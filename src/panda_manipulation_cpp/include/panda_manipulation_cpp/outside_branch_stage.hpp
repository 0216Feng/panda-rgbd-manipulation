#pragma once
#include "panda_manipulation_cpp/analytical_ik.hpp"
#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/shared_payload_contact.hpp"
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <functional>

namespace panda_manipulation_cpp
{
inline geometry_msgs::msg::PoseStamped centered_stock_hand(double vertex_z,double palm_z=0.,bool pitched=false)
{
  if (!std::isfinite(vertex_z) || std::abs(vertex_z-0.05016622692346573)>1e-12) {
    throw std::invalid_argument("unexpected stock finger support vertex");
  }
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id="target_cube";
  p.pose.position.x=(.0584+vertex_z)/std::sqrt(2.);
  p.pose.position.z=.119/std::sqrt(2.);
  if (palm_z!=0.) {
    if (!std::isfinite(palm_z) || std::abs(palm_z-.06596215069293976)>1e-12) {
      throw std::invalid_argument("unexpected stock palm support");
    }
    const double gap=(p.pose.position.x+p.pose.position.z-.025-.040)/std::sqrt(2.)-palm_z;
    p.pose.position.z+=std::max(0.,(.00501-gap)*std::sqrt(2.));
  }
  p.pose.orientation.x=std::cos(M_PI/8);
  p.pose.orientation.y=0.;
  p.pose.orientation.z=-std::sin(M_PI/8);
  p.pose.orientation.w=0.;
  if (pitched) {
    if (palm_z==0.) {throw std::invalid_argument("pitch requires the verified stock palm");}
    const Eigen::Quaterniond old(0.,p.pose.orientation.x,0.,p.pose.orientation.z);
    const Eigen::Quaterniond next=Eigen::AngleAxisd(-M_PI/36,Eigen::Vector3d::UnitY())*old;
    const Eigen::Vector3d tip(0.,0.,.0584+vertex_z);
    Eigen::Vector3d xyz(p.pose.position.x,0.,p.pose.position.z);
    xyz+=old*tip-next*tip;
    const auto axis=next*Eigen::Vector3d::UnitZ();
    const double extent=axis.cwiseAbs().dot(Eigen::Vector3d(.025,.025,.04));
    xyz-=axis*std::max(0.,.00501+palm_z+extent+axis.dot(xyz));
    p.pose.position.x=xyz.x();p.pose.position.y=xyz.y();p.pose.position.z=xyz.z();
    p.pose.orientation.x=next.x();p.pose.orientation.y=next.y();p.pose.orientation.z=next.z();p.pose.orientation.w=next.w();
  }
  return p;
}

inline Eigen::Vector3d outside_approach_axis(bool pitched=false)
{
  const double angle=pitched?M_PI/9:M_PI/8;
  return {-std::sin(angle),0.,-std::cos(angle)};
}

struct OutsideBranchRecord
{
  bool release;
  std::array<double,7> hand;
  BranchProposal proposal;
  double position_error,angle_error;
  bool clear,matched;
  bool nominal_open_check;
  double open_gap;
  bool calibrated_loaded_check;
  double loaded_gap;
};

// Spawn a separate MTC interface state per viable branch. Never modify the monitored scene.
class OutsideBranchStage : public moveit::task_constructor::WrapperBase
{
public:
  using Record=std::function<void(const OutsideBranchRecord &)>;
  OutsideBranchStage(moveit::task_constructor::Stage::pointer child,bool release,Record report,bool screen_open=false,
    bool release_midpoints=false,bool pitched=false)
  : WrapperBase(release?"centered stock release IK":"centered stock pick IK",std::move(child)),
    release_(release),report_(std::move(report)),screen_open_(screen_open),release_midpoints_(release_midpoints),pitched_(pitched) {}

  void onNewSolution(const moveit::task_constructor::SolutionBase & s) override
  {
    namespace mtc=moveit::task_constructor;
    if (s.isFailure()) {liftSolution(s);return;}
    const auto source=s.end()->scene();
    const auto & initial=source->getCurrentState();
    const auto & p=s.end()->properties().get<geometry_msgs::msg::PoseStamped>("target_pose");
    if (p.header.frame_id!=(release_?"panda_link0":"target_cube") ||
        !source->knowsFrameTransform(p.header.frame_id) || release_!=initial.hasAttachedBody("target_cube")) {
      throw std::runtime_error("outside branch target frame or payload owner differs");
    }
    Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
    const auto & q=p.pose.orientation;
    const Eigen::Quaterniond input(q.w,q.x,q.y,q.z);
    if (!input.coeffs().allFinite() || std::abs(input.squaredNorm()-1.)>1e-8) {
      throw std::invalid_argument("outside MTC target is not a unit pose");
    }
    target.linear()=input.toRotationMatrix();
    target.translation()=Eigen::Vector3d(p.pose.position.x,p.pose.position.y,p.pose.position.z);
    Eigen::Isometry3d world_hand=source->getFrameTransform(p.header.frame_id)*target;
    if (release_) {
      const Eigen::Isometry3d hand_object=initial.getGlobalLinkTransform("panda_hand").inverse()*
        initial.getAttachedBody("target_cube")->getGlobalPose();
      world_hand=world_hand*hand_object.inverse();
    }
    const Eigen::Isometry3d hand=source->getFrameTransform("panda_link0").inverse()*world_hand;
    const Eigen::Quaterniond rot(hand.linear());
    const std::array<double,7> pose{hand.translation().x(),hand.translation().y(),hand.translation().z(),
      rot.x(),rot.y(),rot.z(),rot.w()};
    std::array<double,7> low{},high{};
    for (int i=0;i<7;++i) {
      const auto & bounds=source->getRobotModel()->getVariableBounds("panda_joint"+std::to_string(i+1));
      if (!bounds.position_bounded_) {throw std::runtime_error("unbounded Panda model joint");}
      low[i]=bounds.min_position_;high[i]=bounds.max_position_;
    }
    std::vector<BranchProposal> pre;
    if (!release_) {
      auto goal=pose;const auto direction=outside_approach_axis(pitched_);
      for(int i=0;i<3;++i){goal[i]-=.08*direction[i];}
      pre=propose_hand_branches(goal,low,high);
    }
    auto branches=propose_hand_branches(pose,low,high);
    if (release_ && release_midpoints_) {
      const auto extra=propose_release_midpoints(pose,low,high);
      branches.insert(branches.end(),extra.begin(),extra.end());
    }
    for (const auto & branch:branches) {
      auto scene=source->diff();
      auto & state=scene->getCurrentStateNonConst();
      for (int i=0;i<7;++i) {state.setVariablePosition("panda_joint"+std::to_string(i+1),branch.joints[i]);}
      state.update();
      const auto & actual=state.getGlobalLinkTransform("panda_hand");
      const double pos=(actual.translation()-world_hand.translation()).norm();
      const double angle=Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(world_hand.linear()));
      if (!std::isfinite(pos) || !std::isfinite(angle) || pos>1e-5 || angle>1e-5) {
        throw std::runtime_error("analytical branch differs from task robot model FK");
      }
      bool clear=state.satisfiesBounds() && !scene->isStateColliding(state);
      const bool check_loaded=release_ && release_midpoints_ && !screen_open_;
      double loaded_gap=-1.;
      if (clear && check_loaded) {
        CommandWorldClearance clearance(*scene,"panda_arm");
        loaded_gap=clearance.measure(state).distance;
        clear=std::isfinite(loaded_gap) && loaded_gap>=.005;
      }
      double open_gap=-1.;
      if (clear && screen_open_) {
        auto released=scene->diff();released->decoupleParent();
        const Eigen::Isometry3d before=state.getAttachedBody("target_cube")->getGlobalPose();
        moveit_msgs::msg::AttachedCollisionObject remove;remove.link_name="panda_hand";
        remove.object.id="target_cube";remove.object.operation=moveit_msgs::msg::CollisionObject::REMOVE;
        if (!released->processAttachedCollisionObjectMsg(remove) || !released->getWorld()->hasObject("target_cube") ||
            (before.matrix()-released->getFrameTransform("target_cube").matrix()).norm()>1e-6) {
          throw std::runtime_error("outside open endpoint changed target pose or owner");
        }
        auto & opened=released->getCurrentStateNonConst();
        opened.setVariablePosition("panda_finger_joint1",.035);opened.setVariablePosition("panda_finger_joint2",.035);
        opened.update();
        moveit_msgs::msg::PlanningScene scope;released->getPlanningSceneMsg(scope);
        if (!payload_phase_errors(scope,"RELEASED_CLEARANCE").empty()) {throw std::runtime_error("wrong opened release scope");}
        if (opened.satisfiesBounds() && !released->isStateColliding(opened)) {
          CommandWorldClearance clearance(*released,"panda_arm");open_gap=clearance.measure(opened).distance;
        }
        clear=std::isfinite(open_gap) && open_gap>=.005;
      }
      const bool matched=release_ || std::any_of(pre.begin(),pre.end(),[&](const auto & candidate){
        return candidate.wrist_index==branch.wrist_index && candidate.branch==branch.branch;
      });
      report_({release_,pose,branch,pos,angle,clear,matched,screen_open_,open_gap,check_loaded,loaded_gap});
      if (!clear || !matched) {continue;}
      mtc::InterfaceState candidate(scene);
      mtc::SubTrajectory generated;
      generated.setCost(s.cost());
      spawn(std::move(candidate),std::move(generated));
    }
  }
private:
  bool release_;
  Record report_;
  bool screen_open_;
  bool release_midpoints_;
  bool pitched_;
};
}
