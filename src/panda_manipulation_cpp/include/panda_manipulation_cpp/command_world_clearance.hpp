#pragma once
#include "panda_manipulation_cpp/plane_clearance.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/collision_detection/collision_env.hpp>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <set>

namespace panda_manipulation_cpp
{
inline constexpr const char * command_clearance_policy="phase_world_clearance_v1";

// The first waypoint is checked once. In the same frozen scene, every later
// segment reuses its already checked predecessor, then checks (prior, end].
template<typename Visit>
void visit_command_audit_waypoint(std::size_t waypoint, std::size_t intervals, Visit visit)
{
  if (intervals==0) {throw std::invalid_argument("empty command clearance interval");}
  if (waypoint!=0) {
    for (std::size_t step=1;step<intervals;++step) {
      visit(static_cast<double>(step)/intervals);
    }
  }
  visit(1.);
}

struct CommandWorldMinimum
{
  double distance=std::numeric_limits<double>::infinity();
  std::size_t sample_index=0,samples=0;
  std::string robot_body,world_object;
};

// Same FCL/actual-shape plane logic as the existing candidate-clearance service.
// Only this private distance snapshot removes planes unsupported by GJK.
class CommandWorldClearance
{
public:
  using Clock=std::function<double()>;
  CommandWorldClearance(const planning_scene::PlanningScene & source,const std::string & group,
    double wall_limit_s=6.,Clock clock=[](){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();},
    const std::string & only_link="")
  :source_(source),clock_(std::move(clock)),began_(clock_())
  {
    if (!std::isfinite(wall_limit_s) || wall_limit_s<=0. || wall_limit_s>6. ||
      !std::isfinite(began_) || group.empty() || !source.getRobotModel()->hasJointModelGroup(group)) {
      throw std::invalid_argument("invalid command clearance group/wall allowance");
    }
    deadline_=began_+wall_limit_s;
    scene_=source.diff();scene_->decoupleParent();
    for (const auto & id:source.getWorld()->getObjectIds()) {
      const auto object=source.getWorld()->getObject(id);bool plane=false,solid=false;
      for (std::size_t i=0;i<object->shapes_.size();++i) {
        if (object->shapes_[i]->type==shapes::PLANE) {plane=true;planes_.push_back({id,object->shapes_[i],object->global_shape_poses_[i]});}
        else {solid=true;}
      }
      if (plane && solid) {throw std::invalid_argument("mixed plane/solid clearance object unsupported");}
      if (plane) {scene_->getWorldNonConst()->removeObject(id);}
    }
    request_.group_name=group;request_.enable_signed_distance=true;request_.enableGroup(source.getRobotModel());
    request_.acm=&source.getAllowedCollisionMatrix();
    if (!only_link.empty()) {
      const auto * link=source.getRobotModel()->getLinkModel(only_link);
      if (!link || link->getShapes().empty()) {throw std::invalid_argument("clearance scoped link has no collision geometry");}
      active_links_.insert(link);request_.active_components_only=&active_links_;
    }
  }
  CommandWorldMinimum measure(const moveit::core::RobotState & state) const
  {
    check_wall();
    CommandWorldMinimum current;collision_detection::DistanceResult result;
    scene_->getCollisionEnv()->distanceRobot(request_,result,state);
    const double distance=result.minimum_distance.distance;
    if (!scene_->getWorld()->getObjectIds().empty()) {
      if (!std::isfinite(distance) || distance==std::numeric_limits<double>::max()) {
        throw std::runtime_error("no finite solid-world command distance");
      }
      const auto & types=result.minimum_distance.body_types;const auto & names=result.minimum_distance.link_names;
      const bool first=types[0]==collision_detection::BodyType::WORLD_OBJECT;
      const bool second=types[1]==collision_detection::BodyType::WORLD_OBJECT;
      if (first==second) {throw std::runtime_error("command distance is not robot-to-world");}
      current.distance=distance;current.robot_body=names[first?1:0];current.world_object=names[first?0:1];
    }
    auto shapes_for=[&](const std::string & body,const auto & shapes,const auto & poses,double scale,double padding) {
      if (shapes.size()!=poses.size()) {throw std::invalid_argument("clearance shape/pose counts differ");}
      for (const auto & plane:planes_) {
        collision_detection::AllowedCollision::Type permission;
        if (request_.acm->getAllowedCollision(body,plane.id,permission)) {
          if (permission==collision_detection::AllowedCollision::CONDITIONAL) {throw std::invalid_argument("conditional plane permission unsupported");}
          if (permission==collision_detection::AllowedCollision::ALWAYS) {continue;}
        }
        for (std::size_t i=0;i<shapes.size();++i) {
          shapes::ShapeConstPtr geometry=shapes[i];
          if (scale!=1. || padding!=0.) {shapes::ShapePtr adjusted(geometry->clone());adjusted->scaleAndPadd(scale,padding);geometry=adjusted;}
          const double value=planeClearance(*geometry,poses[i],static_cast<const shapes::Plane &>(*plane.shape),plane.pose);
          if (value<current.distance) {current.distance=value;current.robot_body=body;current.world_object=plane.id;}
        }
      }
    };
    const auto & environment=*source_.getCollisionEnv();
    for (const auto * link:state.getRobotModel()->getLinkModelsWithCollisionGeometry()) {
      if (request_.active_components_only && !request_.active_components_only->count(link)) {continue;}
      EigenSTL::vector_Isometry3d poses;
      for (std::size_t i=0;i<link->getShapes().size();++i) {poses.push_back(state.getCollisionBodyTransform(link,i));}
      shapes_for(link->getName(),link->getShapes(),poses,environment.getLinkScale(link->getName()),environment.getLinkPadding(link->getName()));
    }
    std::vector<const moveit::core::AttachedBody *> bodies;state.getAttachedBodies(bodies);
    for (const auto * body:bodies) {
      if (request_.active_components_only && !request_.active_components_only->count(body->getAttachedLink())) {continue;}
      shapes_for(body->getName(),body->getShapes(),body->getGlobalCollisionBodyTransforms(),1.,0.);
    }
    if (!std::isfinite(current.distance) || current.robot_body.empty() || current.world_object.empty()) {
      throw std::runtime_error("command clearance has no finite named world pair");
    }
    check_wall();return current;
  }
  void observe(const moveit::core::RobotState & state)
  {
    check_wall();
    if (minimum_.samples>=4096) {throw std::runtime_error("command clearance sample capacity exceeded");}
    const auto index=minimum_.samples;
    const auto current=measure(state);
    if (current.distance < -1e-9) {throw std::runtime_error("command signed world penetration despite collision audit");}
    if (current.distance<minimum_.distance) {
      minimum_.distance=current.distance;minimum_.sample_index=index;
      minimum_.robot_body=current.robot_body;minimum_.world_object=current.world_object;
    }
    ++minimum_.samples;check_wall();
  }
  const CommandWorldMinimum & report() const
  {check_wall();if (!minimum_.samples) {throw std::runtime_error("command clearance coverage missing");}return minimum_;}
  double wall_time_s() const {check_wall();return clock_()-began_;}
private:
  void check_wall() const
  {const double now=clock_();if (!std::isfinite(now) || now<began_ || now>=deadline_) {throw std::runtime_error("command clearance wall allowance exhausted");}}
  struct Plane {std::string id;shapes::ShapeConstPtr shape;Eigen::Isometry3d pose;};
  const planning_scene::PlanningScene & source_;Clock clock_;double began_,deadline_;
  planning_scene::PlanningScenePtr scene_;collision_detection::DistanceRequest request_;
  std::set<const moveit::core::LinkModel *> active_links_;
  std::vector<Plane> planes_;CommandWorldMinimum minimum_;
};
}
