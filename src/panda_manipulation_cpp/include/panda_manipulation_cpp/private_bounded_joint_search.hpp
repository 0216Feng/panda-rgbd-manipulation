#pragma once

#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/path_constraint_check.hpp"
#include "panda_manipulation_cpp/private_transfer_response.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>
#include <ompl/base/ScopedState.h>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/PathGeometric.h>
#include <ompl/geometric/PathSimplifier.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace panda_manipulation_cpp
{
class PrivateBoundedJointContext final : public planning_interface::PlanningContext
{
public:
  PrivateBoundedJointContext(const planning_scene::PlanningSceneConstPtr & scene,
    const planning_interface::MotionPlanRequest & request,double edge_fraction,rclcpp::Logger logger,bool clearance_screen=false)
  : PlanningContext("private_bounded_joint_transfer","panda_arm"),edge_fraction_(edge_fraction),logger_(logger),
    clearance_screen_(clearance_screen)
  {setPlanningScene(scene);setMotionPlanRequest(request);}

  void solve(planning_interface::MotionPlanResponse & result) override
  {
    const auto began=Clock::now();
    result.planner_id=getMotionPlanRequest().planner_id;
    std::size_t goals=0;ClearanceCounts clearance;
    try {result.trajectory=search(began,goals,clearance,result.error_code.val);}
    catch (const std::exception & error) {
      RCLCPP_ERROR(logger_,"Private bounded joint search: %s",error.what());
      result.trajectory.reset();result.error_code.val=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
    }
    result.planning_time=std::chrono::duration<double>(Clock::now()-began).count();
    RCLCPP_INFO(logger_,"PANDA_PRIVATE_BOUNDED_JOINT {\"policy\":\"private_bounded_joint_transfer_v1\",\"goal_samples\":%zu,\"edge_fraction\":%.12g,\"original_validity_retained\":true}",goals,edge_fraction_);
    if (clearance_screen_) {
      RCLCPP_INFO(logger_,"PANDA_PRIVATE_BOUNDED_CLEARANCE {\"policy\":\"private_bounded_world_clearance_v1\",\"minimum_m\":%.17g,\"queries\":%zu,\"rejected\":%zu,\"cache_hits\":%zu,\"query_limit\":%zu,\"original_validity_retained\":true}",
        private_bounded_clearance_floor_m,clearance.queries,clearance.rejected,clearance.cache_hits,private_bounded_clearance_query_limit);
      RCLCPP_INFO(logger_,"PANDA_PRIVATE_BOUNDED_PORTFOLIO {\"policy\":\"private_bounded_time_proxy_v1\",\"attempts\":%zu,\"valid_routes\":%zu,\"first_proxy_s\":%.12g,\"returned_proxy_s\":%.12g,\"maximum_attempts\":%zu,\"original_budget_retained\":true}",
        clearance.attempts,clearance.valid_routes,clearance.first_proxy_s,clearance.returned_proxy_s,private_bounded_portfolio_limit);
    }
  }

  void solve(planning_interface::MotionPlanDetailedResponse & result) override
  {
    planning_interface::MotionPlanResponse simple;
    solve(simple);
    result.error_code.val=simple.error_code.val;
    if (simple.trajectory) {
      result.trajectory={simple.trajectory};result.description={"plan"};result.processing_time={simple.planning_time};
    }
  }

  bool terminate() override {terminated_=true;return true;}
  void clear() override {terminated_=false;}

private:
  using Clock=std::chrono::steady_clock;
  struct ClearanceCounts {
    std::size_t queries=0,rejected=0,cache_hits=0,attempts=0,valid_routes=0;
    double first_proxy_s=0.,returned_proxy_s=0.;
  };
  robot_trajectory::RobotTrajectoryPtr search(Clock::time_point began,std::size_t & goal_count,
    ClearanceCounts & clearance_counts,std::int32_t & error)
  {
    namespace ob=ompl::base;
    namespace og=ompl::geometric;
    using Errors=moveit_msgs::msg::MoveItErrorCodes;
    error=Errors::INVALID_MOTION_PLAN;
    const auto & request=getMotionPlanRequest();
    const auto & scene=getPlanningScene();
    const auto & start=scene->getCurrentState();
    const auto * group=start.getRobotModel()->getJointModelGroup("panda_arm");
    if (!group || group->getVariableCount()!=7 || group->getActiveJointModels().size()!=7 ||
        request.goal_constraints.size()!=1 || request.goal_constraints[0].joint_constraints.size()!=7 ||
        request.num_planning_attempts!=1 || !std::isfinite(request.allowed_planning_time) ||
        request.allowed_planning_time<=0. || request.allowed_planning_time>5.) {return {};}
    const auto & names=group->getVariableNames();
    const auto & goal=request.goal_constraints[0].joint_constraints;
    const auto & input=request.start_state.joint_state;
    if (input.name.size()!=9 || input.position.size()!=9) {return {};}
    const auto deadline=began+std::chrono::duration<double>(request.allowed_planning_time);
    auto validity_deadline=deadline;
    auto stopped=[&] {return terminated_.load() || Clock::now()>=deadline;};
    PathConstraintCheck path(*scene,request.path_constraints);
    if (!path.active()) {return {};}
    auto space=std::make_shared<ob::RealVectorStateSpace>(7);
    ob::RealVectorBounds bounds(7);
    std::array<double,7> speed{};
    double squared_weights=0.;
    for (std::size_t i=0;i<7;++i) {
      const auto * joint=dynamic_cast<const moveit::core::RevoluteJointModel *>(group->getActiveJointModels()[i]);
      const auto & limit=start.getRobotModel()->getVariableBounds(names[i]);
      const auto it=std::find(input.name.begin(),input.name.end(),names[i]);
      if (!joint || joint->isContinuous() || joint->getVariableCount()!=1 || joint->getName()!=names[i] ||
          !limit.position_bounded_ || it==input.name.end() ||
          input.position[std::distance(input.name.begin(),it)]!=start.getVariablePosition(names[i]) ||
          goal[i].joint_name!=names[i] || !std::isfinite(goal[i].position) ||
          !std::isfinite(goal[i].tolerance_above) || !std::isfinite(goal[i].tolerance_below) ||
          goal[i].tolerance_above<0. || goal[i].tolerance_below<0.) {return {};}
      const auto weight=joint->getDistanceFactor();
      if (!std::isfinite(weight) || weight<=0.) {return {};}
      squared_weights+=weight*weight;
      if (clearance_screen_) {
        if (!limit.velocity_bounded_ || !std::isfinite(limit.max_velocity_) || limit.max_velocity_<=0.) {return {};}
        speed[i]=limit.max_velocity_*arm_timing_spec("ATTACHED_TRANSFER").velocity;
      }
      bounds.setLow(i,limit.min_position_);bounds.setHigh(i,limit.max_position_);
    }
    space->setBounds(bounds);
    auto si=std::make_shared<ob::SpaceInformation>(space);
    std::unique_ptr<CommandWorldClearance> clearance;
    // Exact states are reusable only inside this immutable request-local scene.
    std::map<std::array<double,7>,bool> clearance_cache;
    if (clearance_screen_) {
      const double remaining=std::chrono::duration<double>(deadline-Clock::now()).count();
      if (remaining<=0.) {error=Errors::TIMED_OUT;return {};}
      clearance=std::make_unique<CommandWorldClearance>(*scene,"panda_arm",remaining);
    }
    si->setStateValidityChecker([&](const ob::State * point) {
      if (terminated_.load() || Clock::now()>=validity_deadline) {return false;}
      const auto * values=point->as<ob::RealVectorStateSpace::StateType>()->values;
      if (!std::all_of(values,values+7,[](double value){return std::isfinite(value);})) {return false;}
      auto state=start;state.setJointGroupPositions(group,values);
      state.update();
      if (!state.satisfiesBounds() || !path.satisfied(state) || scene->isStateColliding(state)) {return false;}
      if (!clearance) {return true;}
      std::array<double,7> key;std::copy_n(values,key.size(),key.begin());
      const auto cached=clearance_cache.find(key);
      if (cached!=clearance_cache.end()) {++clearance_counts.cache_hits;return cached->second;}
      if (clearance_counts.queries>=private_bounded_clearance_query_limit) {
        return false;
      }
      ++clearance_counts.queries;
      const bool acceptable=clearance->measure(state).distance>=private_bounded_clearance_floor_m;
      if (!acceptable) {++clearance_counts.rejected;}
      clearance_cache.emplace(key,acceptable);
      return acceptable && !terminated_.load() && Clock::now()<validity_deadline;
    });
    // Cauchy-Schwarz: weighted L1 <= ||weights||2 * L2; do not coarsen original edge checks.
    const auto max_edge=group->getMaximumExtent(group->getActiveJointModelsBounds())*edge_fraction_;
    if (!std::isfinite(max_edge) || max_edge<=0.) {return {};}
    si->setStateValidityCheckingResolution(max_edge/(std::sqrt(squared_weights)*space->getMaximumExtent())*(1.-1e-8));
    si->setup();
    if (space->getLongestValidSegmentLength()*std::sqrt(squared_weights)>max_edge) {return {};}
    ob::ScopedState<ob::RealVectorStateSpace> initial(space);
    for (std::size_t i=0;i<7;++i) {initial[i]=start.getVariablePosition(names[i]);}
    if (!si->isValid(initial.get())) {return {};}
    auto goals=std::make_shared<ob::GoalStates>(si);
    for (int sample : {0,1,-1,2,-2}) {
      ob::ScopedState<ob::RealVectorStateSpace> target(space);
      for (std::size_t i=0;i<7;++i) {
        const double fraction=(i%2==0?1.:-1.)*sample*.2;
        target[i]=goal[i].position+fraction*(fraction>=0.?goal[i].tolerance_above:goal[i].tolerance_below);
      }
      if (si->isValid(target.get())) {goals->addState(target.get());}
    }
    goal_count=goals->getStateCount();
    if (!goal_count) {return {};}
    auto values=[](const ob::State * state) {return state->as<ob::RealVectorStateSpace::StateType>()->values;};
    auto solve_route=[&](const auto & until) -> std::unique_ptr<og::PathGeometric> {
      ++clearance_counts.attempts;
      validity_deadline=until;
      auto local_stop=[&] {return stopped() || Clock::now()>=until ||
        (clearance_screen_ && clearance_counts.queries>=private_bounded_clearance_query_limit);};
      auto problem=std::make_shared<ob::ProblemDefinition>(si);
      problem->addStartState(initial.get());problem->setGoal(goals);
      og::RRTConnect planner(si);planner.setRange(.18);planner.setProblemDefinition(problem);planner.setup();
      if (planner.solve(ob::PlannerTerminationCondition(local_stop))!=ob::PlannerStatus::EXACT_SOLUTION || local_stop()) {
        error=terminated_.load()?Errors::PREEMPTED:Errors::TIMED_OUT;return {};
      }
      const auto solution=std::dynamic_pointer_cast<og::PathGeometric>(problem->getSolutionPath());
      if (!solution || solution->getStateCount()<2 || solution->getStateCount()>4096) {return {};}
      const auto * first=values(solution->getState(0));
      const auto * last=values(solution->getState(solution->getStateCount()-1));
      for (std::size_t i=0;i<7;++i) {
        if (first[i]!=initial[i] || last[i]<goal[i].position-goal[i].tolerance_below ||
            last[i]>goal[i].position+goal[i].tolerance_above) {return {};}
      }
      auto route=std::make_unique<og::PathGeometric>(si);
      route->append(solution->getState(0));
      for (std::size_t i=0;i+1<solution->getStateCount();) {
        const auto end=std::min(i+24,solution->getStateCount()-1);
        if (si->checkMotion(solution->getState(i),solution->getState(end))) {route->append(solution->getState(end));}
        else {for (std::size_t j=i+1;j<=end;++j) {route->append(solution->getState(j));}}
        if (local_stop()) {error=terminated_.load()?Errors::PREEMPTED:Errors::TIMED_OUT;return {};}
        i=end;
      }
      ++clearance_counts.valid_routes;
      return route;
    };
    auto baseline=solve_route(deadline);
    if (!baseline) {return {};}
    auto proxy=[&](const og::PathGeometric & route) {
      double result=0.;
      for (std::size_t i=1;i<route.getStateCount();++i) {
        result+=private_joint_segment_time_proxy(values(route.getState(i-1)),values(route.getState(i)),speed);
      }
      return result;
    };
    if (clearance_screen_) {
      clearance_counts.first_proxy_s=clearance_counts.returned_proxy_s=proxy(*baseline);
      for (std::size_t i=1;i<private_bounded_portfolio_limit;++i) {
        const auto now=Clock::now();
        const double remaining=std::chrono::duration<double>(deadline-now).count();
        if (remaining<=.30 || terminated_.load() || clearance_counts.queries>=private_bounded_clearance_query_limit) {break;}
        const auto until=now+std::chrono::duration<double>(std::min(1.2,remaining-.20));
        auto alternative=solve_route(until);
        if (alternative) {
          const double candidate_proxy=proxy(*alternative);
          if (candidate_proxy<clearance_counts.returned_proxy_s-1e-9) {
            clearance_counts.returned_proxy_s=candidate_proxy;baseline=std::move(alternative);
          }
        }
      }
    }
    validity_deadline=deadline;
    const auto shorten_began=Clock::now();
    const double original_length=baseline->length();
    std::unique_ptr<og::PathGeometric> shortened;
    const double allowance=private_shortening_allowance(original_length,
      std::chrono::duration<double>(deadline-shorten_began).count());
    if (allowance>0.) {
      const auto optimize_until=shorten_began+std::chrono::duration<double>(allowance);
      // Reserve time for the simplifier's final checks and an independent path audit.
      validity_deadline=optimize_until+std::chrono::duration<double>(.12);
      try {
        auto candidate=std::make_unique<og::PathGeometric>(*baseline);
        og::PathSimplifier simplifier(si);
        const bool simplified=simplifier.simplify(*candidate,ob::PlannerTerminationCondition([&] {
          return terminated_.load() || Clock::now()>=optimize_until;
        }),false);
        const auto same=[&](const ob::State * a,const ob::State * b) {
          const auto * lhs=a->as<ob::RealVectorStateSpace::StateType>()->values;
          const auto * rhs=b->as<ob::RealVectorStateSpace::StateType>()->values;
          return std::equal(lhs,lhs+7,rhs);
        };
        if (simplified && candidate->getStateCount()>=2 && candidate->getStateCount()<=4096 &&
            private_path_is_shorter(candidate->length(),original_length) &&
            same(candidate->getState(0),baseline->getState(0)) &&
            same(candidate->getState(candidate->getStateCount()-1),baseline->getState(baseline->getStateCount()-1)) &&
            (!clearance_screen_ || proxy(*candidate)<clearance_counts.returned_proxy_s-1e-9) &&
            candidate->check() && !terminated_.load() && Clock::now()<validity_deadline) {
          if (clearance_screen_) {clearance_counts.returned_proxy_s=proxy(*candidate);}
          shortened=std::move(candidate);
        }
      } catch (const std::exception & failure) {
        RCLCPP_WARN(logger_,"Private path shortening discarded: %s",failure.what());
      }
      validity_deadline=deadline;
      RCLCPP_INFO(logger_,"PANDA_PRIVATE_BOUNDED_JOINT_SHORTENING {\"input_rad\":%.12g,\"returned_rad\":%.12g,\"adopted\":%s,\"wall_s\":%.12g,\"original_validity_retained\":true}",
        original_length,shortened?shortened->length():original_length,shortened?"true":"false",
        std::chrono::duration<double>(Clock::now()-shorten_began).count());
    }
    if (stopped()) {error=terminated_.load()?Errors::PREEMPTED:Errors::TIMED_OUT;return {};}
    auto trajectory=std::make_shared<robot_trajectory::RobotTrajectory>(start.getRobotModel(),"panda_arm");
    auto & selected=shortened?*shortened:*baseline;
    for (const auto * point : selected.getStates()) {
      auto state=start;state.setJointGroupPositions(group,point->as<ob::RealVectorStateSpace::StateType>()->values);
      state.update();trajectory->addSuffixWayPoint(state,0.);
    }
    if (stopped()) {error=terminated_.load()?Errors::PREEMPTED:Errors::TIMED_OUT;return {};}
    error=Errors::SUCCESS;return trajectory;
  }

  std::atomic<bool> terminated_{false};
  double edge_fraction_;
  rclcpp::Logger logger_;
  const bool clearance_screen_;
};
}  // namespace panda_manipulation_cpp
