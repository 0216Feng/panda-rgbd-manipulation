// Additional plan-only references for the v1.3 study. Never installed by the robot packages.
#include <moveit/ompl_interface/ompl_interface.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <ompl/geometric/planners/rrt/InformedRRTstar.h>
#include <ompl/geometric/planners/informedtrees/BITstar.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <ompl/base/goals/GoalLazySamples.h>
#include <thread>
#include <cmath>
#include <memory>
#include <string>
#include <type_traits>

namespace panda_optimizer_reference
{
namespace ob = ompl::base;
namespace og = ompl::geometric;
using Clock = std::chrono::steady_clock;

template<class Planner>
class Traced final : public Planner
{
public:
  explicit Traced(const ob::SpaceInformationPtr & si) : Planner(si) {}

  ob::PlannerStatus solve(const ob::PlannerTerminationCondition & stop) override
  {
    auto problem = this->getProblemDefinition();
    const auto old = problem->getIntermediateSolutionCallback();
    const auto start = Clock::now();
    const auto elapsed = [&]() {return std::chrono::duration<double>(Clock::now()-start).count();};
    auto goals=std::dynamic_pointer_cast<ob::GoalLazySamples>(problem->getGoal());
    if (!goals) {throw std::runtime_error("expected fixed Panda joint goals");}
    // MoveIt samples the goal asynchronously. The wait is inside the original
    // termination condition and first-solution clock.
    while (!goals->hasStates() && goals->couldSample() && !stop) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    const double wait = elapsed();
    if (stop || !goals->hasStates()) {
      RCLCPP_INFO(rclcpp::get_logger("optimizer_reference"), "OPT_NO_GOAL_V1 elapsed=%.9f",wait);
      return ob::PlannerStatus::TIMEOUT;
    }
    if constexpr (std::is_same_v<Planner, og::BITstar>) {
      if (this->getPruning()) {throw std::runtime_error("unexpected BITstar pruning");}
      RCLCPP_INFO(rclcpp::get_logger("optimizer_reference"), "OPT_BIT_V1 pruning=0");
    }
    if constexpr (std::is_same_v<Planner, og::InformedRRTstar>) {
      if (!this->getInformedSampling()) {throw std::runtime_error("informed sampling disabled");}
    }
    RCLCPP_INFO(rclcpp::get_logger("optimizer_reference"), "OPT_GOAL_V1 wait=%.9f count=%zu",wait,goals->getStateCount());
    // OMPL treats this model-based state space as a real vector for direct
    // sampling. Check the joint coordinate mapping and metric on each request.
    const auto space = this->getSpaceInformation()->getStateSpace();
    std::vector<double> a, b;
    space->copyToReals(a, problem->getStartState(0));
    space->copyToReals(b, goals->getState(0));
    if (a.size() != 7 || b.size() != 7) {throw std::runtime_error("wrong Panda dimension");}
    double l1 = 0;
    for (unsigned i=0; i<7; ++i) {l1 += std::abs(a[i] - b[i]);}
    const double native = space->distance(problem->getStartState(0), goals->getState(0));
    if (!std::isfinite(native) || std::abs(l1-native)>1e-9) {
      throw std::runtime_error("unexpected joint space distance");
    }
    double first = -1;
    unsigned reports = 0;
    problem->setIntermediateSolutionCallback(
      [&](const ob::Planner * planner, const std::vector<const ob::State *> & path, ob::Cost cost) {
        if (reports++ == 0) {first = elapsed();}
        if (old) {old(planner, path, cost);}
      });
    ob::PlannerStatus result;
    try {
      result = Planner::solve(stop);
    } catch (...) {
      problem->setIntermediateSolutionCallback(old);
      throw;
    }
    const double seconds = elapsed();
    problem->setIntermediateSolutionCallback(old);
    RCLCPP_INFO(rclcpp::get_logger("optimizer_reference"),
      "OPT_REF_V1 algorithm=%s exact=%d approx=%d first=%.9f elapsed=%.9f reports=%u iterations=%u",
      std::is_same_v<Planner, og::BITstar> ? "BITstar" : "InformedRRTstar",
      int(result == ob::PlannerStatus::EXACT_SOLUTION),
      int(result == ob::PlannerStatus::APPROXIMATE_SOLUTION), first, seconds,
      reports, static_cast<unsigned>(this->numIterations()));
    return result;
  }
};

class Manager final : public planning_interface::PlannerManager
{
public:
  bool initialize(const moveit::core::RobotModelConstPtr & model,
    const rclcpp::Node::SharedPtr & node, const std::string & ns) override
  {
    ompl_ = std::make_unique<ompl_interface::OMPLInterface>(model,node,ns);
    config_settings_ = ompl_->getPlannerConfigurations();
    add<og::InformedRRTstar>("geometric::InformedRRTstar");
    add<og::BITstar>("geometric::BITstar");
    return true;
  }
  std::string getDescription() const override {return "Instrumented OMPL references";}
  bool canServiceRequest(const planning_interface::MotionPlanRequest & req) const override
  {
    return req.group_name=="panda_arm" && req.trajectory_constraints.constraints.empty() &&
      (req.planner_id=="InformedRRTstarkConfigDefault" || req.planner_id=="BITstarkConfigDefault");
  }
  planning_interface::PlanningContextPtr getPlanningContext(
    const planning_scene::PlanningSceneConstPtr & scene,
    const planning_interface::MotionPlanRequest & req,
    moveit_msgs::msg::MoveItErrorCodes & error) const override
  {
    if (canServiceRequest(req)) {
      auto ctx=ompl_->getPlanningContext(scene,req,error);
      if (ctx) {
        const auto & setup=ctx->getOMPLSimpleSetup();
        const auto & planner=setup->getPlanner();
        const auto & obj=setup->getProblemDefinition()->getOptimizationObjective();
        if (std::dynamic_pointer_cast<ob::PathLengthOptimizationObjective>(obj) &&
          ((req.planner_id=="InformedRRTstarkConfigDefault" &&
          std::dynamic_pointer_cast<Traced<og::InformedRRTstar>>(planner)) ||
          (req.planner_id=="BITstarkConfigDefault" &&
          std::dynamic_pointer_cast<Traced<og::BITstar>>(planner))))
        {
          RCLCPP_INFO(rclcpp::get_logger("optimizer_reference"),
            "OPT_CONTEXT_V1 name=%s budget=%.9f resolution=%.12g",req.planner_id.c_str(),
            req.allowed_planning_time,setup->getSpaceInformation()->getStateValidityCheckingResolution());
          return ctx;
        }
      }
    }
    error.val=moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
    return {};
  }
private:
  template<class Planner>
  void add(const std::string & type)
  {
    ompl_->getPlanningContextManager().registerPlannerAllocator(type,
      [](const ob::SpaceInformationPtr & si, const std::string & name,
        const ompl_interface::ModelBasedPlanningContextSpecification & spec) -> ob::PlannerPtr {
        auto planner=std::make_shared<Traced<Planner>>(si);
        planner->setName(name);
        planner->params().setParams(spec.config_,true);
        // OMPL 1.7 crashed in bestPathFromGoalToStart during publication on
        // the training barrier. Retain the graph instead of pruning it.
        if constexpr (std::is_same_v<Planner, og::BITstar>) {
          planner->setPruning(false);
        }
        return planner;
      });
  }
  std::unique_ptr<ompl_interface::OMPLInterface> ompl_;
};
}  // namespace panda_optimizer_reference
PLUGINLIB_EXPORT_CLASS(panda_optimizer_reference::Manager, planning_interface::PlannerManager)
