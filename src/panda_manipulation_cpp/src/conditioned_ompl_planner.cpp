#include "panda_manipulation_cpp/conditioning_policy.hpp"
#ifdef PANDA_FAST_SOFT_COST
#include "panda_manipulation_cpp/conditioning_chain.hpp"
#include <rclcpp/logging.hpp>
#include <rclcpp/logger.hpp>
#endif
#include "panda_manipulation_cpp/conditioning_cache.hpp"
#include "panda_manipulation_cpp/conditioning_robot_state.hpp"
#include "panda_manipulation_cpp/msg/conditioned_plan_report.hpp"

#ifdef PANDA_FEASIBLE_FIRST
#include "panda_manipulation_cpp/feasible_first.hpp"
#endif
#include <moveit/ompl_interface/ompl_interface.hpp>
#include <moveit/ompl_interface/detail/state_validity_checker.hpp>
#include <moveit/ompl_interface/parameterization/joint_space/joint_model_state_space.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/goals/GoalLazySamples.h>
#include <ompl/base/ScopedState.h>
#include "panda_manipulation_cpp/conditioning_quadrature.hpp"
#include "panda_manipulation_cpp/conditioning_reference.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <atomic>
#include <memory>

namespace panda_manipulation_cpp
{
namespace ob = ompl::base;
using Report = msg::ConditionedPlanReport;

class StateEvaluator
{
public:
  explicit StateEvaluator(const ompl_interface::ModelBasedPlanningContextPtr & context,
    ConditioningPolicy policy, const std::string & tip, std::size_t cache_capacity, bool single_copy,
    bool adaptive_cost, bool reference_audit)
  : space(context->getOMPLStateSpace()), initial(context->getCompleteInitialRobotState()),
    group(context->getJointModelGroup()), policy(std::move(policy)), single_copy(single_copy),
    adaptive_cost(adaptive_cost), reference_audit(reference_audit),
    cache(cache_capacity, cache_capacity == 0 ? 1 : (group ? group->getVariableCount() : 0))
  {
    link = initial.getRobotModel()->getLinkModel(tip);
    if (!link || !group || !group->isChain() || group->getVariableCount() < 3) {
      throw std::invalid_argument("conditioning requires a chain and a known tip");
    }
    if ((cache_capacity != 0 || adaptive_cost || reference_audit) &&
        (!std::dynamic_pointer_cast<ompl_interface::JointModelStateSpace>(space) ||
         space->getDimension() != group->getVariableCount() ||
         group->getActiveJointModels().size() != group->getVariableCount())) {
      throw std::invalid_argument("metric cache or adaptive cost requires one-DOF bounded joint-space variables");
    }
    const auto & links = group->getLinkModelNames();
    if (reference_audit && std::any_of(group->getActiveJointModels().begin(),
        group->getActiveJointModels().end(), [](const auto * joint) {
          return joint->getType() != moveit::core::JointModel::REVOLUTE;
        })) {
      throw std::invalid_argument("reference audit requires bounded revolute variables");
    }
    if (std::find(links.begin(), links.end(), tip) == links.end()) {
      throw std::invalid_argument("conditioning tip must belong to planning group");
    }
    for (const auto & name : group->getVariableNames()) {
      const auto & bounds = initial.getRobotModel()->getVariableBounds(name);
      if (!bounds.position_bounded_) {
        throw std::invalid_argument("conditioning requires bounded joints");
      }
      lower.push_back(bounds.min_position_);
      upper.push_back(bounds.max_position_);
    }
#ifdef PANDA_FAST_SOFT_COST
    if (!this->policy.hard_constraints && !single_copy && !adaptive_cost &&
      !reference_audit && !cache_capacity && space->getDimension() == 7 &&
      std::dynamic_pointer_cast<ompl_interface::JointModelStateSpace>(space))
    {
      chain = ConditioningChain::make(group, link);
    }
#endif
  }

  ConditioningMetrics evaluate(moveit::core::RobotState state) const
  {
    return evaluate_local_conditioning_state(state, group, link, lower, upper, policy).metrics;
  }

  ConditioningMetrics evaluate(const ob::State * state) const
  {
    const ConditioningCallbackTiming::Scope timing(metric_profile);
    const auto compute = [this, state]() {
      auto robot = initial;
      space->copyToRobotState(robot, state);
      if (!single_copy) {return evaluate(std::move(robot));}
      const auto number = ++single_copy_computations;
      if (single_copy_parity_failures.load() != 0) {return ConditioningMetrics{};}
      // Sample the unchanged by-value path before updating the local state caches.
      ConditioningMetrics reference;
      if (number % 256 == 0) {
        ++single_copy_parity_checks;
        reference = evaluate(robot);
      }
      const auto metrics = evaluate_local_conditioning_state(robot, group, link, lower, upper, policy).metrics;
      if (number % 256 == 0 && !conditioning_metrics_equal(reference, metrics)) {
        ++single_copy_parity_failures;
        return ConditioningMetrics{};
      }
      return metrics;
    };
    if (!cache.enabled()) {return cache.compute_uncached(compute);}
    // The initial non-group state, model, tip and policy are immutable for this request.
    std::vector<double> positions;
    positions.reserve(group->getVariableCount());
    for (std::size_t index = 0; index < group->getVariableCount(); ++index) {
      const auto address = space->getValueAddressAtIndex(const_cast<ob::State *>(state), index);
      if (!address) {return cache.get_or_compute({}, compute);}
      positions.push_back(*address);
    }
    return cache.get_or_compute(positions, compute);
  }

#ifdef PANDA_FAST_SOFT_COST
  std::optional<ConditioningChain> chain;
  std::atomic<std::uint64_t> accelerated{0}, checks{0}, mismatches{0};
  std::atomic<double> max_error{0};

  std::optional<double> fast_cost(const ob::State * state)
  {
    if (!chain) {return std::nullopt;}
    ConditioningChain::Joints q;
    for (std::size_t i = 0; i < q.size(); ++i) {
      const auto * value = space->getValueAddressAtIndex(const_cast<ob::State *>(state), i);
      if (!value) {return std::nullopt;}
      q[i] = *value;
    }
    const auto estimate = chain->density(q, policy);
    if (!estimate) {return std::nullopt;}
    const auto n = ++accelerated;
    if (n == 1 || n % 256 == 0) {
      auto robot = initial;
      space->copyToRobotState(robot, state);
      const auto reference = evaluate(std::move(robot));
      const double error = reference.finite ?
        std::abs(*estimate - reference.density) / reference.density : 1.0;
      ++checks;
      auto previous = max_error.load();
      while (previous < error && !max_error.compare_exchange_weak(previous, error)) {}
      if (!(error <= 1e-8)) {++mismatches;}
    }
    return estimate;
  }
#endif

#ifdef PANDA_FEASIBLE_FIRST
  planning_scene::PlanningSceneConstPtr clearance_scene;
  std::shared_ptr<staged::ShortcutDeadline> deadline;
  std::atomic<std::uint64_t> clearance_queries{0}, clearance_rejections{0};

  bool has_clearance(const ob::State * state)
  {
    if (!clearance_scene || clearance_scene->getWorld()->size() == 0) {return true;}
    ++clearance_queries;
    auto robot = initial;
    space->copyToRobotState(robot, state);
    robot.update();
    collision_detection::DistanceRequest req;
    req.enable_signed_distance = true;
    req.distance_threshold = 0.008;
    req.acm = &clearance_scene->getAllowedCollisionMatrix();
    collision_detection::DistanceResult result;
    clearance_scene->getCollisionEnv()->distanceRobot(req, result, robot);
    if (staged::enough_clearance(result.minimum_distance.distance)) {return true;}
    ++clearance_rejections;
    return false;
  }
#endif

  ompl_interface::ModelBasedStateSpacePtr space;
  moveit::core::RobotState initial;
  const moveit::core::JointModelGroup * group;
  const moveit::core::LinkModel * link;
  ConditioningPolicy policy;
  const bool single_copy;
  const bool adaptive_cost;
  const bool reference_audit;
  std::vector<double> lower, upper;
  std::atomic<std::uint64_t> rejected{0};
  std::atomic<std::uint64_t> cost_evaluations{0};
  mutable ConditioningCallbackTiming metric_profile;
  ConditioningCallbackTiming validity_profile;
  ConditioningCallbackTiming objective_profile;
  mutable ConditioningMetricCache cache;
  mutable std::atomic<std::uint64_t> single_copy_computations{0};
  mutable std::atomic<std::uint64_t> single_copy_parity_checks{0};
  mutable std::atomic<std::uint64_t> single_copy_parity_failures{0};
  mutable std::atomic<std::uint64_t> integration_edges{0};
  mutable std::atomic<std::uint64_t> integration_samples{0};
  mutable std::atomic<std::uint64_t> integration_rejections{0};
  mutable std::atomic<double> integration_max_accepted_relative_error{0};
};

class ConditionedValidity final : public ompl_interface::StateValidityChecker
{
public:
  ConditionedValidity(const ompl_interface::ModelBasedPlanningContext * context,
    std::shared_ptr<ompl_interface::StateValidityChecker> original,
    std::shared_ptr<StateEvaluator> evaluator)
  : ompl_interface::StateValidityChecker(context), original_(std::move(original)),
    evaluator_(std::move(evaluator)) {}

  using ompl_interface::StateValidityChecker::isValid;

  bool isValid(const ob::State * state, bool verbose) const override
  {
    if (!original_->isValid(state, verbose)) {
      return false;
    }
    return allowed(state);
  }

  bool isValid(const ob::State * state, double & distance, bool verbose) const override
  {
    return original_->isValid(state, distance, verbose) && allowed(state);
  }

  double clearance(const ob::State * state) const override {return original_->clearance(state);}
  double cost(const ob::State * state) const override {return original_->cost(state);}

private:
  bool allowed(const ob::State * state) const
  {
#ifdef PANDA_FEASIBLE_FIRST
    if (evaluator_->deadline && evaluator_->deadline->expired()) {return false;}
#endif
    const ConditioningCallbackTiming::Scope timing(evaluator_->validity_profile);
    bool valid = conditioning_allowed(evaluator_->evaluate(state), evaluator_->policy);
#ifdef PANDA_FEASIBLE_FIRST
    valid = valid && evaluator_->has_clearance(state);
#endif
    if (!valid) {
      ++evaluator_->rejected;
      // Keep MoveIt's state cache consistent with the additional rejection.
      const_cast<ob::State *>(state)->as<ompl_interface::ModelBasedStateSpace::StateType>()->markInvalid();
    }
    return valid;
  }

  std::shared_ptr<ompl_interface::StateValidityChecker> original_;
  std::shared_ptr<StateEvaluator> evaluator_;
};

class ConditioningObjective final : public ob::StateCostIntegralObjective
{
public:
  ConditioningObjective(const ob::SpaceInformationPtr & si, std::shared_ptr<StateEvaluator> evaluator)
  : StateCostIntegralObjective(si, true), evaluator_(std::move(evaluator))
  {
    description_ = "Translational Jacobian and joint-limit path integral";
  }

  ob::Cost stateCost(const ob::State * state) const override
  {
    const ConditioningCallbackTiming::Scope timing(evaluator_->objective_profile);
    ++evaluator_->cost_evaluations;
#ifdef PANDA_FAST_SOFT_COST
    if (evaluator_->chain) {
      const ConditioningCallbackTiming::Scope metric(evaluator_->metric_profile);
      const auto result = evaluator_->cache.compute_uncached([&]() {
        const auto value = evaluator_->fast_cost(state);
        if (value) {
          ConditioningMetrics result;
          result.finite = true;
          result.density = *value;
          return result;
        }
        auto robot = evaluator_->initial;
        evaluator_->space->copyToRobotState(robot, state);
        return evaluator_->evaluate(std::move(robot));
      });
      return ob::Cost(result.finite ? result.density : 201.0);
    }
#endif
    const auto metrics = evaluator_->evaluate(state);
    return ob::Cost(metrics.finite ? metrics.density :
      (evaluator_->adaptive_cost ? std::numeric_limits<double>::infinity() : 201.0));
  }

  ob::Cost motionCost(const ob::State * from, const ob::State * to) const override
  {
#ifdef PANDA_FEASIBLE_FIRST
    if (evaluator_->deadline) {
      return ob::Cost(staged::fine_cost(si_, from, to, *this));
    }
#endif
    if (!evaluator_->adaptive_cost) {
      return StateCostIntegralObjective::motionCost(from, to);
    }
    ++evaluator_->integration_edges;
    ob::ScopedState<> sample(evaluator_->space);
    const auto integral = conditioning_motion_integral(si_->distance(from, to),
      [this, from, to, &sample](double fraction) {
        const ob::State * state = from;
        if (fraction == 1.0) {
          state = to;
        } else if (fraction != 0.0) {
          evaluator_->space->interpolate(from, to, fraction, sample.get());
          state = sample.get();
        }
        return stateCost(state).value();
      });
    evaluator_->integration_samples.fetch_add(integral.samples, std::memory_order_relaxed);
    if (!integral.valid) {
      ++evaluator_->integration_rejections;
      return ob::Cost(std::numeric_limits<double>::infinity());
    }
    auto previous = evaluator_->integration_max_accepted_relative_error.load(std::memory_order_relaxed);
    while (previous < integral.reported_relative_error &&
      !evaluator_->integration_max_accepted_relative_error.compare_exchange_weak(
        previous, integral.reported_relative_error, std::memory_order_relaxed)) {}
    return ob::Cost(integral.cost);
  }

private:
  std::shared_ptr<StateEvaluator> evaluator_;
};

class AuditedContext final : public planning_interface::PlanningContext
{
public:
  AuditedContext(ompl_interface::ModelBasedPlanningContextPtr context,
    std::shared_ptr<StateEvaluator> evaluator, rclcpp::Publisher<Report>::SharedPtr publisher,
    bool objective_enabled)
  : PlanningContext(context->getName(), context->getGroupName()), context_(std::move(context)),
    evaluator_(std::move(evaluator)), publisher_(std::move(publisher)), objective_enabled_(objective_enabled)
  {
    setPlanningScene(context_->getPlanningScene());
    setMotionPlanRequest(context_->getMotionPlanRequest());
  }

  void solve(planning_interface::MotionPlanResponse & result) override
  {
    const auto started = std::chrono::steady_clock::now();
    context_->solve(result);
    solve_wall_time_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (!audit(result.trajectory, result.error_code.val)) {
      result.error_code = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      result.trajectory.reset();
    }
  }

  void solve(planning_interface::MotionPlanDetailedResponse & result) override
  {
    const auto started = std::chrono::steady_clock::now();
    context_->solve(result);
    solve_wall_time_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (!audit(result.trajectory.empty() ? nullptr : result.trajectory.back(), result.error_code.val)) {
      result.error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      result.trajectory.clear();
    }
  }

  bool terminate() override {return context_->terminate();}
  void clear() override {context_->clear();}

private:
  bool audit_reference_edge(const moveit::core::RobotState & previous,
    const moveit::core::RobotState & current, double maximum_joint_delta, Report & report)
  {
    const auto started = std::chrono::steady_clock::now();
    ++report.reference_checked_edges;
    bool passed = false;
    try {
      ob::ScopedState<> from(evaluator_->space), to(evaluator_->space), sample(evaluator_->space);
      evaluator_->space->copyToOMPLState(from.get(), previous);
      evaluator_->space->copyToOMPLState(to.get(), current);
      const double distance = context_->getOMPLSimpleSetup()->getSpaceInformation()->distance(from.get(), to.get());
      const auto used = report.reference_density_samples + report.reference_adaptive_samples;
      const auto comparison = conditioning_reference_edge(distance, maximum_joint_delta,
        [this, &from, &to, &sample](double fraction) {
          evaluator_->space->interpolate(from.get(), to.get(), fraction, sample.get());
          auto robot = evaluator_->initial;
          evaluator_->space->copyToRobotState(robot, sample.get());
          const auto metrics = evaluator_->evaluate(std::move(robot));
          return metrics.finite ? metrics.density : std::numeric_limits<double>::infinity();
        }, used < conditioning_reference_budget ? conditioning_reference_budget - used : 0);
      report.reference_density_samples += comparison.reference_samples;
      report.reference_adaptive_samples += comparison.adaptive_samples;
      bool finite_aggregate = true;
      if (comparison.valid) {
        const double coarse = report.reference_coarse_cost + comparison.coarse_cost;
        const double fine = report.reference_fine_cost + comparison.fine_cost;
        const double adaptive = report.reference_adaptive_cost + comparison.adaptive_cost;
        const double path_length = report.reference_ompl_path_length + distance;
        finite_aggregate = std::isfinite(coarse) && std::isfinite(fine) &&
          std::isfinite(adaptive) && std::isfinite(path_length);
        if (finite_aggregate) {
          report.reference_coarse_cost = coarse;
          report.reference_fine_cost = fine;
          report.reference_adaptive_cost = adaptive;
          report.reference_ompl_path_length = path_length;
        }
        report.reference_max_coarse_fine_relative_error = std::max(
          report.reference_max_coarse_fine_relative_error, comparison.coarse_fine_relative_error);
        report.reference_max_adaptive_fine_relative_error = std::max(
          report.reference_max_adaptive_fine_relative_error, comparison.adaptive_fine_relative_error);
      }
      passed = comparison.passed && finite_aggregate;
      if (!passed) {
        report.reference_reason = comparison.reason.empty() ? "nonfinite reference aggregate" : comparison.reason;
      }
    } catch (const std::exception &) {
      report.reference_reason = "reference edge state conversion failed";
    }
    report.reference_audit_elapsed_s += std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
    if (!passed) {
      ++report.reference_failed_edges;
      report.reason = report.reference_reason;
    }
    return passed;
  }

  bool audit(const robot_trajectory::RobotTrajectoryPtr & trajectory, int code)
  {
    const auto started = std::chrono::steady_clock::now();
    const auto goal = std::dynamic_pointer_cast<ob::GoalLazySamples>(
      context_->getOMPLSimpleSetup()->getProblemDefinition()->getGoal());
    if (goal) {goal->stopSampling();}
    Report report;
    report.planner_id = request_.planner_id;
    report.objective_enabled = objective_enabled_;
    report.hard_constraints = evaluator_->policy.hard_constraints;
    report.search_cost_evaluations = evaluator_->cost_evaluations.load();
    report.rejected_states = evaluator_->rejected.load();
#ifdef PANDA_FEASIBLE_FIRST
    if (evaluator_->clearance_scene) {
      RCLCPP_INFO(rclcpp::get_logger("feasible_first"), "WORLD_MARGIN_V1 checks=%llu rejected=%llu",
        static_cast<unsigned long long>(evaluator_->clearance_queries.load()),
        static_cast<unsigned long long>(evaluator_->clearance_rejections.load()));
    }
#endif
    report.profiling_schema_version = 1;
    report.search_metric_evaluations = evaluator_->metric_profile.calls.load();
    report.search_metric_elapsed_ns = evaluator_->metric_profile.elapsed_ns.load();
    report.conditioning_validity_calls = evaluator_->validity_profile.calls.load();
    report.conditioning_validity_elapsed_ns = evaluator_->validity_profile.elapsed_ns.load();
    report.objective_elapsed_ns = evaluator_->objective_profile.elapsed_ns.load();
    report.solve_wall_time_s = solve_wall_time_s_;
    const auto cache_stats = evaluator_->cache.stats();
    report.metric_cache_capacity = cache_stats.capacity;
    report.metric_cache_schema_version = 1;
    report.metric_cache_entries = cache_stats.entries;
    report.metric_cache_hits = cache_stats.hits;
    report.metric_computations = cache_stats.computations;
    report.metric_cache_evictions = cache_stats.evictions;
    report.metric_invalid_inputs = cache_stats.invalid_inputs;
    report.metric_cache_parity_checks = cache_stats.parity_checks;
    report.metric_cache_parity_failures = cache_stats.parity_failures;
    report.state_evaluation_schema_version = 1;
    report.single_copy_evaluation = evaluator_->single_copy;
    report.single_copy_computations = evaluator_->single_copy_computations.load();
    report.single_copy_parity_checks = evaluator_->single_copy_parity_checks.load();
    report.single_copy_parity_failures = evaluator_->single_copy_parity_failures.load();
    report.integration_schema_version = 1;
    report.quadrature_boost_version = BOOST_VERSION;
    report.adaptive_cost_integration = evaluator_->adaptive_cost;
    report.integration_edges = evaluator_->integration_edges.load();
    report.integration_samples = evaluator_->integration_samples.load();
    report.integration_rejections = evaluator_->integration_rejections.load();
    report.integration_max_accepted_relative_error = evaluator_->integration_max_accepted_relative_error.load();
    report.reference_schema_version = 1;
    report.reference_audit_enabled = evaluator_->reference_audit;
    report.reference_coarse_max_step_rad = evaluator_->reference_audit ? conditioning_reference_step : 0;
    report.reference_fine_max_step_rad = evaluator_->reference_audit ? conditioning_reference_step / 2 : 0;
    const auto problem = context_->getOMPLSimpleSetup()->getProblemDefinition();
    report.solution_available = problem && problem->hasSolution();
    report.approximate_solution = report.solution_available && problem->hasApproximateSolution();
    report.solution_difference = report.solution_available ? problem->getSolutionDifference() : -1.0;
    report.min_sigma = 1e12;
    report.min_joint_margin = 0.5;
    report.reason = "planner did not return a successful trajectory";
    bool valid = cache_stats.parity_failures == 0 && report.single_copy_parity_failures == 0 &&
      code == moveit_msgs::msg::MoveItErrorCodes::SUCCESS &&
      report.solution_available && !report.approximate_solution &&
      std::isfinite(report.solution_difference) && report.solution_difference >= 0 && trajectory &&
      trajectory->getWayPointCount() > 0;
#ifdef PANDA_FAST_SOFT_COST
    if (objective_enabled_) {
      RCLCPP_INFO(rclcpp::get_logger("conditioning_chain"),
        "SOFT_COST_V1 accelerated=%llu checks=%llu mismatches=%llu max_relative_error=%.17g",
        static_cast<unsigned long long>(evaluator_->accelerated.load()),
        static_cast<unsigned long long>(evaluator_->checks.load()),
        static_cast<unsigned long long>(evaluator_->mismatches.load()), evaluator_->max_error.load());
      if (evaluator_->mismatches.load()) {
        valid = false;
        report.reason = "fast soft cost parity violation";
      }
    }
#endif
    if (valid) {
      report.reason.clear();
      report.reference_audit_performed = evaluator_->reference_audit;
      for (std::size_t i = 0; i < trajectory->getWayPointCount() && valid; ++i) {
        const auto & current = trajectory->getWayPoint(i);
        const auto & previous = trajectory->getWayPoint(i == 0 ? 0 : i - 1);
        std::vector<double> q, p;
        current.copyJointGroupPositions(evaluator_->group, q);
        previous.copyJointGroupPositions(evaluator_->group, p);
        double step = 0, length = 0;
        for (std::size_t j = 0; j < q.size(); ++j) {
          step = std::max(step, std::abs(q[j] - p[j]));
          length += (q[j] - p[j]) * (q[j] - p[j]);
        }
        if (!std::isfinite(step) || !std::isfinite(length) || step > 1.5) {
          report.reason = "nonfinite or excessive joint waypoint jump";
          valid = false;
          break;
        }
        report.max_joint_step = std::max(report.max_joint_step, step);
        report.joint_path_length += std::sqrt(length);
        const std::size_t subdivisions = std::max<std::size_t>(1, std::ceil(step / 0.02));
        double density_sum = 0;
        for (std::size_t k = 0; k <= subdivisions; ++k) {
          if (report.checked_samples >= 50000) {
            report.reason = "trajectory audit sample budget exceeded";
            valid = false;
            break;
          }
          ++report.checked_samples;
          auto sample = previous;
          previous.interpolate(current, static_cast<double>(k) / subdivisions, sample);
          sample.update();
          const auto metrics = evaluator_->evaluate(sample);
          if (!conditioning_allowed(metrics, evaluator_->policy) ||
              !sample.satisfiesBounds(evaluator_->group) ||
              !planning_scene_->isStateValid(sample, request_.path_constraints, group_, false)) {
            report.reason = "trajectory audit rejected bounds, collision, path constraint or conditioning";
            valid = false;
            break;
          }
          report.min_sigma = std::min(report.min_sigma, metrics.sigma_min);
          report.max_condition = std::max(report.max_condition, metrics.condition);
          report.min_joint_margin = std::min(report.min_joint_margin, metrics.joint_margin);
          density_sum += metrics.density * (k == 0 || k == subdivisions ? 0.5 : 1.0);
        }
        report.integrated_cost += std::sqrt(length) * density_sum / subdivisions;
        if (valid && evaluator_->reference_audit && i > 0 && step > 0) {
          valid = audit_reference_edge(previous, current, step, report);
        }
      }
    }
    report.reference_audit_passed = evaluator_->reference_audit && valid;
    report.success = valid;
    if (cache_stats.parity_failures != 0) {report.reason = "metric cache parity violation";}
    if (report.single_copy_parity_failures != 0) {report.reason = "single-copy metric parity violation";}
    if (report.checked_samples == 0) {
      report.min_sigma = 0;
      report.min_joint_margin = 0;
    }
    report.audit_wall_time_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    publisher_->publish(report);
    // Preserve upstream failure codes rather than relabeling a failed search.
    return valid || code != moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  }

  ompl_interface::ModelBasedPlanningContextPtr context_;
  std::shared_ptr<StateEvaluator> evaluator_;
  rclcpp::Publisher<Report>::SharedPtr publisher_;
  bool objective_enabled_;
  double solve_wall_time_s_{0};
};

class ConditionedOmplPlannerManager final : public planning_interface::PlannerManager
{
public:
  bool initialize(const moveit::core::RobotModelConstPtr & model,
    const rclcpp::Node::SharedPtr & node, const std::string & ns) override
  {
    auto parameter = [&node, &ns](const std::string & key, auto default_value) {
      const std::string name = ns + ".conditioning." + key;
      using T = decltype(default_value);
      return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
        node->declare_parameter<T>(name, default_value);
    };
    try {
      policy_.singularity_weight = parameter("singularity_weight", 2.0);
      policy_.joint_limit_weight = parameter("joint_limit_weight", 1.0);
      policy_.sigma_reference = parameter("sigma_reference", 0.05);
      policy_.max_condition = parameter("max_condition", 100.0);
      policy_.min_joint_margin = parameter("min_joint_margin", 0.02);
      policy_.hard_constraints = parameter("hard_constraints", false);
      objective_enabled_ = parameter("objective_enabled", true);
      single_copy_ = parameter("single_copy_evaluation", false);
      adaptive_cost_ = parameter("adaptive_cost_integration", false);
      reference_audit_ = parameter("reference_audit", false);
      const auto capacity = parameter("metric_cache_capacity", std::int64_t(0));
      if (capacity < 0 || capacity > 32768) {
        throw std::invalid_argument("metric cache capacity must be in [0, 32768]");
      }
      cache_capacity_ = static_cast<std::size_t>(capacity);
      if (single_copy_ && cache_capacity_ != 0) {
        throw std::invalid_argument("single-copy diagnosis requires metric cache disabled");
      }
      if (adaptive_cost_ && (!objective_enabled_ || single_copy_ || cache_capacity_ != 0)) {
        throw std::invalid_argument("adaptive cost requires objective enabled and other optimizations disabled");
      }
      if (reference_audit_ && (!objective_enabled_ || single_copy_ || cache_capacity_ != 0)) {
        throw std::invalid_argument("reference audit requires objective enabled and other optimizations disabled");
      }
      tip_ = parameter("tip_link", std::string("panda_link8"));
      policy_.validate();
      interface_ = std::make_unique<ompl_interface::OMPLInterface>(model, node, ns);
      config_settings_ = interface_->getPlannerConfigurations();
      publisher_ = node->create_publisher<Report>("/conditioned_ompl_report",
        rclcpp::QoS(100).reliable().transient_local());
      return true;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Conditioned OMPL initialization: %s", error.what());
      return false;
    }
  }

  std::string getDescription() const override {return "Conditioned OMPL (opt-in)";}
  bool canServiceRequest(const planning_interface::MotionPlanRequest & req) const override
  {return interface_ && !req.group_name.empty() && req.trajectory_constraints.constraints.empty();}

  void setPlannerConfigurations(const planning_interface::PlannerConfigurationMap & configs) override
  {
    interface_->setPlannerConfigurations(configs);
    config_settings_ = interface_->getPlannerConfigurations();
  }

  planning_interface::PlanningContextPtr getPlanningContext(
    const planning_scene::PlanningSceneConstPtr & scene,
    const planning_interface::MotionPlanRequest & req,
    moveit_msgs::msg::MoveItErrorCodes & error) const override
  {
    if (!canServiceRequest(req)) {
      error.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      return {};
    }
    auto context = interface_->getPlanningContext(scene, req, error);
    if (!context) {return {};}
    if (context->getSpecification().constrained_state_space_) {
      error.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      return {};
    }
    try {
      auto evaluator = std::make_shared<StateEvaluator>(
        context, policy_, tip_, cache_capacity_, single_copy_, adaptive_cost_, reference_audit_);
      auto setup = context->getOMPLSimpleSetup();
      auto si = setup->getSpaceInformation();
      // MoveIt goal sampling casts to its concrete checker and uses verbose overloads.
      auto goal = std::dynamic_pointer_cast<ob::GoalLazySamples>(setup->getProblemDefinition()->getGoal());
      if (goal) {goal->stopSampling();}
      auto original = std::dynamic_pointer_cast<ompl_interface::StateValidityChecker>(
        si->getStateValidityChecker());
      if (!original) {throw std::runtime_error("missing upstream state validity checker");}
      si->setStateValidityChecker(std::make_shared<ConditionedValidity>(context.get(), original, evaluator));
      if (objective_enabled_) {
        setup->setOptimizationObjective(std::make_shared<ConditioningObjective>(si, evaluator));
        // configure() may already have set up the planner with its old objective.
        auto planner = setup->getPlanner();
        if (!planner) {throw std::runtime_error("missing configured upstream planner");}
        planner->clear();
        planner->setup();
        setup->setPlanner(planner);
      }
#ifdef PANDA_FEASIBLE_FIRST
      if (req.planner_id == "RRTConnectkConfigDefault" && evaluator->chain &&
        req.group_name == "panda_arm" && req.allowed_planning_time > 0.05)
      {
        if (!scene) {throw std::runtime_error("missing clearance scene");}
        evaluator->clearance_scene = scene;
        auto original_planner = std::dynamic_pointer_cast<ompl::geometric::RRTConnect>(
          setup->getPlanner());
        if (!original_planner) {throw std::runtime_error("expected RRTConnect");}
        evaluator->deadline = std::make_shared<staged::ShortcutDeadline>();
        auto planner = std::make_shared<staged::FeasibleFirst>(
          si, req.allowed_planning_time, objective_enabled_, evaluator->deadline);
        planner->setRange(staged::extension_range(original_planner->getRange()));
        setup->setPlanner(planner);
        context->simplifySolutions(false);
      }
#endif
      return std::make_shared<AuditedContext>(context, evaluator, publisher_, objective_enabled_);
    } catch (const std::exception &) {
      error.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_MOTION_PLAN;
      return {};
    }
  }

private:
  ConditioningPolicy policy_;
  bool objective_enabled_{true};
  bool single_copy_{false};
  bool adaptive_cost_{false};
  bool reference_audit_{false};
  std::size_t cache_capacity_{0};
  std::string tip_;
  std::unique_ptr<ompl_interface::OMPLInterface> interface_;
  rclcpp::Publisher<Report>::SharedPtr publisher_;
};
}  // namespace panda_manipulation_cpp

PLUGINLIB_EXPORT_CLASS(panda_manipulation_cpp::ConditionedOmplPlannerManager,
  planning_interface::PlannerManager)
