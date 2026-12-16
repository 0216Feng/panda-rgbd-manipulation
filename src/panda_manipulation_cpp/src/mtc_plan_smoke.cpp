#include <geometry_msgs/msg/pose.hpp>
#include <geometric_shapes/shapes.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/task.h>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/string.hpp>
#include <ompl/util/RandomNumbers.h>
#ifdef PANDA_STAGE_AUDIT
#include "panda_manipulation_cpp/rrtstar_clock.hpp"
#endif
#include "panda_manipulation_cpp/conditioning_trajectory_metrics.hpp"
#include "panda_manipulation_cpp/trajectory_quality.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace mtc = moveit::task_constructor;
using namespace std::chrono_literals;

struct PlannerTiming
{
  std::mutex mutex;
  std::vector<double> call_seconds;
  std::vector<bool> call_success;
};

class TimedPipelinePlanner : public mtc::solvers::PipelinePlanner
{
public:
  TimedPipelinePlanner(const rclcpp::Node::SharedPtr & node, const std::string & pipeline,
    const std::string & planner, std::shared_ptr<PlannerTiming> timing)
  : PipelinePlanner(node, pipeline, planner), timing_(std::move(timing))
#ifdef PANDA_STAGE_AUDIT
    , observe_star_(planner == "RRTstarkConfigDefault"),
    observe_connect_(planner == "RRTConnectkConfigDefault" &&
      node->has_parameter(pipeline + ".planning_plugins") &&
      node->get_parameter(pipeline + ".planning_plugins").as_string_array() ==
      std::vector<std::string>{"ompl_interface/OMPLPlanner"})
#endif
  {}

  using PipelinePlanner::plan;
  Result plan(const planning_scene::PlanningSceneConstPtr & from,
    const planning_scene::PlanningSceneConstPtr & to, const moveit::core::JointModelGroup * group,
    double timeout, robot_trajectory::RobotTrajectoryPtr & trajectory,
    const moveit_msgs::msg::Constraints & constraints) override
  {
    const auto started = std::chrono::steady_clock::now();
    try {
#ifdef PANDA_STAGE_AUDIT
      panda_manipulation_cpp::RrtStarClock clock(observe_star_ || observe_connect_, observe_connect_);
#endif
      auto result = PipelinePlanner::plan(from, to, group, timeout, trajectory, constraints);
      record(started, result.success);
#ifdef PANDA_STAGE_AUDIT
      if (observe_connect_) {
        RCLCPP_INFO(rclcpp::get_logger("connect_clock"), "CONNECT_CLOCK_V1 %s", clock.connection().c_str());
      }
      if (observe_star_) {
        RCLCPP_INFO(rclcpp::get_logger("rrtstar_clock"), "RRTSTAR_CLOCK_V1 %s", clock.result().c_str());
      }
#endif
      return result;
    } catch (...) {
      record(started, false);
      throw;
    }
  }

private:
  void record(std::chrono::steady_clock::time_point started, bool success)
  {
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    const std::lock_guard<std::mutex> lock(timing_->mutex);
    timing_->call_seconds.push_back(seconds);
    timing_->call_success.push_back(success);
  }
  std::shared_ptr<PlannerTiming> timing_;
#ifdef PANDA_STAGE_AUDIT
  bool observe_star_, observe_connect_;
#endif
};

class MtcPlanSmoke : public rclcpp::Node
{
public:
  explicit MtcPlanSmoke(const rclcpp::NodeOptions & options)
  : Node("mtc_plan_smoke", options)
  {
    const auto seed = parameter_or_declare<int64_t>("ompl_seed", -1);
    if (seed < -1 || seed > std::numeric_limits<uint32_t>::max()) {
      throw std::invalid_argument("ompl_seed must be -1 or a positive uint32 value");
    }
    if (seed == 0) {
      throw std::invalid_argument("OMPL seed zero is not reproducible");
    }
    if (seed > 0) {
      ompl::RNG::setSeed(static_cast<uint32_t>(seed));
    }
    planning_group_ = parameter_or_declare<std::string>("planning_group", "panda_arm");
    planning_pipeline_ = parameter_or_declare<std::string>("planning_pipeline", "ompl");
    planner_id_ = parameter_or_declare<std::string>("planner_id", "RRTConnectkConfigDefault");
    task_profile_ = parameter_or_declare<std::string>("task_profile", "single_goal");
    scene_profile_ = parameter_or_declare<std::string>("scene_profile", "none");
    end_effector_link_ = parameter_or_declare<std::string>("end_effector_link", "panda_hand");
    joint_names_ = parameter_or_declare<std::vector<std::string>>(
      "joint_names",
      {"panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
       "panda_joint5", "panda_joint6", "panda_joint7"});
    goal_positions_ = parameter_or_declare<std::vector<double>>(
      "goal_positions", {0.20, -0.60, 0.10, -2.10, 0.10, 1.70, 0.90});
    transfer_positions_ = parameter_or_declare<std::vector<double>>(
      "transfer_positions", {-0.75, -0.55, 0.25, -2.05, -0.10, 1.75, 0.50});
    start_positions_ = parameter_or_declare<std::vector<double>>(
      "start_positions", {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785});
    max_solutions_ = parameter_or_declare<int>("max_solutions", 5);
    task_timeout_s_ = parameter_or_declare<double>("task_timeout_s", 10.0);
    planner_timeout_s_ = parameter_or_declare<double>("planner_timeout_s", task_timeout_s_);
    startup_delay_s_ = parameter_or_declare<double>("startup_delay_s", 3.0);
    hold_after_result_s_ = parameter_or_declare<double>("hold_after_result_s", 2.0);

    rclcpp::QoS qos(1);
    qos.transient_local().reliable();
    result_publisher_ = create_publisher<std_msgs::msg::String>("/mtc_plan_result", qos);
  }

  bool run()
  {
    const bool multistage = task_profile_ == "multistage";
    if (!std::isfinite(task_timeout_s_) || task_timeout_s_ <= 0 ||
        !std::isfinite(planner_timeout_s_) || planner_timeout_s_ <= 0) {
      publish_result(false, 0, 0.0, "planning budgets must be finite and positive");
      return false;
    }
    if (
      joint_names_.empty() || joint_names_.size() != start_positions_.size() ||
      joint_names_.size() != goal_positions_.size() ||
      (multistage && joint_names_.size() != transfer_positions_.size()))
    {
      publish_result(
        false, 0, 0.0,
        "joint_names and all active position vectors must have equal nonzero length");
      return false;
    }
    if (!multistage && task_profile_ != "single_goal") {
      publish_result(false, 0, 0.0, "task_profile must be single_goal or multistage");
      return false;
    }
    for (const auto * positions : {&start_positions_, &goal_positions_, &transfer_positions_}) {
      if (std::any_of(positions->begin(), positions->end(), [](double v) {return !std::isfinite(v);})) {
        publish_result(false, 0, 0.0, "joint positions must be finite");
        return false;
      }
    }
    if (scene_profile_ != "none" && scene_profile_ != "barrier") {
      publish_result(false, 0, 0.0, "scene_profile must be none or barrier");
      return false;
    }
    if (scene_profile_ == "barrier" && !multistage) {
      publish_result(false, 0, 0.0, "barrier scene requires the multistage task profile");
      return false;
    }

    std::this_thread::sleep_for(std::chrono::duration<double>(startup_delay_s_));
    const auto started = std::chrono::steady_clock::now();
    std::size_t solution_count = 0;

    try {
      mtc::Task task;
      task.setName("panda_mtc_plan_smoke");
      task.loadRobotModel(shared_from_this());
      task.setTimeout(task_timeout_s_);

      const auto * joint_model_group = task.getRobotModel()->getJointModelGroup(planning_group_);
      if (joint_model_group == nullptr) {
        throw std::runtime_error("planning group not found in the robot model: " + planning_group_);
      }
      if (joint_model_group->getVariableNames() != joint_names_) {
        throw std::runtime_error("joint_names must match the planning-group variable order");
      }

      auto scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
      if (scene_profile_ == "barrier") {
        add_box(*scene, "support_surface", {1.2, 1.2, 0.04}, {0.4, 0.0, -0.04});
        configure_transfer_barrier(*scene, joint_model_group);
      }
      scene_object_count_ = scene->getWorld()->size();
      auto & start_state = scene->getCurrentStateNonConst();
      start_state.setJointGroupPositions(joint_model_group, start_positions_);
      start_state.update();
      if (!start_state.satisfiesBounds(joint_model_group)) {
        throw std::runtime_error("fixed start state violates joint bounds");
      }
      if (scene->isStateColliding(start_state, planning_group_)) {
        throw std::runtime_error("fixed start state is in collision");
      }
      task.add(std::make_unique<mtc::stages::FixedState>("fixed start state", scene));

      auto planner = std::make_shared<TimedPipelinePlanner>(
        shared_from_this(), planning_pipeline_, planner_id_, planner_timing_);
      planner->setTimeout(planner_timeout_s_);

      std::vector<std::pair<std::string, std::vector<double>>> motion_stages = {
        {multistage ? "move to pre-grasp" : "move to joint goal", goal_positions_},
      };
      if (multistage) {
        motion_stages.emplace_back("transfer above place", transfer_positions_);
        motion_stages.emplace_back("return home", start_positions_);
      }
      stage_names_.clear();
      waypoint_positions_.clear();
      direct_midpoint_positions_.clear();
      direct_transition_collisions_.clear();
      std::vector<double> previous_positions = start_positions_;
      for (const auto & [stage_name, positions] : motion_stages) {
        moveit::core::RobotState waypoint_state(task.getRobotModel());
        waypoint_state.setToDefaultValues();
        waypoint_state.setJointGroupPositions(joint_model_group, positions);
        waypoint_state.update();
        if (!waypoint_state.satisfiesBounds(joint_model_group)) {
          throw std::runtime_error("waypoint violates joint bounds: " + stage_name);
        }
        const auto & transform = waypoint_state.getGlobalLinkTransform(end_effector_link_);
        waypoint_positions_.push_back(
          {transform.translation().x(), transform.translation().y(), transform.translation().z()});
        std::vector<double> midpoint(previous_positions.size(), 0.0);
        for (std::size_t index = 0; index < midpoint.size(); ++index) {
          midpoint[index] = 0.5 * (previous_positions[index] + positions[index]);
        }
        moveit::core::RobotState midpoint_state(task.getRobotModel());
        midpoint_state.setToDefaultValues();
        midpoint_state.setJointGroupPositions(joint_model_group, midpoint);
        midpoint_state.update();
        const auto & midpoint_transform = midpoint_state.getGlobalLinkTransform(end_effector_link_);
        direct_midpoint_positions_.push_back(
          {midpoint_transform.translation().x(), midpoint_transform.translation().y(),
            midpoint_transform.translation().z()});
        if (scene->isStateColliding(waypoint_state, planning_group_)) {
          throw std::runtime_error("waypoint is in collision: " + stage_name);
        }
        direct_transition_collisions_.push_back(
          direct_transition_collides(
            *scene, joint_model_group, previous_positions, positions));
        previous_positions = positions;

        auto move_to = std::make_unique<mtc::stages::MoveTo>(stage_name, planner);
        move_to->setGroup(planning_group_);
        move_to->setTimeout(planner_timeout_s_);
        std::map<std::string, double> goal;
        for (std::size_t index = 0; index < joint_names_.size(); ++index) {
          goal.emplace(joint_names_[index], positions[index]);
        }
        move_to->setGoal(goal);
        task.add(std::move(move_to));
        stage_names_.push_back(stage_name);
      }
      if (
        scene_profile_ == "barrier" &&
        std::none_of(
          direct_transition_collisions_.begin(), direct_transition_collisions_.end(),
          [](bool collides) {return collides;}))
      {
        throw std::runtime_error("barrier does not block any direct joint interpolation");
      }

      task.init();
      const auto result = task.plan(static_cast<std::size_t>(std::max(1, max_solutions_)));
      solution_count = task.numSolutions();
      const double elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();

      if (!result || solution_count == 0) {
        std::ostringstream failure;
        task.explainFailure(failure);
        publish_result(false, solution_count, elapsed_s, failure.str());
        return false;
      }

      validate_solution(*task.solutions().front(), *scene, joint_model_group, motion_stages);
      task.introspection().publishSolution(*task.solutions().front());
      publish_result(
        true, solution_count, elapsed_s,
        multistage ? "MTC multi-stage task planned without execution" :
        "MTC task planned without execution");
      std::this_thread::sleep_for(std::chrono::duration<double>(hold_after_result_s_));
      return true;
    } catch (const std::exception & exception) {
      const double elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();
      publish_result(false, solution_count, elapsed_s, exception.what());
      return false;
    }
  }

private:
  template<typename T>
  T parameter_or_declare(const std::string & name, const T & default_value)
  {
    if (has_parameter(name)) {
      return get_parameter(name).get_value<T>();
    }
    return declare_parameter<T>(name, default_value);
  }

  static std::string json_escape(const std::string & input)
  {
    std::ostringstream output;
    for (const char character : input) {
      switch (character) {
        case '\\': output << "\\\\"; break;
        case '"': output << "\\\""; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default: output << character; break;
      }
    }
    return output.str();
  }

  static std::string json_positions(const std::vector<double> & positions)
  {
    std::ostringstream output;
    output << std::setprecision(17) << "[";
    for (std::size_t i = 0; i < positions.size(); ++i) {
      if (i) {output << ",";}
      if (std::isfinite(positions[i])) {output << positions[i];} else {output << "null";}
    }
    output << "]";
    return output.str();
  }

  static void add_box(
    planning_scene::PlanningScene & scene,
    const std::string & id,
    const std::array<double, 3> & dimensions,
    const std::array<double, 3> & position)
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = scene.getPlanningFrame();
    object.id = id;
    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions.assign(dimensions.begin(), dimensions.end());
    geometry_msgs::msg::Pose pose;
    pose.position.x = position[0];
    pose.position.y = position[1];
    pose.position.z = position[2];
    pose.orientation.w = 1.0;
    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(pose);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    if (!scene.processCollisionObjectMsg(object)) {
      throw std::runtime_error("failed to add collision object: " + id);
    }
  }

  static void remove_object(
    planning_scene::PlanningScene & scene,
    const std::string & id)
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = scene.getPlanningFrame();
    object.id = id;
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (!scene.processCollisionObjectMsg(object)) {
      throw std::runtime_error("failed to remove collision object: " + id);
    }
  }

  bool state_collides(
    const planning_scene::PlanningScene & scene,
    const moveit::core::JointModelGroup * joint_model_group,
    const std::vector<double> & positions) const
  {
    moveit::core::RobotState state(scene.getRobotModel());
    state.setToDefaultValues();
    state.setJointGroupPositions(joint_model_group, positions);
    state.update();
    return scene.isStateColliding(state, planning_group_);
  }

  static double world_clearance(
    const planning_scene::PlanningScene & scene,
    const moveit::core::RobotState & state,
    const collision_detection::AllowedCollisionMatrix & acm)
  {
    collision_detection::DistanceRequest request;
    request.enable_signed_distance = true;
    request.acm = &acm;
    collision_detection::DistanceResult result;
    scene.getCollisionEnv()->distanceRobot(request, result, state);
    return result.minimum_distance.distance;
  }

  void configure_transfer_barrier(
    planning_scene::PlanningScene & scene,
    const moveit::core::JointModelGroup * joint_model_group)
  {
    if (
      state_collides(scene, joint_model_group, start_positions_) ||
      state_collides(scene, joint_model_group, goal_positions_) ||
      state_collides(scene, joint_model_group, transfer_positions_))
    {
      throw std::runtime_error("support surface collides with a required waypoint");
    }

    std::vector<double> sample_positions(goal_positions_.size(), 0.0);
    double best_endpoint_clearance = -std::numeric_limits<double>::infinity();
    collision_detection::AllowedCollisionMatrix barrier_acm = scene.getAllowedCollisionMatrix();
    barrier_acm.setEntry("support_surface", scene.getRobotModel()->getLinkModelNames(), true);
    const std::string barrier_link = "panda_link7";
    const auto * barrier_link_model = scene.getRobotModel()->getLinkModel(barrier_link);
    if (barrier_link_model == nullptr || barrier_link_model->getShapes().empty()) {
      throw std::runtime_error(
              "barrier link has no collision body: " + barrier_link);
    }
    const auto * mesh = dynamic_cast<const shapes::Mesh *>(barrier_link_model->getShapes()[0].get());
    if (mesh == nullptr || mesh->vertex_count == 0) {
      throw std::runtime_error("barrier construction requires a collision mesh");
    }
    std::vector<Eigen::Vector3d> local_points = {Eigen::Vector3d::Zero()};
    const unsigned int stride = std::max(1u, mesh->vertex_count / 24u);
    for (unsigned int vertex = 0; vertex < mesh->vertex_count; vertex += stride) {
      local_points.emplace_back(
        mesh->vertices[3 * vertex], mesh->vertices[3 * vertex + 1],
        mesh->vertices[3 * vertex + 2]);
    }
    for (std::size_t step = 2; step <= 18; ++step) {
      const double ratio = static_cast<double>(step) / 20.0;
      for (std::size_t index = 0; index < sample_positions.size(); ++index) {
        sample_positions[index] = goal_positions_[index] +
          ratio * (transfer_positions_[index] - goal_positions_[index]);
      }
      moveit::core::RobotState sample(scene.getRobotModel());
      sample.setToDefaultValues();
      sample.setJointGroupPositions(joint_model_group, sample_positions);
      sample.update();
      const auto transform = sample.getCollisionBodyTransform(barrier_link_model, 0);
      for (const auto & local_point : local_points) {
        const auto world_point = transform * local_point;
        const std::array<double, 3> candidate = {
          world_point.x(), world_point.y(), world_point.z(),
        };
        add_box(scene, "transfer_barrier", {0.04, 0.04, 0.04}, candidate);
        const bool endpoints_safe =
          !state_collides(scene, joint_model_group, start_positions_) &&
          !state_collides(scene, joint_model_group, goal_positions_) &&
          !state_collides(scene, joint_model_group, transfer_positions_);
        const bool direct_path_blocked = endpoints_safe && direct_transition_collides(
          scene, joint_model_group, goal_positions_, transfer_positions_);
        if (direct_path_blocked) {
          double endpoint_clearance = std::numeric_limits<double>::infinity();
          for (const auto & endpoint : {start_positions_, goal_positions_, transfer_positions_}) {
            sample.setJointGroupPositions(joint_model_group, endpoint);
            sample.update();
            endpoint_clearance = std::min(
              endpoint_clearance, world_clearance(scene, sample, barrier_acm));
          }
          if (endpoint_clearance > best_endpoint_clearance) {
            best_endpoint_clearance = endpoint_clearance;
            barrier_position_ = candidate;
          }
        }
        remove_object(scene, "transfer_barrier");
      }
    }
    barrier_endpoint_clearance_m_ = std::isfinite(best_endpoint_clearance) ?
      best_endpoint_clearance : 0.0;
    if (std::isfinite(best_endpoint_clearance) && best_endpoint_clearance >= 0.01) {
      add_box(scene, "transfer_barrier", {0.04, 0.04, 0.04}, barrier_position_);
      return;
    }
    throw std::runtime_error(
            "failed to construct an endpoint-safe obstacle on the direct transfer path");
  }

  bool direct_transition_collides(
    const planning_scene::PlanningScene & scene,
    const moveit::core::JointModelGroup * joint_model_group,
    const std::vector<double> & start,
    const std::vector<double> & goal) const
  {
    moveit::core::RobotState sample(scene.getRobotModel());
    sample.setToDefaultValues();
    std::vector<double> positions(start.size(), 0.0);
    constexpr std::size_t sample_count = 101;
    for (std::size_t step = 0; step < sample_count; ++step) {
      const double ratio = static_cast<double>(step) /
        static_cast<double>(sample_count - 1);
      for (std::size_t index = 0; index < positions.size(); ++index) {
        positions[index] = start[index] + ratio * (goal[index] - start[index]);
      }
      sample.setJointGroupPositions(joint_model_group, positions);
      sample.update();
      if (scene.isStateColliding(sample, planning_group_)) {
        return true;
      }
    }
    return false;
  }

  static void collect_trajectories(
    const mtc::SolutionBase & solution,
    std::vector<const mtc::SubTrajectory *> & trajectories)
  {
    if (const auto * sequence = dynamic_cast<const mtc::SolutionSequence *>(&solution)) {
      for (const auto * child : sequence->solutions()) {
        collect_trajectories(*child, trajectories);
      }
    } else if (const auto * wrapped = dynamic_cast<const mtc::WrappedSolution *>(&solution)) {
      collect_trajectories(*wrapped->wrapped(), trajectories);
    } else if (const auto * segment = dynamic_cast<const mtc::SubTrajectory *>(&solution)) {
      if (segment->trajectory() && segment->trajectory()->getWayPointCount() > 0) {
        trajectories.push_back(segment);
      }
    } else {
      throw std::runtime_error("unsupported MTC solution type in trajectory validation");
    }
  }

  void validate_solution(
    const mtc::SolutionBase & solution,
    const planning_scene::PlanningScene & scene,
    const moveit::core::JointModelGroup * group,
    const std::vector<std::pair<std::string, std::vector<double>>> & motion_stages)
  {
    std::vector<const mtc::SubTrajectory *> trajectories;
    collect_trajectories(solution, trajectories);
    if (trajectories.size() != motion_stages.size()) {
      throw std::runtime_error("MTC solution has an incomplete motion-stage sequence");
    }
    std::vector<double> previous_endpoint = start_positions_;
#ifdef PANDA_STAGE_AUDIT
    // Publish only complete solutions. Reuse the final, post-adapter samples
    // so all planners share the same length, density and clearance definition.
    std::ostringstream stages;
    stages << std::setprecision(17);
#endif
    for (std::size_t stage_index = 0; stage_index < trajectories.size(); ++stage_index) {
      const auto & segment = *trajectories[stage_index];
      const auto & trajectory = *segment.trajectory();
      const auto & expected = motion_stages[stage_index];
      if (segment.creator()->name() != expected.first) {
        throw std::runtime_error("MTC solution motion stages are out of order");
      }
      const auto conditioning = panda_manipulation_cpp::conditioning_trajectory_metrics(
        trajectory, "panda_link8");
      if (!conditioning.valid) {
        throw std::runtime_error("conditioning metrics unavailable: " + conditioning.reason);
      }
      conditioning_min_sigma_ = std::min(conditioning_min_sigma_, conditioning.min_sigma);
      conditioning_max_condition_ = std::max(conditioning_max_condition_, conditioning.max_condition);
      conditioning_min_margin_ = std::min(conditioning_min_margin_, conditioning.min_joint_margin);
      conditioning_path_length_l2_ += conditioning.joint_path_length_l2;
      conditioning_integrated_cost_ += conditioning.integrated_cost;
      conditioning_max_joint_step_ = std::max(conditioning_max_joint_step_, conditioning.max_joint_step);
      moveit_msgs::msg::RobotTrajectory trajectory_message;
      trajectory.getRobotTrajectoryMsg(trajectory_message);
      const auto quality = panda_manipulation_cpp::compute_trajectory_quality(trajectory_message.joint_trajectory);
      if (quality.invalid_position_segment_count || quality.nonpositive_duration_segment_count ||
          !std::isfinite(quality.integrated_squared_acceleration)) {
        throw std::runtime_error("trajectory timing/smoothness evidence unavailable");
      }
      integrated_squared_acceleration_ += quality.integrated_squared_acceleration;
      planned_execution_duration_s_ += quality.duration_s;
      std::vector<double> positions;
      trajectory.getFirstWayPoint().copyJointGroupPositions(group, positions);
      for (std::size_t joint = 0; joint < positions.size(); ++joint) {
        const double gap = std::abs(positions[joint] - previous_endpoint[joint]);
        maximum_stage_gap_rad_ = std::max(maximum_stage_gap_rad_, gap);
        if (!std::isfinite(gap) || gap > 0.001) {
          throw std::runtime_error("MTC solution has a discontinuous stage start: " + expected.first);
        }
      }
      moveit::core::RobotState sample(trajectory.getFirstWayPoint());
#ifdef PANDA_STAGE_AUDIT
      double stage_clearance = std::numeric_limits<double>::infinity();
#endif
      for (std::size_t waypoint = 0; waypoint < trajectory.getWayPointCount(); ++waypoint) {
        const auto & current = trajectory.getWayPoint(waypoint);
        const auto & previous = trajectory.getWayPoint(waypoint == 0 ? 0 : waypoint - 1);
        std::vector<double> from_positions;
        previous.copyJointGroupPositions(group, from_positions);
        current.copyJointGroupPositions(group, positions);
        double maximum_delta = 0.0;
        for (std::size_t joint = 0; joint < positions.size(); ++joint) {
          const double delta = std::abs(positions[joint] - from_positions[joint]);
          if (!std::isfinite(delta)) {
            throw std::runtime_error("MTC trajectory contains non-finite joint positions");
          }
          maximum_delta = std::max(maximum_delta, delta);
          joint_path_length_rad_ += delta;
        }
        const auto intervals = static_cast<std::size_t>(
          std::max(1.0, std::ceil(maximum_delta / validation_step_rad_)));
        for (std::size_t step = 0; step <= intervals; ++step) {
          previous.interpolate(current, static_cast<double>(step) / intervals, sample);
          sample.update();
          ++validated_sample_count_;
          if (!sample.satisfiesBounds() || scene.isStateColliding(sample)) {
            throw std::runtime_error("MTC trajectory validation failed in stage: " + expected.first);
          }
          if (scene_object_count_ > 0) {
            const double clearance = world_clearance(scene, sample, scene.getAllowedCollisionMatrix());
            minimum_clearance_m_ = std::min(minimum_clearance_m_, clearance);
#ifdef PANDA_STAGE_AUDIT
            stage_clearance = std::min(stage_clearance, clearance);
#endif
          }
        }
        ++validated_waypoint_count_;
      }
      trajectory.getLastWayPoint().copyJointGroupPositions(group, previous_endpoint);
      for (std::size_t joint = 0; joint < previous_endpoint.size(); ++joint) {
        if (std::abs(previous_endpoint[joint] - expected.second[joint]) > 0.001) {
          throw std::runtime_error("MTC trajectory misses its joint goal: " + expected.first);
        }
      }
#ifdef PANDA_STAGE_AUDIT
      if (stage_index > 0) {stages << ",";}
      stages << "{\"name\":\"" << json_escape(expected.first) << "\",\"length_rad\":"
             << conditioning.joint_path_length_l2 << ",\"cost\":" << conditioning.integrated_cost
             << ",\"clearance_m\":";
      if (std::isfinite(stage_clearance)) {stages << stage_clearance;} else {stages << "null";}
      stages << "}";
#endif
      ++validated_motion_stage_count_;
    }
#ifdef PANDA_STAGE_AUDIT
    RCLCPP_INFO(get_logger(), "FINAL_STAGES_V1 [%s]", stages.str().c_str());
#endif
    trajectory_validation_passed_ = true;
    conditioning_metrics_valid_ = true;
  }

  void publish_result(
    bool success,
    std::size_t solution_count,
    double elapsed_s,
    const std::string & reason)
  {
    std::ostringstream payload;
    std::ostringstream stage_names;
    stage_names << "[";
    for (std::size_t index = 0; index < stage_names_.size(); ++index) {
      if (index > 0) {
        stage_names << ",";
      }
      stage_names << "\"" << json_escape(stage_names_[index]) << "\"";
    }
    stage_names << "]";
    std::ostringstream waypoint_positions;
    waypoint_positions << "[";
    for (std::size_t index = 0; index < waypoint_positions_.size(); ++index) {
      if (index > 0) {
        waypoint_positions << ",";
      }
      const auto & position = waypoint_positions_[index];
      waypoint_positions << "[" << position[0] << "," << position[1] << "," << position[2] << "]";
    }
    waypoint_positions << "]";
    std::ostringstream midpoint_positions;
    midpoint_positions << "[";
    for (std::size_t index = 0; index < direct_midpoint_positions_.size(); ++index) {
      if (index > 0) {
        midpoint_positions << ",";
      }
      const auto & position = direct_midpoint_positions_[index];
      midpoint_positions << "[" << position[0] << "," << position[1] << "," << position[2] << "]";
    }
    midpoint_positions << "]";
    std::ostringstream direct_collisions;
    direct_collisions << "[";
    for (std::size_t index = 0; index < direct_transition_collisions_.size(); ++index) {
      if (index > 0) {
        direct_collisions << ",";
      }
      direct_collisions << (direct_transition_collisions_[index] ? "true" : "false");
    }
    direct_collisions << "]";
    const auto blocked_transitions = std::count(
      direct_transition_collisions_.begin(), direct_transition_collisions_.end(), true);
    std::ostringstream barrier_position;
    if (scene_profile_ == "barrier") {
      barrier_position << "[" << barrier_position_[0] << "," << barrier_position_[1] << "," <<
        barrier_position_[2] << "]";
    } else {
      barrier_position << "null";
    }
    payload << std::fixed << std::setprecision(6)
            << "{\"final_state\":\"" << (success ? "SUCCESS" : "FAILED")
            << "\",\"planning_framework\":\"moveit_task_constructor\""
            << ",\"planning_pipeline_id\":\"" << json_escape(planning_pipeline_)
            << "\",\"planner_id\":\"" << json_escape(planner_id_)
            << "\",\"planning_group\":\"" << json_escape(planning_group_)
            << "\",\"task_profile\":\"" << json_escape(task_profile_)
            << "\",\"scene_profile\":\"" << json_escape(scene_profile_)
            << "\",\"start_state_source\":\"fixed_joint_positions"
            << "\",\"scene_object_count\":" << scene_object_count_
            << ",\"start_positions\":" << json_positions(start_positions_)
            << ",\"goal_positions\":" << json_positions(goal_positions_)
            << ",\"transfer_positions\":" << json_positions(transfer_positions_)
            << ",\"barrier_position\":" << barrier_position.str()
            << ",\"barrier_endpoint_clearance_m\":" << barrier_endpoint_clearance_m_
            << ",\"motion_stage_count\":" << stage_names_.size()
            << ",\"stage_names\":" << stage_names.str()
            << ",\"waypoint_end_effector_positions\":" << waypoint_positions.str()
            << ",\"direct_midpoint_end_effector_positions\":" << midpoint_positions.str()
            << ",\"direct_transition_collisions\":" << direct_collisions.str()
            << ",\"blocked_direct_transition_count\":" << blocked_transitions
            << ",\"solution_count\":" << solution_count
            << ",\"trajectory_validation_passed\":" <<
      (trajectory_validation_passed_ ? "true" : "false")
            << ",\"validated_motion_stage_count\":" << validated_motion_stage_count_
            << ",\"validated_waypoint_count\":" << validated_waypoint_count_
            << ",\"validated_sample_count\":" << validated_sample_count_
            << ",\"validation_max_joint_step_rad\":" << validation_step_rad_
            << ",\"maximum_stage_gap_rad\":" << maximum_stage_gap_rad_
            << ",\"joint_path_length_rad\":" << joint_path_length_rad_
            << ",\"minimum_clearance_m\":";
    if (std::isfinite(minimum_clearance_m_)) {
      payload << minimum_clearance_m_;
    } else {
      payload << "null";
    }
    payload << ",\"conditioning_metrics_valid\":" << (conditioning_metrics_valid_ ? "true" : "false");
    const std::vector<std::pair<std::string, double>> conditioning_fields = {
      {"conditioning_min_sigma_m_per_rad", conditioning_min_sigma_},
      {"conditioning_max_condition", conditioning_max_condition_},
      {"conditioning_min_joint_margin", conditioning_min_margin_},
      {"conditioning_joint_path_length_l2_rad", conditioning_path_length_l2_},
      {"conditioning_integrated_cost", conditioning_integrated_cost_},
      {"conditioning_max_joint_step_rad", conditioning_max_joint_step_},
      {"integrated_squared_acceleration_rad2_s3", integrated_squared_acceleration_},
      {"planned_execution_duration_s", planned_execution_duration_s_},
    };
    for (const auto & [name, value] : conditioning_fields) {
      payload << ",\"" << name << "\":";
      if (conditioning_metrics_valid_ && std::isfinite(value)) {payload << value;} else {payload << "null";}
    }
    {
      const std::lock_guard<std::mutex> lock(planner_timing_->mutex);
      payload << ",\"planner_interface_wall_time_s\":[";
      for (std::size_t i = 0; i < planner_timing_->call_seconds.size(); ++i) {
        if (i) {payload << ",";}
        payload << planner_timing_->call_seconds[i];
      }
      payload << "],\"planner_interface_call_success\":[";
      for (std::size_t i = 0; i < planner_timing_->call_success.size(); ++i) {
        if (i) {payload << ",";}
        payload << (planner_timing_->call_success[i] ? "true" : "false");
      }
      payload << "]";
    }
    payload
            << ",\"elapsed_s\":" << elapsed_s
            << ",\"execution_performed\":false"
            << ",\"physical_execution_verified\":false"
            << ",\"reason\":\"" << json_escape(reason) << "\"}";
    std_msgs::msg::String message;
    message.data = payload.str();
    result_publisher_->publish(message);
    if (success) {
      RCLCPP_INFO(get_logger(), "%s", message.data.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "%s", message.data.c_str());
    }
  }

  std::string planning_group_;
  std::string planning_pipeline_;
  std::string planner_id_;
  std::string task_profile_;
  std::string scene_profile_;
  std::string end_effector_link_;
  std::vector<std::string> joint_names_;
  std::vector<double> start_positions_;
  std::vector<double> goal_positions_;
  std::vector<double> transfer_positions_;
  std::vector<std::string> stage_names_;
  std::vector<std::array<double, 3>> waypoint_positions_;
  std::vector<std::array<double, 3>> direct_midpoint_positions_;
  std::vector<bool> direct_transition_collisions_;
  std::size_t scene_object_count_{0};
  std::array<double, 3> barrier_position_{0.0, 0.0, 0.0};
  double barrier_endpoint_clearance_m_{0.0};
  bool trajectory_validation_passed_{false};
  std::size_t validated_motion_stage_count_{0};
  std::size_t validated_waypoint_count_{0};
  std::size_t validated_sample_count_{0};
  double maximum_stage_gap_rad_{0.0};
  double joint_path_length_rad_{0.0};
  double minimum_clearance_m_{std::numeric_limits<double>::infinity()};
  static constexpr double validation_step_rad_ = 0.01;
  int max_solutions_;
  double task_timeout_s_;
  double planner_timeout_s_;
  std::shared_ptr<PlannerTiming> planner_timing_{std::make_shared<PlannerTiming>()};
  bool conditioning_metrics_valid_{false};
  double conditioning_min_sigma_{1e12}, conditioning_max_condition_{0}, conditioning_min_margin_{0.5};
  double conditioning_path_length_l2_{0}, conditioning_integrated_cost_{0}, conditioning_max_joint_step_{0};
  double integrated_squared_acceleration_{0}, planned_execution_duration_s_{0};
  double startup_delay_s_;
  double hold_after_result_s_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<MtcPlanSmoke>(options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});
  const bool success = node->run();
  rclcpp::shutdown();
  spin_thread.join();
  return success ? 0 : 1;
}
