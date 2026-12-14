#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include "panda_manipulation_cpp/srv/evaluate_trajectory_clearance.hpp"
#include "panda_manipulation_cpp/plane_clearance.hpp"

namespace panda_manipulation_cpp
{
class TrajectoryClearanceServer : public rclcpp::Node
{
public:
  using EvaluateTrajectoryClearance =
      panda_manipulation_cpp::srv::EvaluateTrajectoryClearance;
  using SceneSource = moveit_msgs::srv::GetPlanningScene;

  TrajectoryClearanceServer()
    : Node(
          "trajectory_clearance_server",
          rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    scene_topic_ = declare_parameter<std::string>(
        "planning_scene_topic", "/monitored_planning_scene");
    joint_states_topic_ = declare_parameter<std::string>(
        "joint_states_topic", "/joint_states");
  }

  void initialize()
  {
    planning_scene_monitor_ =
        std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
            shared_from_this(), "robot_description", "trajectory_clearance_monitor");
    if (!planning_scene_monitor_->getPlanningScene()) {
      throw std::runtime_error("failed to construct MoveIt PlanningSceneMonitor");
    }
    planning_scene_monitor_->startSceneMonitor(scene_topic_);
    planning_scene_monitor_->startStateMonitor(joint_states_topic_);
    service_ = create_service<EvaluateTrajectoryClearance>(
        "/evaluate_trajectory_clearance",
        [this](
            const std::shared_ptr<EvaluateTrajectoryClearance::Request> request,
            std::shared_ptr<EvaluateTrajectoryClearance::Response> response) {
          planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
          const planning_scene::PlanningSceneConstPtr& locked = scene;
          evaluate(*locked, request, response);
        });
    // A private executor can receive the source reply without spinning the
    // server's default callback group or mutating its monitored scene.
    source_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    source_client_ = create_client<SceneSource>("/get_planning_scene", rclcpp::ServicesQoS(), source_group_);
    authoritative_service_ = create_service<EvaluateTrajectoryClearance>(
        "/evaluate_authoritative_candidate_clearance",
        [this](
            const std::shared_ptr<EvaluateTrajectoryClearance::Request> request,
            std::shared_ptr<EvaluateTrajectoryClearance::Response> response) {
          evaluate_authoritative(request, response);
        });
    RCLCPP_INFO(
        get_logger(), "Ready to evaluate robot-to-world trajectory clearance on %s",
        scene_topic_.c_str());
  }

  void stop()
  {
    service_.reset();
    authoritative_service_.reset();
    source_client_.reset();
    source_group_.reset();
    // The monitor owns this node; release it explicitly to break the cycle.
    planning_scene_monitor_.reset();
  }

private:
  struct MinimumDistance
  {
    double distance = std::numeric_limits<double>::infinity();
    std::size_t point_index = 0;
    std::string robot_link;
    std::string world_object;
  };

  static void updateMinimumDistance(
      const collision_detection::DistanceResult& result,
      std::size_t point_index,
      MinimumDistance& minimum)
  {
    const double distance = result.minimum_distance.distance;
    if (!std::isfinite(distance) || distance == std::numeric_limits<double>::max() ||
        distance >= minimum.distance) {
      return;
    }
    minimum.distance = distance;
    minimum.point_index = point_index;
    const auto& names = result.minimum_distance.link_names;
    const auto& body_types = result.minimum_distance.body_types;
    if (body_types[0] != collision_detection::BodyType::WORLD_OBJECT) {
      minimum.robot_link = names[0];
      minimum.world_object = names[1];
    } else {
      minimum.robot_link = names[1];
      minimum.world_object = names[0];
    }
  }

  struct WorldPlane
  {
    std::string object;
    shapes::ShapeConstPtr shape;
    Eigen::Isometry3d pose;
  };

  static bool planeAllowed(
      const collision_detection::AllowedCollisionMatrix& acm,
      const std::string& body, const std::string& object)
  {
    collision_detection::AllowedCollision::Type permission;
    if (!acm.getAllowedCollision(body, object, permission)) {
      return false;
    }
    if (permission == collision_detection::AllowedCollision::CONDITIONAL) {
      throw std::invalid_argument("conditional plane contact is not supported");
    }
    return permission == collision_detection::AllowedCollision::ALWAYS;
  }

  static void updatePlaneDistance(
      const std::vector<WorldPlane>& planes, const moveit::core::RobotState& state,
      const collision_detection::CollisionEnv& environment,
      const collision_detection::DistanceRequest& request, std::size_t point_index,
      MinimumDistance& minimum)
  {
    auto check = [&](const std::string& body,
                     const std::vector<shapes::ShapeConstPtr>& shapes,
                     const auto& transforms, double scale, double padding) {
      if (shapes.size() != transforms.size()) {
        throw std::invalid_argument("collision shape/transform counts differ");
      }
      for (const auto& plane : planes) {
        if (planeAllowed(*request.acm, body, plane.object)) {
          continue;
        }
        for (std::size_t index = 0; index < shapes.size(); ++index) {
          shapes::ShapeConstPtr geometry = shapes[index];
          if (scale != 1.0 || padding != 0.0) {
            shapes::ShapePtr adjusted(geometry->clone());
            adjusted->scaleAndPadd(scale, padding);
            geometry = adjusted;
          }
          const double distance = planeClearance(
              *geometry, transforms[index],
              static_cast<const shapes::Plane&>(*plane.shape), plane.pose);
          if (distance < minimum.distance) {
            minimum = {distance, point_index, body, plane.object};
          }
        }
      }
    };
    for (const auto* link : state.getRobotModel()->getLinkModelsWithCollisionGeometry()) {
      if (request.active_components_only &&
          request.active_components_only->count(link) == 0) {
        continue;
      }
      EigenSTL::vector_Isometry3d transforms;
      for (std::size_t index = 0; index < link->getShapes().size(); ++index) {
        transforms.push_back(state.getCollisionBodyTransform(link, index));
      }
      check(link->getName(), link->getShapes(), transforms,
            environment.getLinkScale(link->getName()),
            environment.getLinkPadding(link->getName()));
    }
    std::vector<const moveit::core::AttachedBody*> bodies;
    state.getAttachedBodies(bodies);
    for (const auto* body : bodies) {
      if (request.active_components_only &&
          request.active_components_only->count(body->getAttachedLink()) == 0) {
        continue;
      }
      check(body->getName(), body->getShapes(), body->getGlobalCollisionBodyTransforms(), 1.0, 0.0);
    }
  }

  void fail(
      const std::shared_ptr<EvaluateTrajectoryClearance::Response>& response,
      const std::string& message) const
  {
    response->success = false;
    response->message = message;
  }

  void evaluate_authoritative(
      const std::shared_ptr<EvaluateTrajectoryClearance::Request>& request,
      const std::shared_ptr<EvaluateTrajectoryClearance::Response>& response)
  {
    if (!request->include_source_scene || request->group_name != "panda_arm") {
      fail(response, "authoritative candidate clearance requires the Panda group and source readback");
      return;
    }
    try {
      using Clock = std::chrono::steady_clock;
      const auto deadline = Clock::now() + std::chrono::seconds(2);
      const auto remaining = [&]() {
        return std::max(Clock::duration::zero(), deadline - Clock::now());
      };
      if (!source_client_->wait_for_service(remaining()) || count_services("/get_planning_scene") != 1) {
        throw std::runtime_error("authoritative scene service unavailable or ambiguous");
      }
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_callback_group(source_group_, get_node_base_interface());
      auto query = std::make_shared<SceneSource::Request>();
      query->components.components = prediction_source_components();
      auto pending = source_client_->async_send_request(query);
      if (executor.spin_until_future_complete(pending, remaining()) != rclcpp::FutureReturnCode::SUCCESS) {
        source_client_->remove_pending_request(pending);
        throw std::runtime_error("authoritative candidate scene read timed out");
      }
      if (Clock::now() >= deadline || count_services("/get_planning_scene") != 1) {
        throw std::runtime_error("authoritative scene read expired or lost its unique provider");
      }
      const auto source = pending.get();
      if (!source) {throw std::runtime_error("authoritative candidate scene response missing");}
      response->source_scene = source->scene;
      const auto& objects = source->scene.world.collision_objects;
      for (const auto* id : {"ground_plane", "table", "obstacle_block"}) {
        if (std::count_if(objects.begin(), objects.end(), [id](const auto& object) {
            return object.id == id;
          }) != 1) {
          throw std::invalid_argument(std::string("authoritative candidate scene lacks unique ") + id);
        }
      }
      const auto phase_errors = payload_phase_errors(source->scene, "APPROACH_WORLD");
      if (!phase_errors.empty()) {
        throw std::invalid_argument("candidate clearance source phase: " + phase_errors.front());
      }
      auto scene = prediction_source_scene(planning_scene_monitor_->getRobotModel(), source->scene);
      evaluate(*scene, request, response);
    } catch (const std::exception& error) {
      fail(response, error.what());
    }
  }

  void evaluate(
      const planning_scene::PlanningScene& scene,
      const std::shared_ptr<EvaluateTrajectoryClearance::Request>& request,
      const std::shared_ptr<EvaluateTrajectoryClearance::Response>& response)
  {
    const auto& joint_trajectory = request->trajectory.joint_trajectory;
    if (joint_trajectory.joint_names.empty()) {
      fail(response, "trajectory has no joint names");
      return;
    }
    if (joint_trajectory.points.empty()) {
      fail(response, "trajectory has no points");
      return;
    }

    if (request->include_source_scene) {
      scene.getPlanningSceneMsg(response->source_scene);
    }
    const auto& robot_model = scene.getRobotModel();
    if (!request->group_name.empty() &&
        !robot_model->hasJointModelGroup(request->group_name)) {
      fail(response, "unknown joint model group: " + request->group_name);
      return;
    }

    moveit::core::RobotState state(scene.getCurrentState());
    std::set<std::string> variables;
    for (const auto& name : joint_trajectory.joint_names) {
      const auto& names = robot_model->getVariableNames();
      if (std::find(names.begin(), names.end(), name) == names.end() ||
          !variables.insert(name).second) {
        fail(response, "unknown or duplicate trajectory variable: " + name);
        return;
      }
    }
    // Only the private distance snapshot excludes plane shapes from FCL.
    // Every plane is still measured below; the monitored collision scene is untouched.
    auto distance_scene = scene.diff();
    distance_scene->decoupleParent();
    std::vector<WorldPlane> planes;
    for (const auto& id : scene.getWorld()->getObjectIds()) {
      const auto object = scene.getWorld()->getObject(id);
      bool has_plane = false;
      bool has_other_shape = false;
      for (std::size_t index = 0; index < object->shapes_.size(); ++index) {
        if (object->shapes_[index]->type == shapes::PLANE) {
          has_plane = true;
          planes.push_back({id, object->shapes_[index], object->global_shape_poses_[index]});
        } else {
          has_other_shape = true;
        }
      }
      if (has_plane && has_other_shape) {
        fail(response, "mixed plane/solid world object is unsupported: " + id);
        return;
      }
      if (has_plane) {
        distance_scene->getWorldNonConst()->removeObject(id);
      }
    }
    collision_detection::AllowedCollisionMatrix filtered_acm(
        scene.getAllowedCollisionMatrix());
    auto robot_bodies = robot_model->getLinkModelNames();
    std::vector<const moveit::core::AttachedBody*> attached;
    state.getAttachedBodies(attached);
    for (const auto* body : attached) {
      robot_bodies.push_back(body->getName());
    }
    for (const auto& object : request->excluded_world_objects) {
      filtered_acm.setEntry(object, robot_bodies, true);
    }
    MinimumDistance filtered_minimum;
    MinimumDistance unfiltered_minimum;

    for (std::size_t index = 0; index < joint_trajectory.points.size(); ++index) {
      const auto& point = joint_trajectory.points[index];
      if (point.positions.size() != joint_trajectory.joint_names.size()) {
        fail(
            response,
            "trajectory point " + std::to_string(index) +
                " has a position count that differs from joint_names");
        return;
      }
      std::vector<double> positions(point.positions.begin(), point.positions.end());
      if (!std::all_of(positions.begin(), positions.end(), [](double value) {
            return std::isfinite(value);
          })) {
        fail(response, "nonfinite trajectory positions");
        return;
      }
      try {
        state.setVariablePositions(joint_trajectory.joint_names, positions);
      } catch (const std::exception& error) {
        fail(response, "invalid trajectory variables: " + std::string(error.what()));
        return;
      }
      state.update();

      collision_detection::DistanceRequest distance_request;
      distance_request.group_name = request->group_name;
      distance_request.enable_signed_distance = true;
      distance_request.enableGroup(robot_model);
      distance_request.acm = &scene.getAllowedCollisionMatrix();
      collision_detection::DistanceResult distance_result;
      distance_scene->getCollisionEnv()->distanceRobot(
          distance_request, distance_result, state);
      updateMinimumDistance(distance_result, index, unfiltered_minimum);
      try {
        updatePlaneDistance(planes, state, *scene.getCollisionEnv(),
                            distance_request, index, unfiltered_minimum);
      } catch (const std::exception& error) {
        fail(response, "plane distance failed: " + std::string(error.what()));
        return;
      }

      distance_request.acm = &filtered_acm;
      distance_result.clear();
      distance_scene->getCollisionEnv()->distanceRobot(
          distance_request, distance_result, state);
      updateMinimumDistance(distance_result, index, filtered_minimum);
      try {
        updatePlaneDistance(planes, state, *scene.getCollisionEnv(),
                            distance_request, index, filtered_minimum);
      } catch (const std::exception& error) {
        fail(response, "plane distance failed: " + std::string(error.what()));
        return;
      }
    }

    if (!std::isfinite(filtered_minimum.distance)) {
      fail(response, "planning scene returned no finite robot-to-world distance");
      return;
    }
    if (!std::isfinite(unfiltered_minimum.distance)) {
      fail(response, "planning scene returned no finite unfiltered distance");
      return;
    }
    response->success = true;
    response->minimum_clearance_m = filtered_minimum.distance;
    response->minimum_point_index =
        static_cast<std::uint32_t>(filtered_minimum.point_index);
    response->robot_link = filtered_minimum.robot_link;
    response->world_object = filtered_minimum.world_object;
    response->unfiltered_minimum_clearance_m = unfiltered_minimum.distance;
    response->unfiltered_minimum_point_index =
        static_cast<std::uint32_t>(unfiltered_minimum.point_index);
    response->unfiltered_robot_link = unfiltered_minimum.robot_link;
    response->unfiltered_world_object = unfiltered_minimum.world_object;
    response->message = unfiltered_minimum.distance <= 0.0 ?
        "unfiltered trajectory is in collision" : "ok";
  }

  std::string scene_topic_;
  std::string joint_states_topic_;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  rclcpp::Service<EvaluateTrajectoryClearance>::SharedPtr service_;
  rclcpp::Service<EvaluateTrajectoryClearance>::SharedPtr authoritative_service_;
  rclcpp::CallbackGroup::SharedPtr source_group_;
  rclcpp::Client<SceneSource>::SharedPtr source_client_;
};
}  // namespace panda_manipulation_cpp

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<panda_manipulation_cpp::TrajectoryClearanceServer>();
  try {
    node->initialize();
  } catch (const std::exception& error) {
    RCLCPP_FATAL(node->get_logger(), "Initialization failed: %s", error.what());
    node->stop();
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  node->stop();
  rclcpp::shutdown();
  return 0;
}
