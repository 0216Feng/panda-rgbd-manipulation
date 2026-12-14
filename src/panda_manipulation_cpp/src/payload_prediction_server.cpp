#include "panda_manipulation_cpp/payload_prediction_scene.hpp"
#include "panda_manipulation_cpp/reachable_pre_place.hpp"
#include "panda_manipulation_cpp/calibrated_suffix_scope.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include "panda_manipulation_cpp/ompl_response_timing.hpp"
#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/prediction_validity_audit.hpp"
#include "panda_manipulation_cpp/ik_consistency.hpp"
#include "panda_manipulation_cpp/path_constraint_check.hpp"
#include "panda_manipulation_cpp/private_orientation_space.hpp"
#include "panda_manipulation_cpp/private_transfer_response.hpp"
#include "panda_manipulation_cpp/nominal_timing_retry.hpp"
#include "panda_manipulation_cpp/velocity_limited_descent.hpp"
#include "panda_manipulation_cpp/panda_quality_margin.hpp"
#include "panda_manipulation_cpp/transfer_spline_guard.hpp"
#include "panda_manipulation_cpp/srv/evaluate_payload_prediction.hpp"
#include "panda_manipulation_cpp/srv/retime_arm_trajectory.hpp"
#include "panda_manipulation_cpp/srv/verify_stationary_alignment.hpp"
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/utils/logger.hpp>
#include <moveit/robot_state/cartesian_interpolator.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <array>
#include <chrono>

namespace panda_manipulation_cpp
{
class PayloadPredictionServer : public rclcpp::Node
{
public:
  using Query = srv::EvaluatePayloadPrediction;
  using Snapshot = moveit_msgs::srv::GetPlanningScene;
  using Clock = std::chrono::steady_clock;
  PayloadPredictionServer() : Node("payload_prediction_server",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {}

  void initialize()
  {
    declare_private_orientation_space(*this);
    if (!has_parameter(private_sparse_transfer_parameter)) {declare_parameter(private_sparse_transfer_parameter,false);}
    sparse_transfer_enabled_=get_parameter(private_sparse_transfer_parameter).as_bool();
    if (!has_parameter(private_corridor_sampling_parameter)) {declare_parameter(private_corridor_sampling_parameter,false);}
    if (!has_parameter(private_bounded_joint_parameter)) {declare_parameter(private_bounded_joint_parameter,false);}
    const bool corridor=get_parameter(private_corridor_sampling_parameter).as_bool();
    const bool bounded=get_parameter(private_bounded_joint_parameter).as_bool();
    if (!has_parameter(private_bounded_clearance_parameter)) {declare_parameter(private_bounded_clearance_parameter,false);}
    if (get_parameter(private_bounded_clearance_parameter).as_bool() && (!bounded || corridor || !sparse_transfer_enabled_)) {
      throw std::invalid_argument("clearance screening requires the bounded sparse transfer route");
    }
    if (!has_parameter(nominal_timing_retry_parameter)) {declare_parameter(nominal_timing_retry_parameter,false);}
    nominal_timing_retry_enabled_=get_parameter(nominal_timing_retry_parameter).as_bool();
    if (nominal_timing_retry_enabled_ && (!bounded || corridor || !sparse_transfer_enabled_)) {
      throw std::invalid_argument("nominal timing retry requires the bounded sparse transfer route");
    }
    if (corridor || bounded) {
      const auto selected=private_transfer_search_plugin(sparse_transfer_enabled_,corridor,bounded,
        get_parameter("ompl.planning_plugins").as_string_array());
      if (!set_parameter(rclcpp::Parameter("ompl.planning_plugins",std::vector<std::string>{selected})).successful) {
        throw std::invalid_argument("private transfer search plugin selection failed");
      }
    }
    monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
      shared_from_this(), "robot_description", "payload_prediction_monitor");
    if (!monitor_->getPlanningScene()) {throw std::runtime_error("prediction monitor unavailable");}
    snapshot_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    snapshot_client_ = create_client<Snapshot>("/get_planning_scene", rclcpp::ServicesQoS(), snapshot_group_);
    verify_ompl_response_timing(*this);
    if (nominal_timing_retry_enabled_) {
      auto adapters=get_parameter("ompl.response_adapters").as_string_array();
      adapters.at(1)=typed_totg_adapter;
      pipeline_=std::make_shared<planning_pipeline::PlanningPipeline>(monitor_->getRobotModel(),shared_from_this(),"ompl",
        get_parameter("ompl.planning_plugins").as_string_array(),get_parameter("ompl.request_adapters").as_string_array(),adapters);
      RCLCPP_INFO(get_logger(),"PANDA_NOMINAL_TIMING_RETRY_ENABLED stock_totg_delegate=true original_budget_retained=true");
    } else {
      pipeline_=std::make_shared<planning_pipeline::PlanningPipeline>(
        monitor_->getRobotModel(),shared_from_this(),"ompl");
    }
    if (sparse_transfer_enabled_) {install_sparse_transfer_configuration();}
    const auto timing=verify_ompl_response_timing(*this);
    const double manager_fraction=manager_edge_fraction("panda_arm",timing.edge_fraction);
    RCLCPP_INFO(get_logger(),"PANDA_OMPL_RESPONSE_TIMING {\"policy\":\"%s\",\"path_tolerance\":%.12g,\"resample_dt\":%.12g,\"min_angle_change\":%.12g,\"pre_validation\":true,\"post_validation\":true,\"longest_valid_segment_fraction\":%.12g,\"planner_manager_group_fraction\":%.12g,\"display\":%s}",
      ompl_response_timing_policy,timing.path_tolerance,timing.resample_dt,timing.min_angle_change,timing.edge_fraction,manager_fraction,timing.display?"true":"false");
    service_ = create_service<Query>("/evaluate_payload_prediction",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request, *response);
      });
    outside_segment_service_=create_service<Query>("/verify_outside_cartesian_segment",
      [this](const std::shared_ptr<Query::Request> request,std::shared_ptr<Query::Response> response){
        verify_outside(*request,*response);
      });
    descent_service_ = create_service<Query>("/evaluate_velocity_limited_descent",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request, *response, true);
      });
    continuous_descent_service_ = create_service<Query>("/evaluate_continuous_loaded_descent",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request, *response, true, true);
      });
    calibrated_suffix_service_ = create_service<Query>("/evaluate_calibrated_suffix",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        const bool descent = request->mode == Query::Request::CARTESIAN;
        evaluate(*request, *response, descent, descent, false, true);
      });
    low_attitude_transfer_service_ = create_service<Query>("/evaluate_low_attitude_transfer",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request, *response, false, false, false, false, true);
      });
    reverse_grasp_ik_service_ = create_service<Query>("/evaluate_open_grasp_margin_ik",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request, *response, false, false, true);
      });
    reachable_service_ = create_service<Query>("/evaluate_reachable_pre_place_ik",
      [this](const std::shared_ptr<Query::Request> request, std::shared_ptr<Query::Response> response) {
        evaluate(*request,*response,false,false,false,false,false,true);
      });
    retime_service_=create_service<srv::RetimeArmTrajectory>("/retime_arm_trajectory",
      [this](const std::shared_ptr<srv::RetimeArmTrajectory::Request> request,
             std::shared_ptr<srv::RetimeArmTrajectory::Response> response) {retime(*request,*response);});
    spline_service_=create_service<srv::RetimeArmTrajectory>("/verify_transfer_spline",
      [this](const std::shared_ptr<srv::RetimeArmTrajectory::Request> request,
             std::shared_ptr<srv::RetimeArmTrajectory::Response> response) {verify_spline(*request,*response);});
    alignment_service_=create_service<srv::VerifyStationaryAlignment>("/verify_stationary_alignment",
      [this](const std::shared_ptr<srv::VerifyStationaryAlignment::Request> request,
             std::shared_ptr<srv::VerifyStationaryAlignment::Response> response) {verify_alignment(*request,*response);});
  }
  void stop()
  {
    outside_segment_service_.reset();
    alignment_service_.reset(); spline_service_.reset(); retime_service_.reset(); descent_service_.reset();
    continuous_descent_service_.reset();
    calibrated_suffix_service_.reset();
    low_attitude_transfer_service_.reset();
    reachable_service_.reset();
    reverse_grasp_ik_service_.reset();
    service_.reset(); snapshot_client_.reset(); snapshot_group_.reset(); pipeline_.reset(); monitor_.reset();
  }

private:
  planning_interface::PlannerManagerPtr prediction_manager() const
  {
    const auto & plugins=pipeline_->getPlannerPluginNames();
    if (plugins.size()!=1) {throw std::invalid_argument("private prediction requires one OMPL manager");}
    const auto manager=pipeline_->getPlannerManager(plugins.front());
    if (!manager) {throw std::invalid_argument("private prediction OMPL manager unavailable");}
    return manager;
  }
  void install_sparse_transfer_configuration()
  {
    const auto manager=prediction_manager();
    auto configurations=manager->getPlannerConfigurations();
    auto sparse=configurations.at(sparse_transfer_baseline);
    sparse.name=sparse_transfer_configuration;
    sparse.config=sparse_transfer_settings(sparse.config);
    if (!configurations.emplace(sparse.name,sparse).second) {
      throw std::invalid_argument("private sparse transfer configuration name already used");
    }
    manager->setPlannerConfigurations(configurations);
  }
  void apply_sparse_transfer_configuration(const std::string & phase, moveit_msgs::msg::MotionPlanRequest & plan)
  {
    if (!use_sparse_transfer_response(sparse_transfer_enabled_,phase,plan)) {return;}
    const auto manager=prediction_manager();
    const auto & settings=manager->getPlannerConfigurations();
    const auto & actual=settings.at(sparse_transfer_configuration);
    if (actual.group!="panda_arm" || actual.name!=sparse_transfer_configuration ||
        actual.config!=sparse_transfer_settings(settings.at(sparse_transfer_baseline).config)) {
      throw std::invalid_argument("private sparse response changed other planner settings");
    }
    verify_private_orientation_manager(actual.config);
    const auto fraction=manager_edge_fraction(sparse_transfer_configuration,verify_ompl_response_timing(*this).edge_fraction);
    plan.planner_id=sparse_transfer_planner;
    RCLCPP_INFO(get_logger(),"PANDA_PRIVATE_SPARSE_TRANSFER {\"requested_planner\":\"RRTConnectkConfigDefault\",\"effective_planner\":\"%s\",\"interpolate\":false,\"edge_fraction\":%.12g,\"strict_response_timing_retained\":true}",
      sparse_transfer_planner,fraction);
  }
  void verify_orientation_manager(const std::string & planner)
  {
    verify_private_orientation_parameter(*this);
    const auto manager=prediction_manager();
    const auto & configurations=manager->getPlannerConfigurations();
    for (const auto & name : {std::string("panda_arm"),std::string("panda_arm[")+planner+"]"}) {
      const auto setting=configurations.find(name);
      if (setting==configurations.end()) {throw std::invalid_argument("orientation OMPL configuration missing");}
      const auto value=verify_private_orientation_manager(setting->second.config);
      RCLCPP_INFO(get_logger(),"PANDA_PRIVATE_STATE_SPACE {\"policy\":\"private_orientation_joint_space_v1\",\"configuration\":\"%s\",\"manager_joint_value\":\"%s\",\"joint_model_enforced\":true,\"internal_factory_directly_observed\":false}",name.c_str(),value.c_str());
    }
  }
  double manager_edge_fraction(const std::string & configuration,double limit)
  {
    const auto manager=prediction_manager();
    const auto & configurations=manager->getPlannerConfigurations();
    const auto setting=configurations.find(configuration);
    if (setting==configurations.end()) {throw std::invalid_argument("OMPL configuration unavailable: "+configuration);}
    const auto fraction=setting->second.config.find("longest_valid_segment_fraction");
    if (fraction==setting->second.config.end()) {throw std::invalid_argument("OMPL manager lacks explicit edge-check fraction");}
    return verify_ompl_manager_edge_fraction(fraction->second,limit);
  }
  void verify_alignment(const srv::VerifyStationaryAlignment::Request & request,
                        srv::VerifyStationaryAlignment::Response & response)
  {
    const auto began=Clock::now();const auto deadline=began+std::chrono::seconds(3);
    try {
      const auto & measured=request.measured_state;
      prediction_joint_values(measured);
      if (request.target.header.frame_id!="panda_link0" || !measured.attached_collision_objects.empty() ||
          measured.joint_state.velocity.size()!=9) {throw std::invalid_argument("invalid stationary alignment scope");}
      const auto stamp=rclcpp::Time(measured.joint_state.header.stamp).nanoseconds();
      const auto age=now().nanoseconds()-stamp;
      if (stamp<=0 || age<0 || age>150000000) {throw std::invalid_argument("stationary alignment feedback is stale");}
      for (std::size_t i=0;i<9;++i) {
        const bool finger=measured.joint_state.name[i].find("panda_finger_joint")==0;
        if (std::abs(measured.joint_state.velocity[i])>(finger?.002:.02)) {
          throw std::invalid_argument("stationary alignment feedback is moving");
        }
      }
      const auto target=readback_pose(request.target.pose);
      Query::Response report;
      const auto source=source_snapshot(report);
      response.source_acquisition_wall_s=report.source_acquisition_wall_s;
      if (!payload_phase_errors(source,"APPROACH_WORLD").empty()) {throw std::runtime_error("alignment scene phase differs");}
      auto scene=prediction_source_scene(monitor_->getRobotModel(),source);
      response.source_scope=execution_scene_scope(source);
      auto state=scene->getCurrentState();
      if (!moveit::core::robotStateMsgToRobotState(measured,state,false)) {
        throw std::runtime_error("alignment measured state conversion failed");
      }
      state.update();
      if (!state.satisfiesBounds() || scene->isStateColliding(state)) {throw std::runtime_error("alignment state is invalid");}
      const auto * base=state.getRobotModel()->getLinkModel("panda_link0");
      const auto * hand=state.getRobotModel()->getLinkModel("panda_hand");
      if (!base || !hand) {throw std::runtime_error("stationary alignment requires the Panda base and hand links");}
      const Eigen::Isometry3d actual=state.getGlobalLinkTransform(base).inverse()*state.getGlobalLinkTransform(hand);
      const Eigen::Quaterniond rotation(actual.linear());
      response.measured_pose.header.frame_id="panda_link0";
      response.measured_pose.pose.position.x=actual.translation().x();
      response.measured_pose.pose.position.y=actual.translation().y();
      response.measured_pose.pose.position.z=actual.translation().z();
      response.measured_pose.pose.orientation.x=rotation.x();response.measured_pose.pose.orientation.y=rotation.y();
      response.measured_pose.pose.orientation.z=rotation.z();response.measured_pose.pose.orientation.w=rotation.w();
      if ((actual.translation()-target.translation()).norm()>.001 ||
          rotation.angularDistance(Eigen::Quaterniond(target.linear()))>.01) {
        throw std::runtime_error("stationary alignment target is not satisfied");
      }
      response.command_clearance_policy=request.command_clearance_policy;
      if (request.command_clearance_policy==command_clearance_policy) {
        CommandWorldClearance clearance(*scene,"panda_arm",std::chrono::duration<double>(deadline-Clock::now()).count());
        clearance.observe(state);
        const auto & value=clearance.report();response.minimum_world_clearance_m=value.distance;
        response.clearance_robot_body=value.robot_body;response.clearance_world_object=value.world_object;
      } else if (request.command_clearance_policy!="none") {throw std::invalid_argument("unknown alignment clearance policy");}
      if (Clock::now()>=deadline) {throw std::runtime_error("stationary alignment exceeded work budget");}
      response.valid=true;response.reason="stationary alignment verified; no motion";
    } catch (const std::exception & error) {response.valid=false;response.reason=error.what();}
    response.wall_time_s=std::chrono::duration<double>(Clock::now()-began).count();
  }
  void retime(const srv::RetimeArmTrajectory::Request & request,srv::RetimeArmTrajectory::Response & response)
  {
    const auto began=Clock::now();const auto deadline=began+std::chrono::seconds(6);
    try {
      constexpr char lift_guard_policy[]="fixed_lift_schedule_guard_v1";
      const bool lift_guard=request.arm_timing_policy==lift_guard_policy;
      if (request.arm_timing_policy!=arm_timing_policy &&
        !(lift_guard && request.phase=="ATTACHED_LIFT" && request.command_clearance_policy==command_clearance_policy))
      {
        throw std::invalid_argument("shared retiming or guarded fixed lift policy required");
      }
      const auto spec=arm_timing_spec(request.phase);
      const auto & input=request.trajectory.joint_trajectory;
      std::set<std::string> names(input.joint_names.begin(),input.joint_names.end());
      std::set<std::string> expected;
      for (int i=1;i<=7;++i) {expected.insert("panda_joint"+std::to_string(i));}
      if (names!=expected || input.joint_names.size()!=7 || input.points.size()<2 || input.points.size()>4096 ||
          !request.trajectory.multi_dof_joint_trajectory.joint_names.empty() ||
          !request.trajectory.multi_dof_joint_trajectory.points.empty()) {
        throw std::invalid_argument("retiming input must contain only bounded Panda arm motion");
      }
      int64_t prior_ns=-1;
      for (const auto & point : input.points) {
        if (point.positions.size()!=7 || !std::all_of(point.positions.begin(),point.positions.end(),
              [](double v){return std::isfinite(v);})) {throw std::invalid_argument("retiming input positions malformed");}
        for (const auto * values : {&point.velocities,&point.accelerations,&point.effort}) {
          if ((!values->empty() && values->size()!=7) || !std::all_of(values->begin(),values->end(),
                [](double v){return std::isfinite(v);})) {throw std::invalid_argument("retiming input dynamics malformed");}
        }
        if (lift_guard) {
          const auto ns=transfer_spline_time_ns(point);
          if (point.velocities.size()!=7 || point.accelerations.size()!=7 || !point.effort.empty() ||
            ns<=prior_ns || (prior_ns<0 && ns!=0) || ns>60000000000LL)
          {
            throw std::invalid_argument("fixed lift schedule time or derivatives invalid");
          }
          prior_ns=ns;
        }
      }
      Query::Response source_report;
      const auto source=source_snapshot(source_report);
      if (!payload_phase_errors(source,request.phase).empty()) {throw std::runtime_error("retiming source contact phase differs");}
      response.source_scope=execution_scene_scope(source);
      auto scene=prediction_source_scene(monitor_->getRobotModel(),source);
      PathConstraintCheck path_constraints(*scene,request.path_constraints);
      robot_trajectory::RobotTrajectory trajectory(monitor_->getRobotModel(),"panda_arm");
      trajectory.setRobotTrajectoryMsg(scene->getCurrentState(),request.trajectory);
      if (!lift_guard) {
        const auto report=apply_shared_arm_timing(trajectory,request.phase);
        response.timing_raw_start_velocities=report.raw_start_velocities;
        response.timing_raw_end_velocities=report.raw_end_velocities;
      }
      const auto policy=request.command_clearance_policy.empty() ? "none" : request.command_clearance_policy;
      if (policy!="none" && policy!=command_clearance_policy) {throw std::invalid_argument("unknown command clearance policy");}
      std::unique_ptr<CommandWorldClearance> clearance;
      if (policy!="none") {clearance=std::make_unique<CommandWorldClearance>(*scene,"panda_arm",std::chrono::duration<double>(deadline-Clock::now()).count());}
      visit_distinct_arm_samples(trajectory,[&]() {
          if (Clock::now()>=deadline) {throw std::runtime_error("shared retiming validation budget exceeded");}
        },[&](const moveit::core::RobotState & point) {
          if (++response.validated_samples>4096 || Clock::now()>=deadline) {
            throw std::runtime_error("shared retiming validation budget exceeded");
          }
          if (!point.satisfiesBounds() || scene->isStateColliding(point) || !path_constraints.satisfied(point)) {
            throw std::runtime_error("shared retimed actual-scene path is invalid");
          }
          if (clearance) {clearance->observe(point);}
        });
      if (lift_guard) {response.trajectory=request.trajectory;}
      else {trajectory.getRobotTrajectoryMsg(response.trajectory);}
      response.path_constraints_checked=path_constraints.active();
      response.command_clearance_policy=policy;
      if (clearance) {
        const auto & value=clearance->report();response.minimum_world_clearance_m=value.distance;
        response.clearance_sample_index=value.sample_index;response.clearance_samples=value.samples;
        response.clearance_robot_body=value.robot_body;response.clearance_world_object=value.world_object;
        response.clearance_wall_time_s=clearance->wall_time_s();
      }
      response.arm_timing_policy=request.arm_timing_policy;response.timing_phase=request.phase;response.timing_applied=!lift_guard;
      response.timing_velocity_scaling=spec.velocity;response.timing_acceleration_scaling=spec.acceleration;
      response.timing_path_tolerance=arm_timing_path_tolerance;response.timing_resample_dt=arm_timing_resample_dt;
      response.timing_min_angle=arm_timing_min_angle;
      if (Clock::now()>=deadline) {throw std::runtime_error("shared retiming wall budget exceeded");}
      response.valid=true;
      response.reason=lift_guard ? "fixed lift schedule actual-scene checked without retiming; not executed" :
        "shared arm trajectory retimed and actual-scene checked; not executed";
    } catch (const std::exception & error) {response.valid=false;response.reason=error.what();}
    response.wall_time_s=std::chrono::duration<double>(Clock::now()-began).count();
  }

  void verify_spline(const srv::RetimeArmTrajectory::Request & request, srv::RetimeArmTrajectory::Response & response)
  {
    const auto began = Clock::now();
    const auto deadline = began + std::chrono::seconds(6);
    auto check_deadline = [&] {
      if (Clock::now() >= deadline) {throw std::runtime_error("transfer spline audit wall budget exceeded");}
    };
    try {
      if (request.arm_timing_policy != transfer_spline_guard_policy || request.phase != "ATTACHED_TRANSFER" ||
          request.command_clearance_policy != command_clearance_policy ||
          request.path_constraints.orientation_constraints.empty() ||
          !request.trajectory.multi_dof_joint_trajectory.points.empty() ||
          !request.trajectory.multi_dof_joint_trajectory.joint_names.empty()) {
        throw std::invalid_argument("transfer spline audit requires the guarded loaded phase and original attitude constraints");
      }
      const auto model = monitor_->getRobotModel();
      const auto * group = model->getJointModelGroup("panda_arm");
      const auto & path = request.trajectory.joint_trajectory;
      if (!group || group->getVariableCount() != 7 || path.joint_names != group->getVariableNames()) {
        throw std::invalid_argument("transfer spline audit requires canonical Panda arm joints");
      }
      const auto scale = arm_timing_spec(request.phase);
      std::array<TransferSplineLimits, 7> limits{};
      for (std::size_t j = 0; j < limits.size(); ++j) {
        const auto & name = path.joint_names[j];
        const auto & bounds = model->getVariableBounds(name);
        const auto prefix = "robot_description_planning.joint_limits." + name;
        if (!bounds.position_bounded_ || !bounds.velocity_bounded_ || !bounds.acceleration_bounded_ ||
            !has_parameter(prefix + ".has_jerk_limits") || !get_parameter(prefix + ".has_jerk_limits").as_bool() ||
            !has_parameter(prefix + ".max_jerk")) {
          throw std::invalid_argument("transfer spline audit requires configured Panda motion limits");
        }
        limits[j] = {bounds.min_position_, bounds.max_position_, bounds.max_velocity_ * scale.velocity,
          bounds.max_acceleration_ * scale.acceleration, get_parameter(prefix + ".max_jerk").as_double()};
      }
      verify_transfer_spline(path, limits, check_deadline);
      Query::Response source_report;
      const auto source = source_snapshot(source_report);
      if (!payload_phase_errors(source, request.phase).empty()) {throw std::runtime_error("transfer spline source contact phase differs");}
      response.source_scope = execution_scene_scope(source);
      const auto scene = prediction_source_scene(model, source);
      auto state = scene->getCurrentState();
      for (std::size_t j = 0; j < limits.size(); ++j) {
        if (std::abs(state.getVariablePosition(path.joint_names[j]) - path.points.front().positions[j]) > .005) {
          throw std::runtime_error("transfer spline start does not match measured scene joints");
        }
      }
      PathConstraintCheck constraints(*scene, request.path_constraints);
      CommandWorldClearance clearance(*scene, "panda_arm", std::chrono::duration<double>(deadline - Clock::now()).count());
      auto sample = [&](const double * positions) {
        check_deadline();
        if (++response.validated_samples > 4096) {throw std::runtime_error("transfer spline scene sample budget exceeded");}
        state.setJointGroupPositions(group, positions);
        state.update();
        if (!state.satisfiesBounds() || scene->isStateColliding(state) || !constraints.satisfied(state)) {
          throw std::runtime_error("transfer spline sampled scene or attitude is invalid");
        }
        clearance.observe(state);
      };
      sample(path.points.front().positions.data());
      for (std::size_t i = 1; i < path.points.size(); ++i) {
        const auto midpoint = transfer_spline_midpoint(path.points[i - 1], path.points[i]);
        sample(midpoint.data());
        sample(path.points[i].positions.data());
      }
      const auto & minimum = clearance.report();
      response.path_constraints_checked = true;
      response.command_clearance_policy = command_clearance_policy;
      response.minimum_world_clearance_m = minimum.distance;
      response.clearance_sample_index = minimum.sample_index;
      response.clearance_samples = minimum.samples;
      response.clearance_robot_body = minimum.robot_body;
      response.clearance_world_object = minimum.world_object;
      response.clearance_wall_time_s = clearance.wall_time_s();
      response.arm_timing_policy = transfer_spline_guard_policy;
      response.timing_phase = request.phase;
      check_deadline();
      // This endpoint attests to the supplied command; it never retimes or executes it.
      response.trajectory = request.trajectory;
      response.valid = true;
      response.reason = transfer_spline_guard_passed;
    } catch (const std::exception & error) {response.valid = false; response.reason = error.what();}
    response.wall_time_s = std::chrono::duration<double>(Clock::now() - began).count();
  }

  moveit_msgs::msg::PlanningScene source_snapshot(Query::Response & response)
  {
    const auto began = Clock::now();
    const auto deadline = began + std::chrono::seconds(2);
    auto remaining = [&]() {
        return std::max(Clock::duration::zero(), deadline - Clock::now());
      };
    try {
      if (!snapshot_client_->wait_for_service(remaining())) {
        throw std::runtime_error("authoritative scene service unavailable within source budget");
      }
      auto request = std::make_shared<Snapshot::Request>();
      request->components.components = prediction_source_components();
      response.source_components = request->components.components;
      auto pending = snapshot_client_->async_send_request(request);
      if (pending.wait_for(remaining()) != std::future_status::ready) {
        snapshot_client_->remove_pending_request(pending);
        throw std::runtime_error("authoritative scene snapshot exceeded source budget");
      }
      auto result = pending.get();
      response.source_snapshot_received = true;
      response.source_is_diff = result->scene.is_diff;
      response.source_acquisition_wall_s = std::chrono::duration<double>(Clock::now() - began).count();
      if (Clock::now() >= deadline) {throw std::runtime_error("authoritative scene snapshot exceeded source budget");}
      return result->scene;
    } catch (...) {
      response.source_acquisition_wall_s = std::chrono::duration<double>(Clock::now() - began).count();
      throw;
    }
  }

  void verify_outside(const Query::Request & req,Query::Response & res)
  {
    const auto began=Clock::now(),deadline=began+std::chrono::seconds(6);
    auto check=[&](){if(Clock::now()>=deadline){throw std::runtime_error("outside segment scene budget exhausted");}};
    res.source_acquisition="authoritative_scene_snapshot_v1";res.failure_stage="request";
    res.error_code.val=moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    try {
      const bool carry=req.phase=="ATTACHED_TRANSFER",live=req.source_phase==req.phase;
      const auto & refs=req.motion_plan_request.reference_trajectories;
      if (req.mode!=Query::Request::CARTESIAN || (!carry && req.phase!="ATTACHED_DESCENT") ||
          (!live && req.source_phase!="APPROACH_WORLD") || req.header.frame_id!="panda_link0" ||
          req.waypoints.size()!=1 || req.max_step!=.001 || req.velocity_scaling!=(carry?.03:.01) ||
          req.acceleration_scaling!=(carry?.02:.01) || req.start_state.attached_collision_objects.size()!=1 ||
          req.payload.primitives.size()!=1 || req.payload.primitives[0].dimensions.size()!=3 ||
          req.payload.primitives[0].dimensions[0]!=.05 || req.payload.primitives[0].dimensions[1]!=.05 ||
          req.payload.primitives[0].dimensions[2]!=.08 ||
          refs.size()!=1 || refs[0].joint_trajectory.size()!=1 || !refs[0].cartesian_trajectory.empty() ||
          req.measure_palm_goal_clearance || req.measure_release_start_clearance || req.ik_joint7_consistency_rad!=0.) {
        throw std::invalid_argument("outside segment request scope differs");
      }
      const auto & path=refs[0].joint_trajectory[0];
      res.failure_stage="source_snapshot";const auto raw=source_snapshot(res);res.source_scope=execution_scene_scope(raw);
      res.failure_stage="source_phase";auto source=prediction_source_scene(monitor_->getRobotModel(),raw);
      if(!payload_phase_errors(raw,req.source_phase).empty()){throw std::runtime_error("outside segment source ownership differs");}
      if(live){
        const auto actual=readback_box(raw.robot_state.attached_collision_objects.at(0).object);
        const auto proposed=readback_box(req.payload);
        if ((actual.translation()-proposed.translation()).norm()>1e-6 ||
            Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(proposed.linear()))>1e-5){
          throw std::runtime_error("outside segment does not use the measured attachment");
        }
      }
      auto scene=payload_prediction_scene(source,req.start_state,req.payload,req.source_phase,req.phase);
      moveit_msgs::msg::PlanningScene snapshot;scene->getPlanningSceneMsg(snapshot);res.predicted_scope=execution_scene_scope(snapshot);
      auto state=scene->getCurrentState();const auto * group=state.getRobotModel()->getJointModelGroup("panda_arm");
      res.failure_stage="path_validation";
      if (!group || path.joint_names!=group->getVariableNames() || path.points.size()<2 || path.points.size()>1501 ||
          transfer_spline_time_ns(path.points.back())>(carry?30000000000LL:15000000000LL)) {
        throw std::runtime_error("outside segment arm order, duration or size differs");
      }
      std::array<TransferSplineLimits,7> caps{};
      for(size_t j=0;j<7;++j){
        const auto & name=path.joint_names.at(j);const auto & b=state.getRobotModel()->getVariableBounds(name);
        const auto param="robot_description_planning.joint_limits."+name;
        if(!b.position_bounded_ || !b.velocity_bounded_ || !b.acceleration_bounded_ ||
           !get_parameter(param+".has_jerk_limits").as_bool()){throw std::runtime_error("outside segment limits missing");}
        caps[j]={b.min_position_,b.max_position_,b.max_velocity_*req.velocity_scaling,
          b.max_acceleration_*req.acceleration_scaling,get_parameter(param+".max_jerk").as_double()};
      }
      verify_transfer_spline(path,caps,check);
      for(size_t j=0;j<7;++j){
        const auto & name=path.joint_names[j];const double q=state.getVariablePosition(name);
        const double first=path.points.front().positions[j],scene_q=source->getCurrentState().getVariablePosition(name);
        if(!std::isfinite(q) || !std::isfinite(first) || std::abs(q-first)>1e-8 ||
           (live && (!std::isfinite(scene_q) || std::abs(q-scene_q)>.005))){
          std::ostringstream why;
          why<<std::setprecision(17)<<"outside segment joint start differs: first_offending_joint="<<name
             <<" request_stamp_ns="<<rclcpp::Time(req.start_state.joint_state.header.stamp).nanoseconds()
             <<" scene_stamp_ns="<<rclcpp::Time(raw.robot_state.joint_state.header.stamp).nanoseconds()
             <<" live="<<live<<" joints(request,path,scene)=";
          for (size_t k=0;k<path.joint_names.size();++k) {
            const auto & joint=path.joint_names[k];
            why<<joint<<':'<<state.getVariablePosition(joint)<<','<<path.points.front().positions[k]
               <<','<<source->getCurrentState().getVariablePosition(joint)<<';';
          }
          throw std::runtime_error(why.str());
        }
      }
      const auto base=state.getGlobalLinkTransform("panda_link0").inverse();
      auto palm=[&]()->Eigen::Isometry3d{return base*state.getGlobalLinkTransform("panda_hand");};
      const auto origin=palm(),goal=readback_pose(req.waypoints[0]);
      const Eigen::Vector3d span=goal.translation()-origin.translation();const double length=span.norm();
      const Eigen::Quaterniond from(origin.linear()),to(goal.linear());
      if (!(length>=.005 && length<=.15 && from.angularDistance(to)<=(carry?.14:.01)) ||
          (carry?std::abs(span.z())>.012:(span.z()>-.005 || span.z()<-.025 || span.head<2>().norm()>.001))){
        throw std::runtime_error("outside segment Cartesian envelope differs");
      }
      CommandWorldClearance clearance(*scene,"panda_arm",std::chrono::duration<double>(deadline-Clock::now()).count());
      double progress=0.,joint_length=0.,minimum=std::numeric_limits<double>::infinity();size_t samples=0;
      auto sample=[&](const double * q){
        check();state.setJointGroupPositions(group,q);state.update();
        if(!state.satisfiesBounds() || scene->isStateColliding(state)) {throw std::runtime_error("outside segment bounds/collision refusal");}
        ++samples;minimum=std::min(minimum,clearance.measure(state).distance);
        if(minimum<.005){throw std::runtime_error("outside segment below 5 mm clearance");}
        const auto hand=palm();const Eigen::Vector3d v=hand.translation()-origin.translation();
        const double along=v.dot(span)/length,t=std::clamp(along/length,0.,1.);
        if((v-t*span).norm()>1e-5 || along<progress-1e-5 ||
           from.slerp(t,to).angularDistance(Eigen::Quaterniond(hand.linear()))>1e-5){
          throw std::runtime_error("outside segment leaves Cartesian corridor");
        }
        progress=std::max(progress,along);
      };
      sample(path.points.front().positions.data());
      for(size_t i=1;i<path.points.size();++i){
        const auto & a=path.points[i-1];const auto & b=path.points[i];
        if(transfer_spline_time_ns(b)-transfer_spline_time_ns(a)>40000000LL){throw std::runtime_error("outside time grid too sparse");}
        double sum=0.;for(size_t j=0;j<7;++j){sum+=std::pow(a.positions[j]-b.positions[j],2);}
        joint_length+=std::sqrt(sum);
        sample(transfer_spline_midpoint(a,b).data());sample(b.positions.data());
      }
      if((palm().translation()-goal.translation()).norm()>1e-5 || joint_length>(carry?4.5:.5)){
        throw std::runtime_error("outside segment endpoint or joint length refused");
      }
      check();moveit::core::robotStateToRobotStateMsg(state,res.solution);
      res.trajectory.joint_trajectory=path;res.fraction=1.;res.valid=true;
      std::ostringstream proof;proof<<std::setprecision(17)<<"outside reference spline verified; not executed "
        <<"{\"minimum_m\":"<<minimum<<",\"samples\":"<<samples<<"}";
      res.reason=proof.str();res.error_code.val=1;res.failure_stage.clear();
    }catch(const std::exception & e){res.valid=false;res.reason=e.what();}
    res.wall_time_s=std::chrono::duration<double>(Clock::now()-began).count();
  }

  void evaluate(const Query::Request & request, Query::Response & response, bool velocity_limited = false,
    bool continuous_descent = false, bool reverse_grasp_ik = false, bool calibrated_suffix = false,
    bool low_attitude_transfer = false, bool reachable = false)
  {
    const auto began = Clock::now();
    const auto deadline = began + std::chrono::seconds(6);
    response.error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;
    response.source_acquisition = "authoritative_scene_snapshot_v1";
    response.failure_stage = "request";
    PredictionValidityAudit validity_audit;
    std::vector<std::string> first_collision_names;
    std::vector<double> first_collision_positions;
    try {
      if (request.mode > Query::Request::PLAN) {throw std::invalid_argument("unknown prediction mode");}
      if (reachable && (request.mode!=Query::Request::IK || request.phase!="ATTACHED_DESCENT" ||
          request.source_phase!="APPROACH_WORLD" || request.header.frame_id!="panda_link0" ||
          request.start_state.attached_collision_objects.size()!=1 || request.ik_joint7_consistency_rad!=0. ||
          request.measure_palm_goal_clearance || request.measure_release_start_clearance)) {
        throw std::invalid_argument("reachable pre-place requires a nominal attached endpoint from approach");
      }
      if (low_attitude_transfer) {
        const auto & plan = request.motion_plan_request;
        if (request.mode != Query::Request::PLAN || request.phase != "ATTACHED_TRANSFER" ||
            (request.source_phase != "APPROACH_WORLD" && request.source_phase != "ATTACHED_TRANSFER") ||
            request.start_state.attached_collision_objects.size() != 1 ||
            request.measure_palm_goal_clearance || request.measure_release_start_clearance ||
            !use_sparse_transfer_response(sparse_transfer_enabled_,request.phase,plan)) {
          throw std::invalid_argument("low-attitude transfer requires scoped joint-goal planning");
        }
        const auto & attitude = plan.path_constraints.orientation_constraints.front();
        if (attitude.absolute_x_axis_tolerance != .1 || attitude.absolute_y_axis_tolerance != .1 ||
            attitude.absolute_z_axis_tolerance != .1) {
          throw std::invalid_argument("low-attitude transfer requires fixed three-axis tolerances");
        }
      }
      if (calibrated_suffix && !calibrated_suffix_scope(request.mode, request.source_phase, request.phase,
          !request.start_state.attached_collision_objects.empty(), request.measure_release_start_clearance)) {
        throw std::invalid_argument("calibrated suffix requires a held transfer owner and a bounded preview phase");
      }
      if (reverse_grasp_ik && (request.mode != Query::Request::IK || request.source_phase != "APPROACH_WORLD" ||
          request.phase != "READY_WORLD" || request.ik_joint7_consistency_rad != 0.)) {
        throw std::invalid_argument("quality-margin IK requires private open-grasp scope");
      }
      if (velocity_limited && (request.mode != Query::Request::CARTESIAN || request.phase != "ATTACHED_DESCENT" ||
          (!calibrated_suffix && !descent_source_allowed(request.source_phase, continuous_descent)) ||
          request.waypoints.empty() || request.waypoints.size() > (continuous_descent ? 3u : 1u))) {
        throw std::invalid_argument("unsupported attached Cartesian descent horizon");
      }
      const bool consistent_wrist = wrist_consistency_requested(request.mode, request.source_phase,
        request.phase, request.ik_joint7_consistency_rad);
      if (request.measure_palm_goal_clearance &&
          (request.mode!=Query::Request::CARTESIAN || request.phase!="ATTACHED_DESCENT"))
      {throw std::invalid_argument("palm goal clearance requires private Cartesian descent");}
      if (request.measure_release_start_clearance &&
          (request.mode != Query::Request::PLAN || (!calibrated_suffix && request.source_phase != "APPROACH_WORLD") ||
          request.phase != "RELEASED_CLEARANCE" || !request.start_state.attached_collision_objects.empty())) {
        throw std::invalid_argument("release start clearance requires the nominal detached retreat plan");
      }
      if (request.mode != Query::Request::PLAN &&
        (request.waypoints.empty() || request.waypoints.size() > 16 ||
          (request.mode == Query::Request::IK && request.waypoints.size() != 1)))
      {throw std::invalid_argument("invalid prediction waypoints");}
      if (!std::isfinite(request.velocity_scaling) || request.velocity_scaling <= 0 || request.velocity_scaling > 1 ||
        !std::isfinite(request.acceleration_scaling) || request.acceleration_scaling <= 0 || request.acceleration_scaling > 1)
      {throw std::invalid_argument("invalid prediction scaling");}
      if (request.mode == Query::Request::CARTESIAN &&
        (!std::isfinite(request.max_step) || request.max_step < 0.001 || request.max_step > 0.02))
      {throw std::invalid_argument("prediction step outside 1..20mm bounds");}
      response.failure_stage = "source_snapshot";
      const auto raw_source = source_snapshot(response);
      response.source_scope = execution_scene_scope(raw_source);
      auto source = prediction_source_scene(monitor_->getRobotModel(), raw_source);
      response.failure_stage = "source_phase";
      const auto source_errors = payload_phase_errors(raw_source, request.source_phase);
      if (!source_errors.empty()) {throw std::invalid_argument("source phase: " + source_errors.front());}
      if ((calibrated_suffix || (low_attitude_transfer && request.source_phase == "ATTACHED_TRANSFER")) &&
          !request.start_state.attached_collision_objects.empty()) {
        const auto owned = readback_box(raw_source.robot_state.attached_collision_objects.at(0).object);
        const auto predicted = readback_box(request.payload);
        const auto angle = Eigen::Quaterniond(owned.linear()).angularDistance(Eigen::Quaterniond(predicted.linear()));
        if ((owned.translation() - predicted.translation()).norm() > 1e-6 || angle > 1e-5) {
          throw std::invalid_argument("calibrated suffix cannot change the owned hand-to-object transform");
        }
      }
      response.failure_stage = "request";
      auto scene = payload_prediction_scene(source, request.start_state, request.payload,
        request.source_phase, request.phase);
      moveit_msgs::msg::PlanningScene raw_prediction;
      scene->getPlanningSceneMsg(raw_prediction);
      response.predicted_scope = execution_scene_scope(raw_prediction);
      auto state = scene->getCurrentState();
      const auto * group = state.getRobotModel()->getJointModelGroup("panda_arm");
      const auto * link = state.getRobotModel()->getLinkModel("panda_hand");
      if (!group || !link) {throw std::invalid_argument("Panda arm or hand model missing");}
      const auto & names = group->getVariableNames();
      if (reverse_grasp_ik && (names.size() != panda_quality_names.size() ||
          !std::equal(names.begin(), names.end(), panda_quality_names.begin()))) {
        throw std::invalid_argument("quality-margin IK requires verified Panda joint order");
      }
      std::size_t checks = 0;
      bool work_exhausted = false;
      auto validity = [&](moveit::core::RobotState * candidate,
          const moveit::core::JointModelGroup * active, const double * values) {
          if (++checks > 4096 || Clock::now() >= deadline) {work_exhausted = true; return false;}
          candidate->setJointGroupPositions(active, values);
          candidate->update();
          if (request.mode == Query::Request::CARTESIAN || request.mode == Query::Request::IK) {
            return validity_audit.check([&]() {
                return candidate->satisfiesBounds() &&
                  (!reverse_grasp_ik || panda_quality_margin(values) >= reverse_grasp_minimum_margin);
              },
              [&]() {return scene->isStateColliding(*candidate);}, [&]() {
                first_collision_names = active->getVariableNames();
                candidate->copyJointGroupPositions(active, first_collision_positions);
                collision_detection::CollisionRequest query;
                query.contacts = true;
                query.max_contacts = query.max_contacts_per_pair = 1;
                collision_detection::CollisionResult result;
                scene->checkCollision(query, result, *candidate);
                if (result.contacts.empty()) {return std::make_pair(std::string{}, std::string{});}
                return result.contacts.begin()->first;
              });
          }
          return candidate->satisfiesBounds() && !scene->isStateColliding(*candidate);
        };
      response.failure_stage = "start_state";
      if (scene->isStateColliding(state)) {
        response.error_code.val = moveit_msgs::msg::MoveItErrorCodes::START_STATE_IN_COLLISION;
        throw std::runtime_error("predicted start is in collision");
      }
      EigenSTL::vector_Isometry3d waypoints;
      if (request.mode != Query::Request::PLAN) {
        response.failure_stage = "request";
        if (request.header.frame_id != "world" && request.header.frame_id != "panda_link0") {
          throw std::invalid_argument("prediction waypoints require a fixed base frame");
        }
        if (!scene->knowsFrameTransform(request.header.frame_id)) {
          throw std::invalid_argument("prediction waypoint frame unavailable");
        }
        for (const auto & pose : request.waypoints) {
          auto target = scene->getFrameTransform(request.header.frame_id) * readback_pose(pose);
          if (target.translation().norm() > 2) {throw std::invalid_argument("waypoint outside prediction envelope");}
          waypoints.push_back(target);
        }
      }
      robot_trajectory::RobotTrajectory trajectory(state.getRobotModel(), "panda_arm");
      const Eigen::Isometry3d start_hand = velocity_limited ? state.getGlobalLinkTransform(link) :
        Eigen::Isometry3d::Identity();
      if (request.mode==Query::Request::PLAN) {response.failure_stage="request";}
      PathConstraintCheck path_constraints(*scene,request.mode==Query::Request::PLAN ?
        request.motion_plan_request.path_constraints : moveit_msgs::msg::Constraints{});
      const bool transfer_plan=request.mode==Query::Request::PLAN && request.phase=="ATTACHED_TRANSFER" &&
        (request.source_phase=="APPROACH_WORLD" || request.source_phase=="ATTACHED_TRANSFER");
      const auto validate_path = [&](const robot_trajectory::RobotTrajectory & path,
          const Eigen::Isometry3d & begin_hand, const Eigen::Isometry3d & goal_hand) {
        response.failure_stage = "path_validation";
        if (path.getWayPointCount() < 2 || path.getWayPointCount() > 4096) {
          throw std::runtime_error("private path waypoint bound exceeded");
        }
        double descent_progress = 0.;
        for (std::size_t index = 0; index < path.getWayPointCount(); ++index) {
          const auto & end = path.getWayPoint(index);
          const auto & start = path.getWayPoint(index == 0 ? 0 : index - 1);
          const double distance = start.distance(end, group);
          if (!std::isfinite(distance) || distance > 20) {throw std::runtime_error("invalid private joint segment");}
          const auto steps = std::max(1, static_cast<int>(std::ceil(distance / 0.02)));
          for (int step = 0; step <= steps; ++step) {
            const auto limit=private_path_limit(++checks,Clock::now()>=deadline,transfer_plan);
            if (limit==PrivatePathLimit::transfer_samples) {
              response.failure_stage=transfer_path_capacity_stage;
              throw std::runtime_error(transfer_path_capacity_reason);
            }
            if (limit==PrivatePathLimit::budget) {
              response.failure_stage = "budget"; throw std::runtime_error("prediction work budget exceeded");
            }
            auto point = start;
            start.interpolate(end, static_cast<double>(step) / steps, point);
            point.update();
            if (!point.satisfiesBounds() || scene->isStateColliding(point) || !path_constraints.satisfied(point)) {
              throw std::runtime_error("private path validation failed");
            }
            if (velocity_limited) {
              const double progress = velocity_limited_descent_progress(begin_hand, goal_hand,
                point.getGlobalLinkTransform(link));
              if (progress < descent_progress - .001 || progress > 1.001) {
                throw std::runtime_error("retimed velocity-limited descent has invalid progress");
              }
              descent_progress = std::max(descent_progress, progress);
            }
          }
        }
        if (velocity_limited && descent_progress < .999) {
          throw std::runtime_error("retimed velocity-limited descent did not reach its waypoint");
        }
      };
      const auto retime_cartesian = [&](robot_trajectory::RobotTrajectory & path) {
        if (!prediction_time_parameterize(path, request.velocity_scaling, request.acceleration_scaling)) {
          throw std::runtime_error("private Cartesian timing failed");
        }
      };
      bool trajectory_audited = false;
      if (request.mode == Query::Request::IK) {
        response.failure_stage = "ik";
        auto ik_deadline=Clock::now()+std::chrono::milliseconds(200);
        Eigen::VectorXd checked_endpoint;
        if (reachable) {
          response.failure_stage="request";
          const auto observation=reachable_pre_place(*scene,state,waypoints.front(),std::min(ik_deadline,deadline));
          state.copyJointGroupPositions(group,checked_endpoint);
          RCLCPP_INFO(get_logger(),"PANDA_REACHABLE_PRE_PLACE first_contact=%s corrections=%u",
            observation.contact.empty()?"none":observation.contact.c_str(),observation.corrections);
          response.failure_stage="ik";
        }
        std::vector<double> consistency;
        if (consistent_wrist) {
          response.failure_stage = "request";
          std::vector<double> seed, lower, upper;
          state.copyJointGroupPositions(group, seed);
          for (const auto & name : group->getVariableNames()) {
            const auto & bounds = state.getRobotModel()->getVariableBounds(name);
            if (!bounds.position_bounded_) {throw std::invalid_argument("unbounded consistency joint");}
            lower.push_back(bounds.min_position_); upper.push_back(bounds.max_position_);
          }
          consistency = wrist_consistency_limits(group->getVariableNames(), seed, lower, upper,
            request.ik_joint7_consistency_rad);
          response.ik_consistency_seed_joint7 = seed[6];
          response.ik_consistency_lower_bounds = lower;
          response.ik_consistency_upper_bounds = upper;
          response.ik_consistency_limits = consistency;
          response.ik_consistency_applied = true;
          response.failure_stage = "ik";
        }
        response.ik_diagnostics_available = true;
        const double remaining=reachable ? std::chrono::duration<double>(std::min(ik_deadline,deadline)-Clock::now()).count() : .2;
        if (remaining<=0.) {throw std::runtime_error("pre-place seed time exhausted");}
        const bool solved = consistency.empty() ?
          state.setFromIK(group, waypoints.front(), "panda_hand", remaining, validity) :
          state.setFromIK(group, waypoints.front(), "panda_hand", consistency, 0.2, validity);
        if (!solved) {
          if (work_exhausted) {response.failure_stage = "budget"; throw std::runtime_error("prediction work budget exceeded");}
          response.error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
          throw std::runtime_error("private collision-aware IK failed");
        }
        if (reachable) {
          Eigen::VectorXd solved_endpoint;
          state.copyJointGroupPositions(group,solved_endpoint);
          if (!solved_endpoint.isApprox(checked_endpoint,1.e-8) || Clock::now()>=ik_deadline) {
            throw std::runtime_error("IK did not confirm the budgeted clearance-checked pre-place seed");
          }
          // Return the exact state checked for reach, pose and whole-robot clearance.
          state.setJointGroupPositions(group,checked_endpoint);
          state.update();
        }
        if (reverse_grasp_ik) {
          std::vector<double> positions;
          state.copyJointGroupPositions(group, positions);
          if (panda_quality_margin(positions.data()) < reverse_grasp_minimum_margin) {
            throw std::runtime_error("private grasp IK returned below the conservative joint margin");
          }
        }
        if (consistent_wrist) {
          response.failure_stage = "ik_consistency";
          response.ik_consistency_solution_available = true;
          const double actual = state.getVariablePosition("panda_joint7");
          response.ik_consistency_solution_joint7 = actual;
          response.ik_consistency_solution_delta_rad = std::abs(actual - response.ik_consistency_seed_joint7);
          response.ik_consistency_verified = wrist_consistency_satisfied(response.ik_consistency_seed_joint7,
            actual, request.ik_joint7_consistency_rad);
          if (!response.ik_consistency_verified) {throw std::runtime_error("private IK wrist consistency violated");}
        }
        response.fraction = 1;
      } else if (request.mode == Query::Request::CARTESIAN) {
        response.failure_stage = "cartesian";
        response.cartesian_diagnostics_available = true;
        if (velocity_limited) {
          DescentClearance score_clearance;
          std::unique_ptr<CommandWorldClearance> distance;
          if (continuous_descent) {
            const double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
            if (remaining <= 0.) {
              response.failure_stage = "budget";
              throw std::runtime_error("prediction work budget exceeded");
            }
            distance = std::make_unique<CommandWorldClearance>(*scene, "panda_arm", std::min(6., remaining));
            score_clearance = [&](const moveit::core::RobotState & sample) {
              if (++checks > 4096 || Clock::now() >= deadline) {
                response.failure_stage = "budget";
                throw std::runtime_error("prediction work budget exceeded");
              }
              return distance->measure(sample).distance;
            };
          }
          const auto check_sample = [&](moveit::core::RobotState & sample) {
              std::vector<double> positions;
              sample.copyJointGroupPositions(group, positions);
              const bool accepted = validity(&sample, group, positions.data());
              if (work_exhausted) {
                response.failure_stage = "budget";
                throw std::runtime_error("prediction work budget exceeded");
              }
              return accepted;
            };
          if (waypoints.size() == 1) {
            append_velocity_limited_descent(trajectory, state, link, waypoints.front(), request.max_step,
              check_sample, continuous_descent, score_clearance);
          } else {
            const auto checked_segment = [&](const moveit::core::RobotState & start,
                const Eigen::Isometry3d & goal, double bias, DescentJoints * direction) {
              response.failure_stage = "cartesian";
              robot_trajectory::RobotTrajectory candidate(state.getRobotModel(), "panda_arm");
              append_velocity_limited_descent(candidate, start, link, goal, request.max_step,
                check_sample, true, score_clearance, bias, direction);
              retime_cartesian(candidate);
              double length = 0.;
              Eigen::VectorXd previous, next;
              candidate.getFirstWayPoint().copyJointGroupPositions(group, previous);
              for (size_t i = 1; i < candidate.getWayPointCount(); ++i) {
                candidate.getWayPoint(i).copyJointGroupPositions(group, next);
                length += (next - previous).norm();
                previous = next;
              }
              if (!std::isfinite(length) || length > .5 || !std::isfinite(candidate.getDuration()) ||
                  candidate.getDuration() > 15.) {
                throw std::runtime_error("continuous descent horizon segment exceeds contact-zone limits");
              }
              validate_path(candidate, start.getGlobalLinkTransform(link), goal);
              return candidate;
            };
            const std::array<std::array<double, 2>, 7> branches{{
              {0., 0.}, {.008, 0.}, {-.008, 0.}, {.008, .008}, {-.008, -.008},
              {.016, .016}, {-.016, -.016},
            }};
            for (size_t index = 0; index < (waypoints.size() == 2 ? 3u : branches.size()); ++index) {
              try {
                DescentJoints direction = DescentJoints::Zero();
                auto first = checked_segment(state, waypoints[0], branches[index][0], &direction);
                auto second = checked_segment(first.getLastWayPoint(), waypoints[1], branches[index][1], &direction);
                if (waypoints.size() == 3) {
                  checked_segment(second.getLastWayPoint(), waypoints[2], 0., nullptr);
                }
                trajectory = std::move(first);
                trajectory_audited = true;
                break;
              } catch (const std::runtime_error & error) {
                const std::string_view reason = error.what();
                if (response.failure_stage == "budget" ||
                    (reason != "continuous descent horizon segment exceeds contact-zone limits" &&
                     reason != "velocity-limited descent sample violates bounds or collides" &&
                     reason != "velocity-limited descent joint step exceeded" &&
                     reason != "velocity-limited descent pose correction did not converge" &&
                     reason != "velocity-limited descent Jacobian is singular or poorly conditioned" &&
                     reason != "private Cartesian timing failed" &&
                     reason != "private path validation failed" &&
                     reason != "retimed velocity-limited descent left the requested pose segment" &&
                     reason != "retimed velocity-limited descent has invalid progress" &&
                     reason != "retimed velocity-limited descent did not reach its waypoint")) {throw;}
              }
            }
            if (!trajectory_audited) {
              response.failure_stage = "cartesian";
              throw std::runtime_error("continuous descent horizon found no feasible branch");
            }
          }
          response.fraction = 1.;
        } else {
          std::vector<moveit::core::RobotStatePtr> path;
          response.fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
            &state, group, path, link, waypoints, true, moveit::core::MaxEEFStep(request.max_step),
            moveit::core::CartesianPrecision(), validity);
          if (work_exhausted) {response.failure_stage = "budget"; throw std::runtime_error("prediction work budget exceeded");}
          if (path.size() < 2 || response.fraction < 0.98) {throw std::runtime_error("private Cartesian path incomplete");}
          for (const auto & point : path) {trajectory.addSuffixWayPoint(*point, 0);}
        }
        if (!trajectory_audited) {retime_cartesian(trajectory);}
      } else {
        response.failure_stage = "request";
        verify_ompl_response_timing(*this);
        auto plan = request.motion_plan_request;
        if (plan.group_name != "panda_arm" || plan.num_planning_attempts != 1 ||
          !std::isfinite(plan.allowed_planning_time) || plan.allowed_planning_time <= 0 || plan.allowed_planning_time > 5 ||
          plan.goal_constraints.size() != 1 || !plan.reference_trajectories.empty() ||
          (plan.planner_id != "RRTConnectkConfigDefault" && plan.planner_id != "PRMkConfigDefault" &&
            plan.planner_id != "RRTstarkConfigDefault"))
        {throw std::invalid_argument("unbounded or unsupported prediction planning request");}
        if (request.measure_release_start_clearance) {
          const double first = state.getVariablePosition("panda_finger_joint1");
          const double second = state.getVariablePosition("panda_finger_joint2");
          if (first <= 0. || first > .04 || first != second) {
            throw std::invalid_argument("release start clearance requires symmetric planned open fingers");
          }
          const double remaining = std::chrono::duration<double>(deadline-Clock::now()).count();
          if (remaining <= 0.) {throw std::runtime_error("prediction budget exhausted before release clearance");}
          CommandWorldClearance clearance(*scene,"panda_arm",std::min(6.,remaining));
          clearance.observe(state);
          const auto & minimum = clearance.report();
          if (minimum.distance < 0.) {throw std::runtime_error("negative release start clearance");}
          response.release_start_clearance_available = true;
          response.release_start_clearance_m = minimum.distance;
          response.release_start_clearance_robot_body = minimum.robot_body;
          response.release_start_clearance_world_object = minimum.world_object;
          if (minimum.distance < .005) {
            response.failure_stage = "release_start_clearance";
            throw std::runtime_error("private nominal release start clearance below 5 mm");
          }
        }
        manager_edge_fraction("panda_arm["+plan.planner_id+"]",verify_ompl_response_timing(*this).edge_fraction);
        if (!plan.path_constraints.orientation_constraints.empty()) {verify_orientation_manager(plan.planner_id);}
        apply_sparse_transfer_configuration(request.phase,plan);
        moveit::core::robotStateToRobotStateMsg(state, plan.start_state);
        plan.max_velocity_scaling_factor = request.velocity_scaling;
        plan.max_acceleration_scaling_factor = request.acceleration_scaling;
        response.planning_budget_s = std::min(plan.allowed_planning_time,
          std::chrono::duration<double>(deadline - Clock::now()).count() - 0.05);
        if (response.planning_budget_s <= 0) {
          response.failure_stage = "budget"; throw std::runtime_error("prediction planning budget exhausted");
        }
        plan.allowed_planning_time = response.planning_budget_s;
        response.failure_stage = "planning";
        planning_interface::MotionPlanResponse result;
        const auto nominal_deadline=Clock::now()+std::chrono::duration<double>(plan.allowed_planning_time);
        bool planned=pipeline_->generatePlan(scene,plan,result);
        if (!planned && nominal_timing_retry_enabled_) {
          const auto now=Clock::now();
          const double remaining=std::min(std::chrono::duration<double>(nominal_deadline-now).count(),
            std::chrono::duration<double>(deadline-now).count()-.05);
          const double retry=nominal_timing_retry_budget(true,request.source_phase,request.phase,
            plan.planner_id==sparse_transfer_planner,result.error_code,remaining);
          if (retry>0.) {
            auto retried_request=plan;retried_request.allowed_planning_time=retry;
            planning_interface::MotionPlanResponse retried;
            planned=pipeline_->generatePlan(scene,retried_request,retried);
            RCLCPP_INFO(get_logger(),R"(PANDA_NOMINAL_TIMING_RETRY {"first_timing_refused":true,"same_scene":true,"attempts":2,"retry_budget_s":%.9f,"retry_planned":%s})",
              retry,planned?"true":"false");
            result=std::move(retried);
          }
        }
        if (!planned || !result.trajectory) {
          response.error_code.val = result.error_code.val;
          if (nominal_timing_retry_enabled_) {response.error_code.source=result.error_code.source;}
          throw std::runtime_error("private OMPL planning failed");
        }
        trajectory = *result.trajectory;
        response.fraction = 1;
      }
      if (request.mode != Query::Request::IK) {
        if (!trajectory_audited) {
          validate_path(trajectory, start_hand, velocity_limited ? waypoints.front() : Eigen::Isometry3d::Identity());
        }
        if (low_attitude_transfer) {
          response.failure_stage = "path_validation";
          apply_shared_arm_timing(trajectory, request.phase);
          std::size_t samples = 0;
          visit_distinct_arm_samples(trajectory, [&]() {
            if (Clock::now() >= deadline) {
              response.failure_stage = "budget";
              throw std::runtime_error("prediction work budget exceeded");
            }
          }, [&](const moveit::core::RobotState & point) {
            if (++samples > private_path_validation_sample_limit) {
              response.failure_stage = transfer_path_capacity_stage;
              throw std::runtime_error(transfer_path_capacity_reason);
            }
            if (!point.satisfiesBounds() || scene->isStateColliding(point) || !path_constraints.satisfied(point)) {
              throw std::runtime_error("private path validation failed");
            }
          });
        }
        state = trajectory.getLastWayPoint();
        trajectory.getRobotTrajectoryMsg(response.trajectory);
      }
      if (request.measure_palm_goal_clearance) {
        response.failure_stage="goal_clearance";
        state.update();
        const double remaining=std::chrono::duration<double>(deadline-Clock::now()).count();
        if (remaining<=0.) {throw std::runtime_error("prediction wall budget exhausted before goal clearance");}
        CommandWorldClearance clearance(*scene,"panda_arm",std::min(6.,remaining),
          [](){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();},"panda_hand");
        clearance.observe(state);
        const auto & minimum=clearance.report();
        response.palm_goal_clearance_available=true;
        response.palm_goal_clearance_m=minimum.distance;
        response.palm_goal_clearance_scope="hand_link_and_attached_payload_world_endpoint_v1";
        response.palm_goal_clearance_robot_body=minimum.robot_body;
        response.palm_goal_clearance_world_object=minimum.world_object;
      }
      if (Clock::now() >= deadline) {
        response.failure_stage = "budget"; throw std::runtime_error("prediction wall budget exceeded");
      }
      moveit::core::robotStateToRobotStateMsg(state, response.solution);
      response.valid = true;
      response.error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
      response.reason = reachable ? "bounded pre-place IK validated; not executed" :
        low_attitude_transfer ? "low-attitude transfer timed and validated; not executed" :
        velocity_limited ? "velocity-limited descent prediction validated; not executed" :
        reverse_grasp_ik ? "private open-grasp IK margin validated; not executed" :
        "private scene prediction validated; not executed";
      response.failure_stage.clear();
    } catch (const PrePlaceSeedRefused & error) {
      response.valid=false; response.failure_stage="pre_place_seed"; response.reason=error.what();
    } catch (const std::exception & error) {response.valid = false; response.reason = error.what();}
    if (response.cartesian_diagnostics_available) {
      response.cartesian_validity_checks = validity_audit.validity_checks;
      response.cartesian_bound_rejections = validity_audit.bound_rejections;
      response.cartesian_collision_rejections = validity_audit.collision_rejections;
      response.first_collision_body_a = validity_audit.first_body_a;
      response.first_collision_body_b = validity_audit.first_body_b;
      response.collision_details_error = validity_audit.details_error;
      response.first_collision_joint_names = first_collision_names;
      response.first_collision_joint_positions = first_collision_positions;
    }
    if (response.ik_diagnostics_available) {
      response.ik_validity_checks = validity_audit.validity_checks;
      response.ik_bound_rejections = validity_audit.bound_rejections;
      response.ik_collision_rejections = validity_audit.collision_rejections;
      response.ik_first_collision_body_a = validity_audit.first_body_a;
      response.ik_first_collision_body_b = validity_audit.first_body_b;
      response.ik_collision_details_error = validity_audit.details_error;
      response.ik_first_collision_joint_names = first_collision_names;
      response.ik_first_collision_joint_positions = first_collision_positions;
    }
    response.wall_time_s = std::chrono::duration<double>(Clock::now() - began).count();
  }
  planning_scene_monitor::PlanningSceneMonitorPtr monitor_;
  rclcpp::CallbackGroup::SharedPtr snapshot_group_;
  rclcpp::Client<Snapshot>::SharedPtr snapshot_client_;
  planning_pipeline::PlanningPipelinePtr pipeline_;
  bool sparse_transfer_enabled_=false;
  bool nominal_timing_retry_enabled_=false;
  rclcpp::Service<Query>::SharedPtr service_;
  rclcpp::Service<Query>::SharedPtr outside_segment_service_;
  rclcpp::Service<Query>::SharedPtr descent_service_;
  rclcpp::Service<Query>::SharedPtr continuous_descent_service_;
  rclcpp::Service<Query>::SharedPtr calibrated_suffix_service_;
  rclcpp::Service<Query>::SharedPtr low_attitude_transfer_service_;
  rclcpp::Service<Query>::SharedPtr reachable_service_;
  rclcpp::Service<Query>::SharedPtr reverse_grasp_ik_service_;
  rclcpp::Service<srv::RetimeArmTrajectory>::SharedPtr retime_service_;
  rclcpp::Service<srv::RetimeArmTrajectory>::SharedPtr spline_service_;
  rclcpp::Service<srv::VerifyStationaryAlignment>::SharedPtr alignment_service_;
};
}  // namespace panda_manipulation_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<panda_manipulation_cpp::PayloadPredictionServer>();
  moveit::setNodeLoggerName(node->get_name());
  int code = 0;
  try {
    node->initialize();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  } catch (const std::exception & error) {RCLCPP_ERROR(node->get_logger(), "%s", error.what()); code = 1;}
  node->stop();
  node.reset();
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return code;
}
