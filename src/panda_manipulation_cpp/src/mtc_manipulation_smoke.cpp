#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometric_shapes/shapes.h>
#include <fcl/geometry/shape/sphere.h>
#include <moveit/collision_detection_fcl/collision_common.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/cost_terms.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/stages/generate_pose.h>
#include <moveit/task_constructor/stages/generate_place_pose.h>
#include "panda_manipulation_cpp/calibration_refresh.hpp"
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/task.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <shape_msgs/msg/plane.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <ros_gz_interfaces/msg/contacts.hpp>
#include "panda_manipulation_cpp/measured_start_state.hpp"
#include "panda_manipulation_cpp/mtc_execution_contract.hpp"
#include "panda_manipulation_cpp/execution_scene_readback.hpp"
#include "panda_manipulation_cpp/planned_open_approach.hpp"
#include "panda_manipulation_cpp/shared_payload_contact.hpp"
#include "panda_manipulation_cpp/contact_phase_generator.hpp"
#include "panda_manipulation_cpp/owned_controller_cancellation.hpp"
#include "panda_manipulation_cpp/controller_readiness.hpp"
#include "panda_manipulation_cpp/initial_joint_ingress.hpp"
#include "panda_manipulation_cpp/payload_calibration.hpp"
#include "panda_manipulation_cpp/postplan_hold.hpp"
#include "panda_manipulation_cpp/grasp_contact_surfaces.hpp"
#include "panda_manipulation_cpp/payload_settling.hpp"
#include "panda_manipulation_cpp/payload_settling_reset.hpp"
#include "panda_manipulation_cpp/measured_fk_sampling.hpp"
#include "panda_manipulation_cpp/computation_budget.hpp"
#include "panda_manipulation_cpp/numeric_pipeline_planner.hpp"
#include "panda_manipulation_cpp/node_owned_action_client.hpp"
#include "panda_manipulation_cpp/native_hand_cancel_probe.hpp"
#include "panda_manipulation_cpp/native_arm_cancel_probe.hpp"
#include "panda_manipulation_cpp/native_transfer_wall_fit.hpp"
#include "panda_manipulation_cpp/command_world_clearance.hpp"
#include "panda_manipulation_cpp/shared_grasp_candidates.hpp"
#include "panda_manipulation_cpp/native_lift_probe.hpp"
#include "panda_manipulation_cpp/recovery_open_hold.hpp"
#include "panda_manipulation_cpp/recovery_source_rpc.hpp"
#include "panda_manipulation_cpp/recovery_clock_alignment.hpp"
#include "panda_manipulation_cpp/shared_nominal_geometry.hpp"
#include "panda_manipulation_cpp/outside_branch_stage.hpp"
#include "panda_manipulation_cpp/controlled_target_snapshot.hpp"
#include "panda_manipulation_cpp/start_scene_admission.hpp"
#include "panda_manipulation_cpp/guarded_start_discovery.hpp"
#include "panda_manipulation_cpp/admission_fk.hpp"
#include "panda_manipulation_cpp/grasp_selection_bias.hpp"
#include "panda_manipulation_cpp/shared_arm_timing.hpp"
#include "panda_manipulation_cpp/native_bounded_hand_runtime.hpp"
#include "panda_manipulation_cpp/native_clock_ingress.hpp"
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
#include <cstdio>
#include <cstdlib>
#include <fstream>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace mtc = moveit::task_constructor;

namespace
{
const std::string arm = "panda_arm";
const std::string hand = "hand";
const std::string tool = "panda_hand";
const std::string payload = "target_cube";
const std::string support = "table";
const std::vector<std::string> fingers = {"panda_leftfinger", "panda_rightfinger"};
const std::vector<double> home = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785};
const std::vector<std::string> required_motions = {
  "open gripper", "move to pick", "approach object", "close gripper",
  "lift object", "move to place", "lower object", "release gripper",
  "retreat", "return home",
};

std::string quote(const std::string & value)
{
  std::ostringstream output;
  output << '"';
  for (const unsigned char character : value) {
    if (character == '\\' || character == '"') {
      output << '\\' << character;
    } else if (character < 0x20) {
      output << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(character)
             << std::dec;
    } else {
      output << character;
    }
  }
  output << '"';
  return output.str();
}

std::string string_array(const std::vector<std::string> & values)
{
  std::ostringstream output;
  output << '[';
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index > 0) {output << ',';}
    output << quote(values[index]);
  }
  output << ']';
  return output.str();
}

std::string number_array(const std::vector<double> & values)
{
  std::ostringstream output;
  output << std::fixed << std::setprecision(9) << '[';
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index > 0) {output << ',';}
    output << values[index];
  }
  output << ']';
  return output.str();
}

std::string uuid_json(const panda_manipulation_cpp::ControllerGoalUuid & uuid)
{
  std::ostringstream output;
  output << '[';
  for (std::size_t index = 0; index < uuid.size(); ++index) {
    if (index) {output << ',';}
    output << static_cast<unsigned int>(uuid[index]);
  }
  output << ']';
  return output.str();
}

std::string precise_number_array(const std::vector<double> & values)
{
  std::ostringstream output;
  output << std::setprecision(17) << '[';
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index) {output << ',';}
    output << values[index];
  }
  output << ']';
  return output.str();
}

std::string scene_yaml(const moveit_msgs::msg::PlanningScene & scene)
{
  std::ostringstream output;
  output << std::setprecision(17);
  moveit_msgs::msg::to_block_style_yaml(scene, output, 0);
  return output.str();
}

double receipt_clock()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string recovery_pose_json(const panda_manipulation_cpp::RecoveryPose & value)
{
  const auto & p = value.pose.position;
  const auto & q = value.pose.orientation;
  std::ostringstream text;
  text << std::setprecision(17) << "{\"frame_id\":" << quote(value.frame_id)
       << ",\"position\":{\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z
       << "},\"orientation\":{\"x\":" << q.x << ",\"y\":" << q.y << ",\"z\":" << q.z << ",\"w\":" << q.w << "}}";
  return text.str();
}

std::string recovery_sample_json(const panda_manipulation_cpp::RecoveryPoseSample & sample)
{
  std::ostringstream text;
  text << std::setprecision(17) << "{\"sequence\":" << sample.sequence << ",\"received_monotonic_s\":"
       << sample.received_monotonic_s << ",\"pose\":" << recovery_pose_json(sample.pose) << '}';
  return text.str();
}

std::string recovery_feedback_json(const panda_manipulation_cpp::RecoveryHandFeedback & value)
{
  std::ostringstream text;
  text << std::setprecision(17) << "{\"joint_names\":" << string_array(value.joint_names)
       << ",\"positions\":" << precise_number_array(value.positions) << ",\"velocities\":"
       << precise_number_array(value.velocities) << ",\"header_age_s\":" << value.header_age_s
       << ",\"receipt_age_s\":" << value.receipt_age_s << '}';
  return text.str();
}

std::string settling_contract_json(const std::string & policy = "shared_payload_settling_v1")
{
  std::ostringstream text;
  text << std::setprecision(17)
    << "{\"policy\":" << quote(policy) << ",\"minimum_hold_s\":1.0,\"maximum_wait_s\":2.0,\"stable_span_s\":0.3"
    << ",\"minimum_distinct_samples\":4,\"translation_reference_tolerance_m\":0.0005,\"rotation_reference_tolerance_rad\":"
    << panda_manipulation_cpp::payload_settling_rotation
    << ",\"maximum_receipt_age_s\":0.15,\"maximum_sample_gap_s\":0.15,\"maximum_observations\":128"
    << ",\"arm_position_tolerance_rad\":0.001,\"finger_position_tolerance_m\":0.0001";
  if (policy == panda_manipulation_cpp::payload_settling_reset_policy) {
    text << ",\"finite_motion_resets_window\":true,\"rejected_stable_history_retained\":true,\"malformed_input_fails_closed\":true";
  }
  text << '}';
  return text.str();
}

std::string settling_event_json(const panda_manipulation_cpp::PayloadSettlingWindow & window)
{
  const auto & rows = window.observations();
  std::ostringstream text;
  text << std::setprecision(17) << "{\"policy\":\"shared_payload_settling_v1\",\"contract\":" << settling_contract_json()
    << ",\"started_monotonic_s\":" << window.began() << ",\"completed_monotonic_s\":"
    << (rows.empty() ? window.began() : rows.back().observed_monotonic_s) << ",\"observations\":[";
  for (std::size_t i = 0; i < rows.size(); ++i) {
    if (i) {text << ',';}
    text << "{\"sample\":" << recovery_sample_json(rows[i].sample) << ",\"feedback\":" << recovery_feedback_json(rows[i].feedback)
      << ",\"observed_monotonic_s\":" << rows[i].observed_monotonic_s << '}';
  }
  text << "],\"accepted\":" << (window.accepted() ? "true" : "false")
    << ",\"action_commanded\":false,\"computation_budget_excluded\":false}";
  return text.str();
}

std::string settling_event_json(const panda_manipulation_cpp::PayloadSettlingResetWindow & window)
{
  const auto & rows = window.observations();
  std::ostringstream text;
  text << std::setprecision(17) << "{\"policy\":" << quote(panda_manipulation_cpp::payload_settling_reset_policy)
    << ",\"contract\":" << settling_contract_json(panda_manipulation_cpp::payload_settling_reset_policy)
    << ",\"started_monotonic_s\":" << window.began() << ",\"completed_monotonic_s\":"
    << (rows.empty() ? window.began() : rows.back().observation.observed_monotonic_s)
    << ",\"reset_count\":" << window.reset_count() << ",\"active_start\":";
  if (window.active_start()) {text << *window.active_start();} else {text << "null";}
  text << ",\"failed\":" << (window.failed() ? "true" : "false")
    << ",\"failure_reason\":" << quote(window.failure_reason()) << ",\"observations\":[";
  for (std::size_t i = 0; i < rows.size(); ++i) {
    if (i) {text << ',';}
    const auto & row = rows[i];
    text << "{\"sample\":" << recovery_sample_json(row.observation.sample)
      << ",\"feedback\":" << recovery_feedback_json(row.observation.feedback)
      << ",\"observed_monotonic_s\":" << row.observation.observed_monotonic_s
      << ",\"ready\":" << (row.ready ? "true" : "false")
      << ",\"reset_reason\":" << quote(row.reset_reason) << ",\"segment\":" << row.segment
      << ",\"accepted\":" << (row.accepted ? "true" : "false") << '}';
  }
  text << "],\"accepted\":" << (window.accepted() ? "true" : "false")
    << ",\"action_commanded\":false,\"computation_budget_excluded\":false}";
  return text.str();
}

std::string recovery_admission_json(const panda_manipulation_cpp::RecoveryAdmissionEvidence & value)
{
  const auto & open = value.open_result;
  std::ostringstream text;
  text << std::setprecision(17) << "{\"contract\":" << panda_manipulation_cpp::payload_recovery_admission_spec_json()
       << ",\"opened_monotonic_s\":" << value.opened_monotonic_s << ",\"admitted_monotonic_s\":"
       << value.admitted_monotonic_s << ",\"open_result\":{\"stage\":" << quote(open.stage)
       << ",\"action_status\":" << open.action_status << ",\"error_code\":" << open.error_code
       << ",\"success\":" << (open.success ? "true" : "false") << ",\"action_failure_promoted\":"
       << (open.action_failure_promoted ? "true" : "false") << ",\"measured_feedback\":"
       << recovery_feedback_json(open.measured_feedback) << "},\"hand_feedback\":"
       << recovery_feedback_json(value.hand_feedback) << ",\"reference_pose\":" << recovery_pose_json(value.reference_pose)
       << ",\"released_contacts\":{\"received_monotonic_s\":" << value.released_contacts.received_monotonic_s
       << ",\"left\":" << string_array(value.released_contacts.left) << ",\"right\":"
       << string_array(value.released_contacts.right) << "},\"samples\":[";
  for (std::size_t index = 0; index < value.samples.size(); ++index) {
    if (index) {text << ',';}
    text << recovery_sample_json(value.samples[index]);
  }
  text << "]}";
  return text.str();
}

template<class Number>
std::string optional_number_json(const std::optional<Number> & number)
{
  if (!number || !std::isfinite(static_cast<double>(*number))) {return "null";}
  std::ostringstream output;
  output << std::setprecision(17) << *number;
  return output.str();
}

std::string cancellation_json(const panda_manipulation_cpp::ControllerCancellation & report,
  const std::string & stage, const std::string & action, const std::string & reason)
{
  std::ostringstream output;
  output << "{\"policy\":" << quote(action == "/panda_hand_controller/follow_joint_trajectory" ?
    "shared_hand_cancel_v1" : "owned_controller_cancel_v1") << ",\"requested\":true,\"stage\":" << quote(stage)
         << ",\"action_name\":" << quote(action) << ",\"original_reason\":" << quote(reason)
         << ",\"goal_uuid\":" << uuid_json(report.goal_uuid)
         << ",\"ack_wait_s\":5.0,\"terminal_wait_s\":5.0,\"ack_return_code\":"
         << optional_number_json(report.ack_return_code) << ",\"ack_goal_uuids\":[";
  for (std::size_t index = 0; index < report.ack_goal_uuids.size(); ++index) {
    if (index) {output << ',';}
    output << uuid_json(report.ack_goal_uuids[index]);
  }
  output << "],\"acknowledged\":" << (report.acknowledged() ? "true" : "false")
         << ",\"terminal_goal_uuid\":" << (report.terminal_goal_uuid ? uuid_json(*report.terminal_goal_uuid) : "null")
         << ",\"terminal_status\":" << optional_number_json(report.terminal_status)
         << ",\"terminal_error_code\":" << optional_number_json(report.terminal_error_code)
         << ",\"ack_elapsed_s\":" << optional_number_json(report.ack_elapsed_s)
         << ",\"terminal_elapsed_s\":" << optional_number_json(report.terminal_elapsed_s)
         << ",\"transport_errors\":" << string_array(report.transport_errors)
         << ",\"errors\":" << string_array(report.errors())
         << ",\"verified\":" << (report.verified() ? "true" : "false")
         << ",\"physical_stop_verified\":false}";
  return output.str();
}

void require(bool condition, const std::string & reason)
{
  if (!condition) {throw std::runtime_error(reason);}
}

// Keep scene modifications as well as motion leaves for payload-state auditing.
void collect_segments(const mtc::SolutionBase & solution,
  std::vector<const mtc::SubTrajectory *> & segments)
{
  if (const auto * sequence = dynamic_cast<const mtc::SolutionSequence *>(&solution)) {
    for (const auto * child : sequence->solutions()) {collect_segments(*child, segments);}
  } else if (const auto * wrapped = dynamic_cast<const mtc::WrappedSolution *>(&solution)) {
    collect_segments(*wrapped->wrapped(), segments);
  } else if (const auto * segment = dynamic_cast<const mtc::SubTrajectory *>(&solution)) {
    if ((segment->trajectory() && segment->trajectory()->getWayPointCount() > 0) ||
      dynamic_cast<const mtc::stages::ModifyPlanningScene *>(segment->creator()))
    {
      segments.push_back(segment);
    }
  } else {
    throw std::runtime_error("unsupported MTC solution type");
  }
}

bool allowed(const planning_scene::PlanningScene & scene,
  const std::string & first, const std::string & second)
{
  collision_detection::AllowedCollision::Type type;
  return scene.getAllowedCollisionMatrix().getEntry(first, second, type) &&
    type == collision_detection::AllowedCollision::ALWAYS;
}
}  // namespace

class MtcManipulationSmoke : public rclcpp::Node
{
public:
  explicit MtcManipulationSmoke(const rclcpp::NodeOptions & options,
    panda_manipulation_cpp::NativeClockReenrollment & clock_reenrollment)
  : Node("mtc_manipulation_smoke", options), clock_reenrollment_(clock_reenrollment)
  {
    rclcpp::QoS qos(1);
    qos.transient_local().reliable();
    publisher_ = create_publisher<std_msgs::msg::String>("/mtc_plan_result", qos);
    if (!has_parameter("start_state_source")) {
      declare_parameter("start_state_source", "fixed_joint_positions");
    }
    if (!has_parameter("joint_state_wait_timeout_s")) {
      declare_parameter("joint_state_wait_timeout_s", 10.0);
    }
    if (!has_parameter("joint_state_max_age_s")) {
      declare_parameter("joint_state_max_age_s", 0.5);
    }
    if (!has_parameter("execute_task")) {declare_parameter("execute_task", false);}
    if (!has_parameter("grasp_candidate_policy")) {declare_parameter("grasp_candidate_policy", "legacy");}
    if (!has_parameter("gripper_command_policy")) {declare_parameter("gripper_command_policy", "legacy");}
    if (!has_parameter("gripper_execution_policy")) {declare_parameter("gripper_execution_policy", "legacy");}
    if (!has_parameter("hand_release_waveform")) {declare_parameter("hand_release_waveform", "linear");}
    if (!has_parameter("native_hand_cancel_probe")) {declare_parameter("native_hand_cancel_probe", false);}
    if (!has_parameter("native_arm_cancel_probe")) {declare_parameter("native_arm_cancel_probe", false);}
    if (!has_parameter("command_clearance_policy")) {declare_parameter("command_clearance_policy","none");}
    if (!has_parameter("verify_execution_scene")) {declare_parameter("verify_execution_scene", false);}
    if (!has_parameter("payload_contact_policy")) {declare_parameter("payload_contact_policy", "legacy");}
    if (!has_parameter("native_lift_probe_policy")) {declare_parameter("native_lift_probe_policy", "none");}
    if (!has_parameter("native_recovery_policy")) {declare_parameter("native_recovery_policy", "none");}
    if (!has_parameter("native_source_fault_profile")) {declare_parameter("native_source_fault_profile", "none");}
    if (!has_parameter("task_geometry_policy")) {declare_parameter("task_geometry_policy", "legacy");}
    if (!has_parameter("start_scene_admission_policy")) {declare_parameter("start_scene_admission_policy", "none");}
    if (!has_parameter("verify_workcell_fk")) {declare_parameter("verify_workcell_fk", false);}
    if (!has_parameter("native_center_stock_pinch")) {declare_parameter("native_center_stock_pinch",false);}
    if (!has_parameter("stock_support_vertex_z")) {declare_parameter("stock_support_vertex_z",0.);}
    if (!has_parameter("stock_palm_support_z")) {declare_parameter("stock_palm_support_z",0.);}
    native_clear_palm_=get_parameter("stock_palm_support_z").as_double()!=0.;
    if (!has_parameter("native_release_midpoints")) {declare_parameter("native_release_midpoints",false);}
    native_release_midpoints_=get_parameter("native_release_midpoints").as_bool();
    if (!has_parameter("stock_pitch_compensation")) {declare_parameter("stock_pitch_compensation",false);}
    stock_pitch_=get_parameter("stock_pitch_compensation").as_bool();
    if (!has_parameter("native_postplan_hold")) {declare_parameter("native_postplan_hold",false);}
    postplan_hold_=get_parameter("native_postplan_hold").as_bool();
    if (!has_parameter("fixed_pad_scene")) {declare_parameter("fixed_pad_scene","");}
    fixed_pad_scene_=get_parameter("fixed_pad_scene").as_string();
    if (!has_parameter("qualified_pad_source")) {declare_parameter("qualified_pad_source",false);}
    require(fixed_pad_scene_.empty() || (postplan_hold_ && (fixed_pad_scene_=="fixed.nominal.01" ||
        get_parameter("qualified_pad_source").as_bool())),
      "native pad task requires the registered fixed or qualification input and postplan hold");
    require(!postplan_hold_ || stock_pitch_,"postplan hold requires registered stock pitch");
    require(!stock_pitch_ || native_release_midpoints_,"stock pitch requires release midpoint admission");
    require(!native_release_midpoints_ || native_clear_palm_,"release midpoints require screened stock geometry");
    native_centered_=get_parameter("native_center_stock_pinch").as_bool();
    if (!has_parameter("grasp_selection_policy")) {declare_parameter("grasp_selection_policy", "none");}
    if (!has_parameter("arm_timing_policy")) {declare_parameter("arm_timing_policy","none");}
    if (!has_parameter("native_payload_calibration_policy")) {declare_parameter("native_payload_calibration_policy", "none");}
    if (!has_parameter("native_calibration_refresh_policy")) {declare_parameter("native_calibration_refresh_policy", "none");}
    if (!has_parameter("payload_settling_policy")) {declare_parameter("payload_settling_policy", "none");}
    if (!has_parameter("computation_budget_policy")) {declare_parameter("computation_budget_policy", "none");}
    if (!has_parameter("numeric_limits_policy")) {declare_parameter("numeric_limits_policy", "none");}
    if (!has_parameter("native_transfer_wall_fit_profile")) {declare_parameter("native_transfer_wall_fit_profile", "none");}
    if (!has_parameter("computation_budget_fault_profile")) {declare_parameter("computation_budget_fault_profile", "none");}
    if (!has_parameter("grasp_selection_tilted_cost")) {declare_parameter("grasp_selection_tilted_cost",1000.0);}
    for (const auto * key : {"admission_description_sha256", "admission_semantic_sha256", "admission_world_sha256"}) {
      if (!has_parameter(key)) {declare_parameter(key, "");}
    }
    if (!has_parameter("controlled_target_snapshot_json")) {declare_parameter("controlled_target_snapshot_json", "");}
    if (!has_parameter("controlled_target_xyz")) {declare_parameter("controlled_target_xyz", std::vector<double>{});}
    if (!has_parameter("shared_nominal_geometry_values"))
    {declare_parameter("shared_nominal_geometry_values", std::vector<double>{});}
    if (!has_parameter("target_pose_source")) {declare_parameter("target_pose_source", "static_scene");}
    execute_task_ = get_parameter("execute_task").as_bool();
    target_pose_source_ = get_parameter("target_pose_source").as_string();
    native_lift_probe_policy_ = get_parameter("native_lift_probe_policy").as_string();
    native_recovery_policy_ = get_parameter("native_recovery_policy").as_string();
    native_source_fault_profile_ = get_parameter("native_source_fault_profile").as_string();
    task_geometry_policy_ = get_parameter("task_geometry_policy").as_string();
    controlled_target_snapshot_ = get_parameter("controlled_target_snapshot_json").as_string();
    controlled_target_xyz_ = get_parameter("controlled_target_xyz").as_double_array();
    if (native_recovery_policy_ != "none") {
      recovery_checkpoint_publisher_ = create_publisher<std_msgs::msg::String>("/native_recovery_checkpoint", qos);
      recovery_ack_subscription_ = create_subscription<std_msgs::msg::String>(
        "/native_recovery_stationarity", qos, [this](std_msgs::msg::String::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(recovery_mutex_);
          if (panda_manipulation_cpp::native_recovery_acknowledged(message->data, recovery_opened_at_)) {
            recovery_acknowledged_ = true;
          }
        });
    }
    if (native_lift_probe_policy_ != "none") {
      progress_publisher_ = create_publisher<std_msgs::msg::String>("/pick_demo_state", qos);
      physical_pose_subscription_ = create_subscription<geometry_msgs::msg::Pose>(
        "/gazebo/target_pose", rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::Pose::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(recovery_mutex_);
          try {
            const double receipt = receipt_clock();
            const panda_manipulation_cpp::RecoveryPose observed{"world", *message};
            panda_manipulation_cpp::recovery_pose(observed);
            require(!latest_physical_pose_ || receipt > latest_physical_pose_->received_monotonic_s,
              "native physical pose receipt reversed");
            require(physical_pose_sequence_ < std::numeric_limits<std::uint64_t>::max(), "physical pose sequence overflow");
            latest_physical_pose_ = panda_manipulation_cpp::RecoveryPoseSample{++physical_pose_sequence_, receipt, observed};
            // Keep fresh probe receipts separate from the bounded settled-admission window.
            if (recovery_measurements_.sample_count() == 0 ||
              receipt - recovery_measurements_.latest_pose().received_monotonic_s >= .03)
            {recovery_measurements_.observe_pose(observed, receipt);}
          }
          catch (const std::exception & error) {if (recovery_observation_error_.empty()) {recovery_observation_error_ = error.what();}}
        });
      physical_contact_subscription_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
        "/gazebo/target_cube/contacts", rclcpp::SensorDataQoS(),
        [this](ros_gz_interfaces::msg::Contacts::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(recovery_mutex_);
          try {
            std::set<std::string> left, right;
            for (const auto & contact : message->contacts) {
              if (!fixed_pad_scene_.empty()) {
                const auto side = panda_manipulation_cpp::grasp_contact_side(
                  contact.collision1.name, contact.collision2.name, true);
                const auto names = panda_manipulation_cpp::grasp_contact_surfaces(true);
                if (side==0) {left.emplace(names[0]);}
                else if (side==1) {right.emplace(names[1]);}
                continue;
              }
              for (const auto * collision : {&contact.collision1, &contact.collision2}) {
                require(!collision->name.empty(), "physical contact identity missing");
                if (collision->name.find("panda_leftfinger") != std::string::npos) {left.insert(collision->name);}
                if (collision->name.find("panda_rightfinger") != std::string::npos) {right.insert(collision->name);}
              }
            }
            const double receipt=receipt_clock();
            recovery_measurements_.observe_contacts({left.begin(), left.end()}, {right.begin(), right.end()},receipt);
            if (postplan_hold_) {
              bool l=false,r=false,foreign=false;
              std::vector<std::string> pairs;
              for (const auto & c:message->contacts) {
                const auto & a=c.collision1.name;const auto & b=c.collision2.name;
                const auto side=panda_manipulation_cpp::grasp_contact_side(a,b,!fixed_pad_scene_.empty());
                l|=side==0; r|=side==1; foreign|=side<0;
                if (a==panda_manipulation_cpp::target_contact_surface || b==panda_manipulation_cpp::target_contact_surface)
                {pairs.push_back(a+"|"+b);}
              }
              hold_contact_pairs_=std::move(pairs);
              hold_contact_received_=receipt;hold_left_=l;hold_right_=r;hold_foreign_=foreign;
              hold_loss_witness_.observe(message->contacts,receipt,message->header.stamp.sec,
                message->header.stamp.nanosec,l,r,foreign);
              if (!l || !r || foreign) {
                last_hold_contact_loss_=receipt;
              }
            }
          } catch (const std::exception & error) {if (recovery_observation_error_.empty()) {recovery_observation_error_ = error.what();}}
        });
    }
    if (target_pose_source_ == "detected_object_pose") {
      pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/detected_object_pose", rclcpp::QoS(10),
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          latest_pose_ = message;
          pose_received_at_ = std::chrono::steady_clock::now();
        });
    }
    start_state_source_ = get_parameter("start_state_source").as_string();
    if (start_state_source_ == "joint_states") {
      joint_subscription_ = make_joint_subscription(joint_ingress_.lease());
    }
    if (execute_task_ && native_centered_ && stock_pitch_ && !fixed_pad_scene_.empty() &&
      !controlled_target_snapshot_.empty() && target_pose_source_ == "detected_object_pose" &&
      start_state_source_ == "joint_states" && get_parameter("use_sim_time").as_bool() &&
      get_parameter("scene_profile").as_string() == "gazebo_world" &&
      get_parameter("start_scene_admission_policy").as_string() == "shared_start_scene_admission_v1")
    {
      clock_ingress_ = std::make_unique<panda_manipulation_cpp::NativeClockIngress>(*this);
    }
  }

  bool clock_restart_requested() const {return clock_restart_requested_;}

  void report_clock_restart_expired()
  {
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
    finish_clock_probe("guard_rejected", "original vision deadline expired before node replacement");
#else
    publish(false,"original vision deadline expired before node replacement");
#endif
  }

  bool run()
  {
    const auto started = std::chrono::steady_clock::now();
    try {
      require(!clock_reenrollment_.replacement_started() ||
        panda_manipulation_cpp::native_clock_steady_ns() < clock_reenrollment_.deadline_ns(),
        "original vision deadline expired during node replacement");
      planner_id_ = get_parameter("planner_id").as_string();
      require(start_state_source_ == "fixed_joint_positions" ||
        start_state_source_ == "joint_states", "unsupported start state source");
      const auto admission_policy = get_parameter("start_scene_admission_policy").as_string();
      require(admission_policy == "none" || admission_policy == "shared_start_scene_admission_v1",
        "unsupported initial admission policy");
      if (admission_policy != "none") {
        // Register the endpoint before controller settling; measured startup still owns the send.
        require(!initial_scene_admission_client_, "initial scene client already registered");
        if (!fixed_pad_scene_.empty()) {
          initial_scene_readiness_client_ = create_client<std_srvs::srv::Trigger>(
            panda_manipulation_cpp::native_start_readiness_service);
        }
        initial_scene_admission_client_ = create_client<std_srvs::srv::Trigger>(initial_scene_readiness_client_ ?
          panda_manipulation_cpp::native_start_authority_service : "/shared_start_scene_admission");
        stamp_initial_admission_rpc("registered");
      }
      scene_profile_ = get_parameter("scene_profile").as_string();
      grasp_candidate_policy_ = get_parameter("grasp_candidate_policy").as_string();
      gripper_command_policy_ = get_parameter("gripper_command_policy").as_string();
      gripper_execution_policy_ = get_parameter("gripper_execution_policy").as_string();
      native_hand_cancel_probe_ = get_parameter("native_hand_cancel_probe").as_bool();
      native_arm_cancel_probe_=get_parameter("native_arm_cancel_probe").as_bool();
      command_clearance_policy_=get_parameter("command_clearance_policy").as_string();
      verify_execution_scene_ = get_parameter("verify_execution_scene").as_bool();
      payload_contact_policy_ = get_parameter("payload_contact_policy").as_string();
      require(native_lift_probe_policy_ == "none" || native_lift_probe_policy_ == "native_measured_lift_probe_v1",
        "unsupported native measured lift probe policy");
      require(native_lift_probe_policy_ == "none" || (execute_task_ && payload_contact_policy_ == "shared_payload_contacts_v1"),
        "native physical probe requires guarded shared payload execution");
      require(native_recovery_policy_ == "none" || native_recovery_policy_ == "native_failed_lift_recovery_v1",
        "unsupported native recovery policy");
      require(native_recovery_policy_ == "none" || native_lift_probe_policy_ == "native_measured_lift_probe_v1",
        "native recovery requires the measured lift probe");
      require(task_geometry_policy_ == "legacy" || task_geometry_policy_ == panda_manipulation_cpp::nominal_geometry_policy,
        "unsupported nominal task geometry policy");
      grasp_selection_policy_=get_parameter("grasp_selection_policy").as_string();
      arm_timing_policy_=get_parameter("arm_timing_policy").as_string();
      computation_budget_policy_=get_parameter("computation_budget_policy").as_string();
      numeric_limits_policy_=get_parameter("numeric_limits_policy").as_string();
      require(numeric_limits_policy_=="none" || numeric_limits_policy_==panda_manipulation_cpp::numeric_limits_policy,
        "unsupported numeric planning limits policy");
      native_transfer_wall_fit_profile_=get_parameter("native_transfer_wall_fit_profile").as_string();
      require(native_transfer_wall_fit_profile_=="none" ||
        (native_transfer_wall_fit_profile_==panda_manipulation_cpp::native_transfer_wall_fit_profile &&
        scene_profile_=="gazebo_world" && get_parameter("use_sim_time").as_bool() &&
        !fixed_pad_scene_.empty() && native_centered_ && arm_timing_policy_=="shared_arm_timing_v1" &&
        numeric_limits_policy_==panda_manipulation_cpp::numeric_limits_policy),
        "transfer wall fit requires the registered paced native simulation");
      computation_budget_fault_profile_=get_parameter("computation_budget_fault_profile").as_string();
      require(computation_budget_policy_=="none" || computation_budget_policy_==panda_manipulation_cpp::computation_budget_policy,
        "unsupported shared computation budget policy");
      if (computation_budget_policy_!="none") {
        require(arm_timing_policy_=="shared_arm_timing_v1" &&
          get_parameter("start_scene_admission_policy").as_string()!="none" &&
          get_parameter("task_timeout_s").as_double()==40., "computation budget requires guarded shared execution and unchanged 40 s planning cap");
        computation_budget_=std::make_unique<panda_manipulation_cpp::ComputationBudget>();
      }
      require(numeric_limits_policy_=="none" || (computation_budget_ &&
        native_recovery_policy_=="native_failed_lift_recovery_v1"), "numeric limits require shared allowance and measured recovery");
      require(computation_budget_fault_profile_=="none" ||
        (computation_budget_fault_profile_=="pre_command_delay_41s_v1" && computation_budget_!=nullptr),
        "pre-command delay fault requires shared computation budget");
      if (computation_budget_fault_profile_!="none") {
        computation_budget_checkpoint_=create_publisher<std_msgs::msg::String>("/computation_budget_checkpoint",
          rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
      }
      native_payload_calibration_policy_ = get_parameter("native_payload_calibration_policy").as_string();
      require(native_payload_calibration_policy_ == "none" ||
        native_payload_calibration_policy_ == panda_manipulation_cpp::native_calibration_policy ||
        native_payload_calibration_policy_ == panda_manipulation_cpp::native_pose_calibration_policy,
        "unsupported native payload calibration policy");
      require(native_payload_calibration_policy_ == "none" || (execute_task_ &&
        !controlled_target_snapshot_.empty() && task_geometry_policy_ == "shared_nominal_geometry_v1" &&
        payload_contact_policy_ == "shared_payload_contacts_v1" && arm_timing_policy_ == "shared_arm_timing_v1" &&
        native_lift_probe_policy_ == "native_measured_lift_probe_v1" && native_source_fault_profile_ == "none"),
        "native calibration requires guarded shared simulation execution without source fault injection");
      payload_settling_policy_ = get_parameter("payload_settling_policy").as_string();
      native_calibration_refresh_policy_ = get_parameter("native_calibration_refresh_policy").as_string();
      require(native_calibration_refresh_policy_ == "none" ||
        native_calibration_refresh_policy_ == panda_manipulation_cpp::calibration_refresh_policy,
        "unsupported calibration refresh policy");
      require(native_calibration_refresh_policy_ == "none" ||
        (native_payload_calibration_policy_ == panda_manipulation_cpp::native_pose_calibration_policy &&
        payload_settling_policy_ == panda_manipulation_cpp::payload_settling_reset_policy &&
        computation_budget_ != nullptr && !native_hand_cancel_probe_ && !native_arm_cancel_probe_ &&
        numeric_limits_policy_ == panda_manipulation_cpp::numeric_limits_policy &&
        command_clearance_policy_ == panda_manipulation_cpp::command_clearance_policy &&
        native_source_fault_profile_ == "none" &&
        computation_budget_fault_profile_ == "none"),
        "calibration refresh requires guarded full pose reset/budget without cancellation probes");
      require(payload_settling_policy_ == "none" || payload_settling_policy_ == panda_manipulation_cpp::payload_settling_policy ||
        payload_settling_policy_ == panda_manipulation_cpp::payload_settling_reset_policy,
        "unsupported payload settling policy");
      require(payload_settling_policy_ == "none" || (computation_budget_policy_ != "none" &&
        native_payload_calibration_policy_ == panda_manipulation_cpp::native_pose_calibration_policy),
        "payload settling requires full pose calibration and shared computation budget");
      require(arm_timing_policy_=="none" || arm_timing_policy_==panda_manipulation_cpp::arm_timing_policy,
        "unsupported shared arm timing policy");
      require(arm_timing_policy_=="none" || (execute_task_ && !controlled_target_snapshot_.empty() &&
        payload_contact_policy_=="shared_payload_contacts_v1" && get_parameter("start_scene_admission_policy").as_string()!="none"),
        "shared arm timing requires guarded controlled shared execution");
      panda_manipulation_cpp::validate_grasp_bias_policy(grasp_selection_policy_,get_parameter("grasp_selection_tilted_cost").as_double());
      require(grasp_selection_policy_=="none" || (execute_task_ && grasp_candidate_policy_=="shared_palm_v1" &&
        !controlled_target_snapshot_.empty() && get_parameter("start_scene_admission_policy").as_string()!="none"),
        "grasp selection bias requires guarded controlled shared execution");
      if (task_geometry_policy_ != "legacy") {
        panda_manipulation_cpp::validate_nominal_geometry(get_parameter("shared_nominal_geometry_values").as_double_array());
        require(native_lift_probe_policy_ == "native_measured_lift_probe_v1" &&
          grasp_candidate_policy_ == "shared_palm_v1" && payload_contact_policy_ == "shared_payload_contacts_v1",
          "shared nominal geometry requires measured probe and guarded shared candidates");
      }
      if (!controlled_target_snapshot_.empty()) {
        panda_manipulation_cpp::validate_controlled_target(controlled_target_snapshot_, controlled_target_xyz_);
        require(task_geometry_policy_ != "legacy" && target_pose_source_ == "detected_object_pose" &&
          scene_profile_ == "gazebo_world", "controlled snapshot requires explicit guarded nominal geometry");
      } else {require(controlled_target_xyz_.empty(), "controlled target values have no source snapshot");}
      panda_manipulation_cpp::source_fault_reason(native_source_fault_profile_);
      require(native_source_fault_profile_ == "none" || panda_manipulation_cpp::source_fault_identity_supported(),
        "native source fault capture requires the verified Fast DDS 8.4.3 identity backend");
      require(native_source_fault_profile_ == "none" || (scene_profile_ == "gazebo_world" &&
        native_recovery_policy_ == "native_failed_lift_recovery_v1" && execute_task_ && verify_execution_scene_),
        "native source fault requires guarded simulation recovery");
      require(payload_contact_policy_ == "legacy" || payload_contact_policy_ == "shared_payload_contacts_v1",
        "unsupported payload contact policy");
      require(payload_contact_policy_ == "legacy" || (verify_execution_scene_ &&
        grasp_candidate_policy_ == "shared_palm_v1" && gripper_command_policy_ == "shared_hand_goals_v1" &&
        shared_hand_execution_active() && !native_hand_cancel_probe_),
        "shared payload contacts require guarded physical shared execution");
      require(!verify_execution_scene_ || execute_task_, "scene readback guard requires controller execution");
      require(!native_hand_cancel_probe_ || gripper_execution_policy_ == "shared_hand_execution_v1",
        "native hand cancellation probe requires shared physical hand execution");
      require(!native_arm_cancel_probe_ || (!native_hand_cancel_probe_ && computation_budget_ &&
        numeric_limits_policy_!="none" && arm_timing_policy_!="none" && verify_execution_scene_ &&
        native_source_fault_profile_=="none" && computation_budget_fault_profile_=="none"),
        "native arm probe requires guarded numeric/budget execution without other faults");
      require(command_clearance_policy_=="none" || (command_clearance_policy_==panda_manipulation_cpp::command_clearance_policy &&
        execute_task_ && computation_budget_ && verify_execution_scene_ && arm_timing_policy_!="none"),
        "command clearance requires guarded shared actual execution with original budget");
      require(gripper_execution_policy_ == "legacy" || shared_hand_execution_active(),
        "unsupported gripper execution policy");
      if (shared_hand_execution_active()) {
        require(gripper_command_policy_ == "shared_hand_goals_v1" && execute_task_ &&
          start_state_source_ == "joint_states" && get_parameter("joint_state_max_age_s").as_double() == 0.5,
          "shared hand execution requires shared goals and fresh physical measured-state execution");
      }
      const auto release_waveform=get_parameter("hand_release_waveform").as_string();
      require(fixed_pad_scene_.empty() || (execute_task_ && verify_execution_scene_ && native_centered_ &&
        get_parameter("verify_workcell_fk").as_bool() && !controlled_target_snapshot_.empty() &&
        get_parameter("use_sim_time").as_bool() && !native_arm_cancel_probe_ &&
        gripper_execution_policy_==panda_manipulation_cpp::bounded_hand_policy && release_waveform=="quintic_release_v1"),
        "native pad diagnostic requires the unchanged guarded simulation task");
      require(release_waveform=="linear" || (release_waveform=="quintic_release_v1" &&
        gripper_execution_policy_==panda_manipulation_cpp::bounded_hand_policy), "unsupported hand release waveform");
      if (gripper_execution_policy_ == panda_manipulation_cpp::bounded_hand_policy) {
        require(scene_profile_ == "gazebo_world" && get_parameter("use_sim_time").as_bool() &&
          payload_contact_policy_ == "shared_payload_contacts_v1" && computation_budget_ &&
          numeric_limits_policy_ != "none" && (!native_arm_cancel_probe_ || release_waveform=="quintic_release_v1") &&
          native_source_fault_profile_ == "none" &&
          computation_budget_fault_profile_ == "none", "bounded hand requires guarded simulation-only execution");
        bounded_hand_ = std::make_unique<panda_manipulation_cpp::NativeBoundedHandRuntime>(
          *this,release_waveform!="linear");
      }
      require(gripper_command_policy_ == "legacy" || gripper_command_policy_ == "shared_hand_goals_v1",
        "unsupported gripper command policy");
      if (gripper_command_policy_ == "shared_hand_goals_v1") {
        require(grasp_candidate_policy_ == "shared_palm_v1", "shared hand goals require shared palm candidates");
        panda_manipulation_cpp::validate_shared_hand_goals(
          get_parameter("shared_hand_goal_positions").as_double_array());
      }
      require(grasp_candidate_policy_ == "legacy" || grasp_candidate_policy_ == "shared_palm_v1",
        "unsupported grasp candidate policy");
      if (grasp_candidate_policy_ == "shared_palm_v1") {
        require(scene_profile_ == "gazebo_world", "shared palm candidates require Gazebo geometry");
        shared_grasp_ids_ = get_parameter("shared_grasp_ids").as_string_array();
        shared_grasp_values_ = get_parameter("shared_grasp_pose_values").as_double_array();
        shared_grasp_poses_ = panda_manipulation_cpp::shared_grasp_candidates(
          shared_grasp_ids_, shared_grasp_values_);
      }
      require(target_pose_source_ == "static_scene" || target_pose_source_ == "detected_object_pose",
        "unsupported target pose source");
      require(!execute_task_ || (start_state_source_ == "joint_states" &&
          target_pose_source_ == "detected_object_pose" && scene_profile_ == "gazebo_world" &&
          get_parameter("use_sim_time").as_bool()),
        "MTC execution requires simulated time, measured joints, detected center, and Gazebo geometry");
      if (scene_profile_ == "gazebo_world") {
        model_input_sha256_ = get_parameter("collision_model_input_sha256").as_string();
        require(model_input_sha256_.size() == 64 && std::all_of(
            model_input_sha256_.begin(), model_input_sha256_.end(), [](char value) {
              return (value >= '0' && value <= '9') || (value >= 'a' && value <= 'f');
            }), "effective collision model input fingerprint is missing");
      }
      require(scene_profile_ == "baseline" || scene_profile_ == "gazebo_world",
        "manipulation requires the baseline or imported Gazebo scene profile");
      const double hold = get_parameter("hold_after_result_s").as_double();
      require(std::isfinite(hold) && hold >= 0.0, "invalid hold time");
      mtc::Task task;
      task.setName(execute_task_ ? "panda_mtc_simulation_controller_adapter" : "panda_mtc_manipulation_plan_only");
      task.loadRobotModel(shared_from_this());
      const double timeout = get_parameter("task_timeout_s").as_double();
      require(std::isfinite(timeout) && timeout > 0.0 && timeout <= 120.0,
        "invalid bounded task timeout");
      task.setTimeout(timeout);
      task.setProperty("group", arm);
      task.setProperty("eef", hand);
      task.setProperty("ik_frame", tool);
      auto scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
      configure_scene(*scene);
      if (stock_pitch_) {
        wait_for_active_controllers(panda_manipulation_cpp::ControllerGate::preplan);
        if (initial_scene_admission_client_) {stamp_initial_admission_rpc("preplan_controller_gate_passed");}
      }
      if (target_pose_source_ == "detected_object_pose") {consume_detected_center(*scene);}
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
      require(clock_ingress_ && controlled_live_guard_verified_ && clock_reenrollment_.accepted_now_ns() > 0,
        "native clock recovery probe requires the exact guarded startup profile");
      return finish_clock_probe("guard_accepted", "");
#else
      if (native_centered_) {
        require(get_parameter("verify_workcell_fk").as_bool() && controlled_live_guard_verified_ &&
          task_geometry_policy_=="shared_nominal_geometry_v1" && grasp_candidate_policy_=="shared_palm_v1" &&
          payload_contact_policy_=="shared_payload_contacts_v1" && grasp_selection_policy_=="none" &&
          native_payload_calibration_policy_==panda_manipulation_cpp::native_pose_calibration_policy &&
          computation_budget_ && verify_execution_scene_, "outside MTC requires full controlled physical task");
      }
      require(!get_parameter("verify_workcell_fk").as_bool() || (admission_policy!="none" && start_state_source_=="joint_states"),
        "workcell FK requires measured shared admission");
      if (admission_policy != "none") {
        require(!controlled_target_snapshot_.empty() && execute_task_, "initial admission requires controlled RGB-D execution");
        // Await the existing measured-state readiness gate before requesting shared authority.
        const bool allow_reenrollment = !fixed_pad_scene_.empty() && native_centered_ && stock_pitch_ &&
          scene_profile_ == "gazebo_world" && get_parameter("use_sim_time").as_bool() &&
          start_state_source_ == "joint_states";
        wait_for_measured_start(nullptr, allow_reenrollment);
        stamp_initial_admission_rpc("measured_ready");
        auto & client = initial_scene_admission_client_;
        require(client && initial_admission_request_attempts_ == 0, "missing or consumed initial scene client");
        const auto discovery_start = std::chrono::steady_clock::now();
        const auto discovery_deadline = discovery_start + panda_manipulation_cpp::native_start_discovery_budget;
        stamp_initial_admission_rpc("discovery_start", discovery_start);
        const bool ready = initial_scene_readiness_client_ ? wait_for_guarded_initial_discovery(discovery_deadline) :
          client->wait_for_service(panda_manipulation_cpp::native_start_discovery_budget);
        if (!ready || (initial_scene_readiness_client_ && std::chrono::steady_clock::now() >= discovery_deadline)) {
          stamp_initial_admission_rpc("discovery_unavailable");
          throw std::runtime_error(initial_scene_readiness_client_ ?
            "guarded initial admission not ready before the discovery deadline" :
            "initial admission service unavailable");
        }
        stamp_initial_admission_rpc("discovery_ready");
        ++initial_admission_request_attempts_;
        stamp_initial_admission_rpc("send_enter");
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        const auto sent_return = std::chrono::steady_clock::now();
        const auto response_deadline = sent_return + std::chrono::milliseconds(2100);
        stamp_initial_admission_rpc("send_return", sent_return);
        if (future.wait_until(response_deadline) != std::future_status::ready) {
          stamp_initial_admission_rpc("response_timeout");
          initial_admission_pending_removed_ = client->remove_pending_request(future);
          throw std::runtime_error("initial admission response timed out");
        }
        stamp_initial_admission_rpc("future_ready");
        const auto response = future.get();
        require(response != nullptr, "initial admission returned no response");
        initial_admission_response_seen_ = true;
        initial_admission_response_success_ = response->success;
        initial_admission_payload_bytes_ = response->message.size();
        stamp_initial_admission_rpc("response_observed");
        start_scene_admission_json_ = response->message;
        require(response->success, "initial admission rejected: " + response->message);
      }
      auto & initial = scene->getCurrentStateNonConst();
      const auto * arm_group = task.getRobotModel()->getJointModelGroup(arm);
      require(arm_group != nullptr, "Panda arm group is missing");
      const auto * hand_group = task.getRobotModel()->getJointModelGroup(hand);
      std::map<std::string, double> open_values;
      require(hand_group && hand_group->getVariableDefaultPositions("open", open_values),
        "named gripper open state is missing");
      gripper_open_position_ = open_values.at("panda_finger_joint1");
      require(std::isfinite(gripper_open_position_) && gripper_open_position_ > 0.024 &&
        std::abs(open_values.at("panda_finger_joint2") - gripper_open_position_) < 1e-8,
        "named gripper open state is not symmetric");
      if (gripper_command_policy_ == "shared_hand_goals_v1") {gripper_open_position_ = 0.035;}
      initial.setToDefaultValues();
      initial.setJointGroupPositions(arm_group, home);
      initial.setVariablePosition("panda_finger_joint1", 0.024);
      initial.setVariablePosition("panda_finger_joint2", 0.024);
      initial.update();
      initial_joint_names_ = panda_manipulation_cpp::panda_start_joint_names();
      if (start_state_source_ == "joint_states") {
        const auto measured = wait_for_measured_start();
        measured_joint_positions_ = measured.positions;
        if (admission_policy != "none") {
          const auto admission_ros_ns = now().nanoseconds();
          const auto admission_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          start_scene_admission_clock_json_ = "{\"ros_now_ns\":" + std::to_string(admission_ros_ns) +
            ",\"steady_now_ns\":" + std::to_string(admission_steady_ns) + "}";
          panda_manipulation_cpp::validate_start_scene_admission(start_scene_admission_json_, measured.positions,
            get_parameter("admission_description_sha256").as_string(), get_parameter("admission_semantic_sha256").as_string(),
            get_parameter("admission_world_sha256").as_string(), admission_ros_ns,
            static_cast<double>(admission_steady_ns) / 1e9);
          if (get_parameter("verify_workcell_fk").as_bool()) {
            const auto e=panda_manipulation_cpp::check_admission_fk(start_scene_admission_json_,get_parameter("robot_description").as_string());
            std::ostringstream report;
            report.precision(17);report<<"{\"position_error_m\":"<<e[0]<<",\"angle_error_rad\":"<<e[1]<<"}";
            endpoint_fk_json_=report.str();
          }
          start_scene_admission_verified_ = true;
          if (computation_budget_) {computation_budget_->start();}
          if (computation_budget_fault_profile_!="none") {
            execution_stage_="pre_command_budget_delay";
            std_msgs::msg::String checkpoint;
            checkpoint.data="{\"profile\":"+quote(computation_budget_fault_profile_)+
              ",\"stage\":\"admitted_before_first_work\",\"budget\":"+computation_budget_json()+"}";
            computation_budget_checkpoint_->publish(checkpoint);
            std::this_thread::sleep_for(std::chrono::seconds(41));
            computation_budget_->check();
            throw std::runtime_error("declared computation fault failed to exhaust its allowance");
          }
        }
        auto bounded = measured.positions;
        for (std::size_t index = 0; index < bounded.size(); ++index) {
          const auto & limits = task.getRobotModel()->getVariableBounds(initial_joint_names_[index]);
          require(limits.position_bounded_, "measured joint has no bounded position model");
          bounded[index] = panda_manipulation_cpp::bounded_measured_position(
            measured.positions[index], limits.min_position_, limits.max_position_);
          maximum_bounds_adjustment_ = std::max(maximum_bounds_adjustment_,
            std::abs(bounded[index] - measured.positions[index]));
        }
        initial.setVariablePositions(initial_joint_names_, bounded);
        initial.update();
        for (std::size_t index = 0; index < bounded.size(); ++index) {
          const double adjustment = std::abs(initial.getVariablePosition(initial_joint_names_[index]) -
            measured.positions[index]);
          require(adjustment <= (index < 7 ? 1e-6 : 0.001),
            "measured start changed beyond numeric or mimic consistency limit");
        }
        initial_joint_velocities_ = measured.velocities;
        initial_header_age_s_ = measured.header_age_s;
        measured_start_verified_ = true;
      }
      for (const auto & name : initial_joint_names_) {
        initial_joint_positions_.push_back(initial.getVariablePosition(name));
      }
      require(initial.satisfiesBounds(), "initial state violates joint bounds");
      collision_detection::CollisionRequest initial_request;
      initial_request.contacts = true;
      initial_request.max_contacts = 20;
      collision_detection::CollisionResult initial_collisions;
      scene->checkCollision(initial_request, initial_collisions, initial);
      std::ostringstream initial_reason;
      initial_reason << "initial state collision";
      for (const auto & contact : initial_collisions.contacts) {
        initial_reason << ": " << contact.first.first << " - " << contact.first.second;
      }
      require(!initial_collisions.collision, initial_reason.str());
      task.add(std::make_unique<mtc::stages::FixedState>(
          start_state_source_ == "joint_states" ? "measured start snapshot" : "fixed start", scene));
      configure_task(task);
      if (computation_budget_) {task.setTimeout(computation_budget_->admit("initial_task_search"));}
      task.init();
      const auto outcome = task.plan(1);
      if (computation_budget_) {computation_budget_->check();}
      solution_count_ = task.numSolutions();
      planning_elapsed_s_ = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();
      if (!outcome || solution_count_ == 0) {
        std::ostringstream failure;
        task.explainFailure(failure);
        throw std::runtime_error(failure.str());
      }
      audit(*task.solutions().front(), initial);
      task.introspection().publishSolution(*task.solutions().front());
      if (execute_task_) {execute_solution(*task.solutions().front(), *scene);}
      if (bounded_hand_) {bounded_hand_->finish(*computation_budget_, !controller_stop_unconfirmed_);}
      publish(true, execute_task_ ? "MTC stages executed through MoveIt arm and physical dual-finger controllers; independent physics validation required" :
        "complete MTC manipulation task planned and audited; execution disabled");
      std::this_thread::sleep_for(std::chrono::duration<double>(hold));
      return true;
#endif
    } catch (const panda_manipulation_cpp::NativeClockReenrollmentRequested &) {
      clock_restart_requested_ = true;
      RCLCPP_WARN(get_logger(), "PANDA_NATIVE_CLOCK_REENROLL_REQUEST_V1 %s", clock_reenrollment_.receipt().c_str());
      return false;
    } catch (const std::exception & error) {
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
      return finish_clock_probe("guard_rejected", error.what());
#else
      const bool arm_stop = native_arm_cancel_probe_ &&
        std::string(error.what())==panda_manipulation_cpp::native_arm_cancel_reason &&
        cancellation_acknowledged_ && cancellation_terminal_confirmed_ && !controller_stop_unconfirmed_ &&
        execution_stage_=="move to pick" && executed_stage_names_==std::vector<std::string>{"open gripper"};
      bool hand_stop_evidenced = !bounded_hand_;
      if (arm_stop && bounded_hand_) {
        try {
          bounded_hand_->retain_for_arm_stop();
          hand_stop_evidenced=true;
        } catch (const std::exception & evidence_error) {
          RCLCPP_ERROR(get_logger(),"arm stop hand evidence: %s",evidence_error.what());
        }
      }
      computation_budget_fault_handled_=(computation_budget_fault_profile_=="pre_command_delay_41s_v1" &&
        computation_budget_ && computation_budget_->exhausted() && !computation_budget_->paused() &&
        controller_client_history_.empty() && !controller_stop_unconfirmed_ && execution_stage_=="pre_command_budget_delay");
      publish(false, error.what());
      if (has_parameter("hold_after_result_s")) {
        const auto hold = get_parameter("hold_after_result_s");
        if (hold.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
          std::isfinite(hold.as_double()) && hold.as_double() >= 0. && hold.as_double() <= 10.)
        {std::this_thread::sleep_for(std::chrono::duration<double>(hold.as_double()));}
      }
      // An expected handled fault is a clean process exit, never task success.
      return computation_budget_fault_handled_ || (native_source_failure_handled_ && !controller_stop_unconfirmed_ &&
        native_recovery_attempt_ == 0 && payload_contact_phase_ == "ATTACHED_LIFT" &&
        execution_stage_ == "gripper_recovery_open" &&
        std::string(error.what()) == panda_manipulation_cpp::source_fault_reason(native_source_fault_profile_)) ||
        (native_rollback_verified_ && !controller_stop_unconfirmed_ &&
        (std::string(error.what()) == "native measured lift below 0.015 m; rollback verified; reapproach not implemented" ||
        std::string(error.what()) == "native recovery attempt exhausted after a second failed measured probe")) ||
        panda_manipulation_cpp::native_hand_cancel_probe_handled(native_hand_cancel_probe_,
        error.what(), cancellation_acknowledged_, cancellation_terminal_confirmed_, controller_stop_unconfirmed_) ||
        (arm_stop && hand_stop_evidenced);
#endif
    }
  }

private:
  bool before_startup_dispatch() const
  {
    return !execution_performed_ && controller_client_history_.empty() &&
      executed_stage_names_.empty() && initial_admission_request_attempts_ == 0;
  }

#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
  bool finish_clock_probe(const char * status, const std::string & error)
  {
    std::ostringstream out;
    out << "{\"schema\":\"panda_native_clock_recovery_diagnostic_v1\",\"status\":" << quote(status)
        << ",\"error\":" << quote(error)
        << ",\"clock_reenrollment\":" << clock_reenrollment_.receipt()
        << ",\"controlled_guard_verified\":" << (controlled_live_guard_verified_ ? "true" : "false")
        << ",\"initial_detection_rejection\":"
        << (initial_detection_rejection_.empty() ? "null" : initial_detection_rejection_)
        << ",\"controller_commands\":" << controller_client_history_.size()
        << ",\"scene_admission_requests\":" << initial_admission_request_attempts_
        << ",\"execution_performed\":" << (execution_performed_ ? "true" : "false")
        << ",\"formal_slots\":0,\"qualification_slots\":0}";
    RCLCPP_INFO(get_logger(), "PANDA_NATIVE_CLOCK_RECOVERY_V1 %s", out.str().c_str());
    return before_startup_dispatch();
  }
#endif

  bool shared_hand_execution_active() const
  {
    return gripper_execution_policy_ == "shared_hand_execution_v1" ||
      gripper_execution_policy_ == panda_manipulation_cpp::bounded_hand_policy;
  }

  void consume_detected_center(planning_scene::PlanningScene & scene)
  {
    const auto deadline = clock_ingress_ ?
      std::chrono::steady_clock::time_point(std::chrono::nanoseconds(
        clock_reenrollment_.open_vision_window(panda_manipulation_cpp::native_clock_steady_ns()))) :
      std::chrono::steady_clock::now() + std::chrono::seconds(15);
    std::string rejection = "/detected_object_pose unavailable";
    geometry_msgs::msg::PoseStamped::ConstSharedPtr rejected_pose;
    std::int64_t rejected_now_ns = 0;
    double rejected_receipt_age_s = 0.0;
    const char * rejected_check = nullptr;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (latest_pose_) {
          const double receipt_age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - pose_received_at_).count();
          const auto checked_steady_ns = panda_manipulation_cpp::native_clock_steady_ns();
          const auto checked_at = now();
          const auto & header_stamp = latest_pose_->header.stamp;
          const auto pose_stamp_ns = static_cast<std::int64_t>(header_stamp.sec) * 1000000000 + header_stamp.nanosec;
          if (clock_ingress_ && checked_steady_ns >= clock_reenrollment_.deadline_ns()) {break;}
          if (clock_ingress_ && checked_at.nanoseconds() == 0 && receipt_age <= 0.5 &&
            latest_pose_->header.frame_id == "panda_link0" && header_stamp.sec >= 0 &&
            header_stamp.nanosec < 1000000000 && pose_stamp_ns > 0 &&
            clock_ingress_->try_reenroll(*this, clock_reenrollment_, before_startup_dispatch()))
          {
            throw panda_manipulation_cpp::NativeClockReenrollmentRequested{};
          }
          try {
            require(receipt_age <= 0.5, "detected center receipt is stale");
            panda_manipulation_cpp::validate_detected_center(*latest_pose_, checked_at.seconds());
            auto p = latest_pose_->pose.position;
            if (!controlled_target_snapshot_.empty()) {
              const Eigen::Vector3d live(p.x,p.y,p.z), frozen(controlled_target_xyz_[0],controlled_target_xyz_[1],controlled_target_xyz_[2]);
              require((live-frozen).norm()<=.005, "controlled snapshot live guard exceeds existing 5 mm bound");
              p.x=controlled_target_xyz_[0]; p.y=controlled_target_xyz_[1]; p.z=controlled_target_xyz_[2];
            }
            moveit_msgs::msg::CollisionObject object;
            scene.getCollisionObjectMsg(object, payload);
            require(!object.primitives.empty(), "detected target shape is missing");
            object.header.frame_id = "panda_link0";
            object.operation = moveit_msgs::msg::CollisionObject::ADD;
            object.pose.position = p;
            object.pose.orientation = geometry_msgs::msg::Quaternion();
            object.pose.orientation.w = 1.0;
            require(scene.processCollisionObjectMsg(object), "detected target update failed");
            initial_payload_position_ = scene.getFrameTransform(payload).translation();
            target_position_input_ = {p.x, p.y, p.z};
            detected_center_age_s_ = now().seconds() -
              rclcpp::Time(latest_pose_->header.stamp).seconds();
            detected_center_verified_ = controlled_target_snapshot_.empty();
            if (clock_ingress_) {
              require(get_clock()->ros_time_is_active() &&
                clock_reenrollment_.record_validated_pose(checked_steady_ns, checked_at.nanoseconds(), pose_stamp_ns),
                "native clock recovery lacks a fresh pose under the original simulated-time deadline");
            }
            controlled_live_guard_verified_ = !controlled_target_snapshot_.empty();
            return;
          } catch (const std::exception & error) {
            rejection = error.what();
            rejected_pose = latest_pose_;
            rejected_now_ns = checked_at.nanoseconds();
            rejected_receipt_age_s = receipt_age;
            rejected_check = !(receipt_age <= 0.5) ? "receipt_stale" :
              panda_manipulation_cpp::detected_center_rejection(*latest_pose_, checked_at.seconds());
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (rejected_pose) {
      // Serialize the sample actually rejected, not a newer callback received at timeout.
      const auto & p = rejected_pose->pose.position;
      const auto & q = rejected_pose->pose.orientation;
      std::ostringstream witness;
      witness << std::setprecision(17) << "{\"policy\":\"native_detected_center_rejection_v1\",\"check\":"
              << quote(rejected_check ? rejected_check : "frozen_target_or_scene")
              << ",\"frame_id\":" << quote(rejected_pose->header.frame_id)
              << ",\"header_sec\":" << rejected_pose->header.stamp.sec
              << ",\"header_nanosec\":" << rejected_pose->header.stamp.nanosec
              << ",\"receiver_now_ns\":" << rejected_now_ns
              << ",\"receipt_age_s\":" << rejected_receipt_age_s;
      const auto append_array = [&witness](const char * key, const std::vector<double> & values) {
          witness << ",\"" << key << "\":[";
          for (std::size_t i = 0; i < values.size(); ++i) {
            if (i) {witness << ',';}
            if (std::isfinite(values[i])) {witness << values[i];} else {witness << "null";}
          }
          witness << ']';
        };
      append_array("position", {p.x, p.y, p.z});
      append_array("quaternion", {q.x, q.y, q.z, q.w});
      witness << '}';
      initial_detection_rejection_ = witness.str();
    }
    throw std::runtime_error("detected center rejected: " + rejection);
  }

  void verify_controller_scene(const planning_scene::PlanningScene & scene, const std::string & checkpoint)
  {
    if (!verify_execution_scene_) {return;}
    require(total_scene_readback_count_ < 64, "execution scene readback limit exceeded");
    ++total_scene_readback_count_;
    ++scene_readback_count_;
    const auto started = std::chrono::steady_clock::now();
    moveit_msgs::msg::PlanningScene expected;
    scene.getPlanningSceneMsg(expected);
    expected = panda_manipulation_cpp::execution_scene_scope(std::move(expected));
    std::optional<moveit_msgs::msg::PlanningScene> observed;
    std::vector<std::string> errors;
    auto client = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    const auto deadline = started + std::chrono::seconds(2);
    if (!client->wait_for_service(std::chrono::seconds(2))) {
      errors.push_back("scene readback service unavailable");
    } else {
      auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
      request->components.components = moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS |
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
        moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
      auto future = client->async_send_request(request);
      if (future.wait_until(deadline) != std::future_status::ready) {
        client->remove_pending_request(future);
        errors.push_back("scene readback timed out");
      } else {
        observed = panda_manipulation_cpp::execution_scene_scope(future.get()->scene);
        errors = panda_manipulation_cpp::execution_scene_errors(expected, *observed);
      }
    }
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (elapsed > 2.05) {errors.push_back("scene readback exceeded wall budget");}
    if (payload_contact_policy_ == "shared_payload_contacts_v1") {
      for (const auto * snapshot : {&expected, observed ? &*observed : nullptr}) {
        if (!snapshot) {continue;}
        const auto phase_errors = panda_manipulation_cpp::payload_phase_errors(*snapshot, payload_contact_phase_);
        errors.insert(errors.end(), phase_errors.begin(), phase_errors.end());
      }
    }
    std::ostringstream event;
    event << std::setprecision(17) << "{\"event\":\"execution_scene_readback\",\"stage\":" << quote(execution_stage_)
          << ",\"checkpoint\":" << quote(checkpoint) << ",\"sequence\":" << scene_readback_count_
          << ",\"payload_contact_phase\":" << quote(payload_contact_phase_)
          << ",\"elapsed_s\":" << elapsed << ",\"expected_yaml\":" << quote(scene_yaml(expected))
          << ",\"observed_yaml\":" << (observed ? quote(scene_yaml(*observed)) : "null")
          << ",\"errors\":" << string_array(errors) << ",\"match\":" << (errors.empty() ? "true" : "false") << '}';
    execution_events_.push_back(event.str());
    require(errors.empty(), "execution scene readback failed at " + execution_stage_ + ": " +
      (errors.empty() ? "unknown" : errors.front()));
  }

  void apply_controller_scene(const planning_scene::PlanningScene & scene)
  {
    auto client = create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    require(client->wait_for_service(std::chrono::seconds(5)), "planning scene apply service unavailable");
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    scene.getPlanningSceneMsg(request->scene);
    request->scene = panda_manipulation_cpp::controller_scene_diff(
      std::move(request->scene), controller_payload_attached_);
    auto future = client->async_send_request(request);
    require(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready && future.get()->success,
      "controller planning scene update failed");
    controller_payload_attached_ = scene.getCurrentState().hasAttachedBody(payload);
    if (payload_contact_policy_ == "shared_payload_contacts_v1") {
      payload_contact_phase_ = panda_manipulation_cpp::payload_phase_after(execution_stage_, payload_contact_phase_);
    }
    execution_events_.push_back("{\"event\":\"scene_applied\",\"stage\":" + quote(execution_stage_) +
      ",\"payload_attached\":" + (controller_payload_attached_ ? "true" : "false") + "}");
    verify_controller_scene(scene, "after_apply");
    RCLCPP_INFO(get_logger(), "MTC scene ownership: payload_attached=%s",
      controller_payload_attached_ ? "true" : "false");
  }

  template<class Action, class Client, class Handle, class Future>
  [[noreturn]] void cancel_controller_and_fail(const Client & client, const Handle & handle,
    Future future, const std::string & action_name, const std::string & reason, bool probe = false)
  {
    controller_stop_unconfirmed_ = true;
    if (native_arm_cancel_probe_ && execution_stage_=="move to pick") {arm_cancel_requested_s_=receipt_clock();}
    const auto observation = panda_manipulation_cpp::observe_owned_controller_cancellation(
      client, handle, future, [](const typename Action::Result & result) {
        if constexpr (std::is_same_v<Action, moveit_msgs::action::ExecuteTrajectory>) {
          return result.error_code.val;
        } else {return result.error_code;}
      });
    cancellation_acknowledged_ = observation.acknowledged();
    cancellation_terminal_confirmed_ = observation.terminal_confirmed();
    controller_stop_unconfirmed_ = !observation.verified();
    controller_cancellations_.push_back(cancellation_json(observation, execution_stage_, action_name, reason));
    if (native_arm_cancel_probe_ && execution_stage_=="move to pick") {arm_cancel_completed_s_=receipt_clock();}
    if (probe) {
      const std::string kind=std::is_same_v<Action,moveit_msgs::action::ExecuteTrajectory> ? "arm_controller_result" : "hand_controller_result";
      execution_events_.push_back("{\"event\":"+quote(kind)+",\"stage\":" + quote(execution_stage_) +
        ",\"action_status\":" + optional_number_json(observation.terminal_status) +
        ",\"error_code\":" + optional_number_json(observation.terminal_error_code) +
        ",\"success\":false,\"action_failure_promoted\":false}");
    }
    throw std::runtime_error(reason);
  }

  template<class Future>
  std::string wait_for_cancel_probe_motion(Future future, const std::vector<double> & start)
  {
    const auto started = std::chrono::steady_clock::now();
    std::string rejection = "motion trigger feedback unavailable";
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() <= 2.0) {
      if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        return "open gripper: cancellation probe goal completed before measured motion";
      }
      {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        if (latest_joints_) {
          try {
            const auto sample = panda_manipulation_cpp::validate_hand_cancel_motion(*latest_joints_, now().seconds(),
              std::chrono::duration<double>(std::chrono::steady_clock::now() - joint_received_at_).count(), start,
              std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
            std::ostringstream event;
            event << std::setprecision(17) << "{\"start_fingers\":" << precise_number_array(sample.start_fingers)
                  << ",\"positions\":" << precise_number_array(sample.positions)
                  << ",\"velocities\":" << precise_number_array(sample.velocities)
                  << ",\"displacement_m\":" << precise_number_array(sample.displacement_m)
                  << ",\"header_age_s\":" << sample.header_age_s << ",\"receipt_age_s\":" << sample.receipt_age_s
                  << ",\"elapsed_s\":" << sample.elapsed_s << '}';
            native_cancel_probe_observation_ = event.str();
            return "open gripper: development hand cancellation probe";
          } catch (const std::exception & error) {rejection = error.what();}
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return "open gripper: cancellation motion trigger timed out: " + rejection;
  }

  template<class Action>
  void send_controller_goal(const std::string & action_name,const typename Action::Goal & goal,double timeout_s,
    const panda_manipulation_cpp::NativeBoundedHandRuntime::Prepared * prepared = nullptr,
    const std::function<void()> & first_open_checks = {})
  {
    if (computation_budget_ && !first_open_checks) {computation_budget_->pause_controller(action_name);}
    try {send_controller_goal_impl<Action>(action_name,goal,timeout_s,prepared,first_open_checks);}
    catch (...) {
      if (computation_budget_ && computation_budget_->paused()) {
        computation_budget_->resume_controller(action_name,false);
      }
      throw;
    }
    if (computation_budget_) {computation_budget_->resume_controller(action_name,true);computation_budget_->check();}
  }

  template<class Future>
  std::string wait_for_arm_cancel_motion(Future future)
  {
    const double started=receipt_clock();std::string rejection="arm feedback unavailable";
    while (receipt_clock()-started<2.) {
      if (future.wait_for(std::chrono::seconds(0))==std::future_status::ready) {return "arm probe goal completed before measured trigger";}
      {
      std::lock_guard<std::mutex> lock(joint_mutex_);
      if (latest_joints_) {
        try {
          const auto sample=panda_manipulation_cpp::validate_arm_cancel_motion(*latest_joints_,now().seconds(),
            std::chrono::duration<double>(std::chrono::steady_clock::now()-joint_received_at_).count(),
            arm_probe_start_positions_,arm_probe_start_stamp_,receipt_clock()-started);
          std::ostringstream out;out << std::setprecision(17) << "{\"positions\":" << precise_number_array(sample.positions)
            << ",\"velocities\":" << precise_number_array(sample.velocities) << ",\"displacement_rad\":" << precise_number_array(sample.displacement)
            << ",\"stamp_ns\":" << sample.stamp_ns << ",\"header_age_s\":" << sample.header_age_s
            << ",\"receipt_age_s\":" << sample.receipt_age_s << ",\"elapsed_s\":" << sample.elapsed_s << '}';
          native_arm_trigger_json_=out.str();return panda_manipulation_cpp::native_arm_cancel_reason;
        } catch (const std::exception & error) {rejection=error.what();}
      }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return "arm cancellation motion trigger not observed: "+rejection;
  }

  template<class Action>
  void send_controller_goal_impl(const std::string & action_name, const typename Action::Goal & goal,
    double timeout_s, const panda_manipulation_cpp::NativeBoundedHandRuntime::Prepared * prepared,
    const std::function<void()> & first_open_checks)
  {
    require(!controller_stop_unconfirmed_, "controller stop unconfirmed; operator restart required");
    typename rclcpp_action::Client<Action>::SharedPtr client;
    std::size_t before = 0, after = 0;
    std::string slot;
    if constexpr (std::is_same_v<Action, moveit_msgs::action::ExecuteTrajectory>) {
      before = arm_action_client_.creations();
      client = arm_action_client_.get(shared_from_this(), action_name);
      after = arm_action_client_.creations(); slot = "arm";
    } else {
      static_assert(std::is_same_v<Action, control_msgs::action::FollowJointTrajectory>);
      before = hand_action_client_.creations();
      client = hand_action_client_.get(shared_from_this(), action_name);
      after = hand_action_client_.creations(); slot = "hand";
    }
    require(controller_client_history_.size() < 128, "node-owned action client dispatch history exceeded budget");
    const auto require_action_server = [&] {
        require(client->wait_for_action_server(std::chrono::seconds(5)), "controller action unavailable: " + action_name);
      };
    if (first_open_checks) {
      if constexpr (std::is_same_v<Action, control_msgs::action::FollowJointTrajectory>) {
        require(bounded_hand_ && prepared && computation_budget_ && execution_stage_=="open gripper" &&
          !execution_performed_, "first-open alignment requires an unsent initial bounded hand goal");
        require_action_server();
        bounded_hand_->await_first_open_clock_alignment(*prepared,goal,*computation_budget_);
        // Keep the existing measured start and matched scene guard adjacent to the command ledger.
        first_open_checks();
        computation_budget_->pause_controller(action_name);
      } else {
        throw std::logic_error("first-open alignment is not available to arm actions");
      }
    }
    const std::string client_event = "{\"event\":\"action_client_lifetime\",\"stage\":" + quote(execution_stage_) +
      ",\"policy\":\"node_owned_action_clients_v1\",\"slot\":" + quote(slot) +
      ",\"action_name\":" + quote(action_name) + ",\"creation_count\":" + std::to_string(after) +
      ",\"dispatch_sequence\":" + std::to_string(controller_client_history_.size()+1) +
      ",\"reused\":" + (before == after ? "true" : "false") + "}";
    controller_client_history_.push_back(client_event);
    execution_events_.push_back(client_event);
    if (!first_open_checks) {require_action_server();}
    auto late = std::make_shared<std::atomic<bool>>(false);
    auto late_cancel_claimed = std::make_shared<std::atomic<bool>>(false);
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [client, late, late_cancel_claimed](auto handle) {
        if (handle && late->load() && !late_cancel_claimed->exchange(true)) {
          // Best-effort late cleanup is not verified cancellation evidence.
          try {client->async_cancel_goal(handle);} catch (const std::exception &) {}
        }
      };
    if (native_arm_cancel_probe_ && execution_stage_=="move to pick") {arm_goal_sent_s_=receipt_clock();}
    if constexpr (std::is_same_v<Action,moveit_msgs::action::ExecuteTrajectory>) {
      if (command_clearance_policy_!="none") {
        require(!command_clearance_records_.empty() && command_clearance_records_.back().stage==execution_stage_ &&
          !command_clearance_records_.back().commanded,"actual arm command has no unique signed clearance audit");
        command_clearance_records_.back().commanded=true;
      }
    }
    if (bounded_hand_) {
      if constexpr (std::is_same_v<Action, control_msgs::action::FollowJointTrajectory>) {
        require(prepared != nullptr, "bounded hand command lacks its measured preparation");
        bounded_hand_->before_hand_send(*prepared, goal);
      } else {
        bounded_hand_->check_live();
      }
    }
    auto accepted = client->async_send_goal(goal, options);
    if (accepted.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      controller_stop_unconfirmed_ = true;
      late->store(true);
      if (accepted.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        if (const auto handle = accepted.get(); handle && !late_cancel_claimed->exchange(true)) {
          try {client->async_cancel_goal(handle);} catch (const std::exception &) {}
        }
      }
      execution_events_.push_back("{\"event\":\"goal_acceptance_timeout\",\"stage\":" + quote(execution_stage_) +
        ",\"action_name\":" + quote(action_name) + ",\"stop_unconfirmed\":true}");
      throw std::runtime_error("controller goal acceptance timed out: " + action_name);
    }
    const auto handle = accepted.get();
    require(handle != nullptr, "controller rejected goal: " + action_name);
    execution_performed_ = true;
    controller_stop_unconfirmed_ = true;
    auto future = client->async_get_result(handle);
    if constexpr (std::is_same_v<Action, control_msgs::action::FollowJointTrajectory>) {
      if (bounded_hand_) {
        try {bounded_hand_->accepted_hand(handle->get_goal_id());} catch (const std::exception & error) {
          cancel_controller_and_fail<Action>(client, handle, future, action_name, error.what());
        }
      }
    }
    if constexpr (std::is_same_v<Action,moveit_msgs::action::ExecuteTrajectory>) {
      if (native_arm_cancel_probe_ && execution_stage_=="move to pick") {
        arm_goal_accepted_s_=receipt_clock();
        const auto reason=wait_for_arm_cancel_motion(future);
        cancel_controller_and_fail<Action>(client,handle,future,action_name,reason,true);
      }
    }
    if constexpr (std::is_same_v<Action, control_msgs::action::FollowJointTrajectory>) {
      if (native_hand_cancel_probe_ && execution_stage_ == "open gripper") {
        const auto reason = wait_for_cancel_probe_motion(future, goal.trajectory.points.front().positions);
        cancel_controller_and_fail<Action>(client, handle, future, action_name, reason, true);
      }
    }
    const auto result_deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    if (bounded_hand_) {
      while (std::chrono::steady_clock::now() < result_deadline &&
        future.wait_for(std::chrono::milliseconds(20)) != std::future_status::ready)
      {
        try {bounded_hand_->check_live();} catch (const std::exception & error) {
          cancel_controller_and_fail<Action>(client, handle, future, action_name, error.what());
        }
      }
    }
    if (future.wait_until(result_deadline) != std::future_status::ready) {
      const std::string reason = "controller result timed out: " + action_name;
      cancel_controller_and_fail<Action>(client, handle, future, action_name, reason);
    }
    const auto result = future.get();
    require(result.result != nullptr && result.goal_id == handle->get_goal_id(),
      "controller result missing or belongs to another goal: " + action_name);
    execution_action_status_ = static_cast<int>(result.code);
    if constexpr (std::is_same_v<Action, moveit_msgs::action::ExecuteTrajectory>) {
      execution_error_code_ = result.result->error_code.val;
      if (native_lift_probe_policy_ != "none") {
        execution_events_.push_back("{\"event\":\"arm_controller_result\",\"stage\":" + quote(execution_stage_) +
          ",\"action_status\":" + std::to_string(execution_action_status_) +
          ",\"error_code\":" + std::to_string(execution_error_code_) + "}");
      }
      require(result.code == rclcpp_action::ResultCode::SUCCEEDED && execution_error_code_ == 1,
        "arm execution failed: status=" + std::to_string(execution_action_status_) +
        ", code=" + std::to_string(execution_error_code_));
    } else {
      execution_error_code_ = result.result->error_code;
      if (shared_hand_execution_active()) {
        execution_events_.push_back("{\"event\":\"hand_controller_result\",\"stage\":" + quote(execution_stage_) +
          ",\"action_status\":" + std::to_string(execution_action_status_) +
          ",\"error_code\":" + std::to_string(execution_error_code_) +
          (bounded_hand_ ? ",\"goal_uuid_hex\":" +
          quote(panda_manipulation_cpp::NativeBoundedHandRuntime::goal_uuid_hex(result.goal_id)) : "") + "}");
      }
      require(result.code == rclcpp_action::ResultCode::SUCCEEDED && execution_error_code_ == 0,
        "hand execution failed: status=" + std::to_string(execution_action_status_) +
        ", code=" + std::to_string(execution_error_code_) + ", " + result.result->error_string);
    }
    controller_stop_unconfirmed_ = false;
    if (bounded_hand_) {bounded_hand_->check_live();}
  }

  panda_manipulation_cpp::RecoveryPoseSample physical_sample()
  {
    std::lock_guard<std::mutex> lock(recovery_mutex_);
    require(recovery_observation_error_.empty(), "native physical observation: " + recovery_observation_error_);
    require(latest_physical_pose_.has_value(), "native physical pose missing");
    return *latest_physical_pose_;
  }

  panda_manipulation_cpp::RecoveryHandFeedback recovery_feedback(double maximum_alignment_wait = .15,
    sensor_msgs::msg::JointState::ConstSharedPtr * original = nullptr, double * original_received = nullptr,
    bool settling_observation = false)
  {
    sensor_msgs::msg::JointState::ConstSharedPtr message;
    double received;
    {
      std::lock_guard<std::mutex> lock(joint_mutex_);
      require(latest_joints_ != nullptr, "native recovery joint feedback missing");
      message = latest_joints_;
      received = std::chrono::duration<double>(joint_received_at_.time_since_epoch()).count();
    }
    const auto ros_clock = [this]() {return now().seconds();};
    const auto wall_clock = []() {return receipt_clock();};
    const auto sleep = []() {std::this_thread::sleep_for(std::chrono::milliseconds(2));};
    const auto aligned = settling_observation ?
      panda_manipulation_cpp::align_settling_observation_clock(*message, received,
        maximum_alignment_wait, ros_clock, wall_clock, sleep) :
      panda_manipulation_cpp::align_recovery_clock(*message, received,
        maximum_alignment_wait, ros_clock, wall_clock, sleep);
    if (aligned.wait_wall_s > .001) {
      require(native_clock_waits_.size() < 128, "native recovery clock diagnostic bound exceeded");
      std::ostringstream event;
      event << std::setprecision(17) << "{\"stamp_s\":" << aligned.stamp_s
        << ",\"initial_ros_s\":" << aligned.initial_ros_s << ",\"accepted_ros_s\":" << aligned.accepted_ros_s
        << ",\"received_wall_s\":" << aligned.received_wall_s << ",\"accepted_wall_s\":" << aligned.accepted_wall_s
        << ",\"wait_wall_s\":" << aligned.wait_wall_s << ",\"message_modified\":false}";
      native_clock_waits_.push_back(event.str());
    }
    const double age = aligned.accepted_wall_s - received;
    const auto measured = settling_observation ?
      panda_manipulation_cpp::validate_settling_observation_state(*message, aligned.accepted_ros_s, .15) :
      panda_manipulation_cpp::validate_measured_start_state(*message, aligned.accepted_ros_s, .15);
    if (original) {*original = message;}
    if (original_received) {*original_received = received;}
    return {initial_joint_names_, measured.positions, measured.velocities, measured.header_age_s, age};
  }

  panda_manipulation_cpp::RecoveryAdmissionEvidence recovery_admission(
    const panda_manipulation_cpp::RecoveryOpenResult & open, double opened)
  {
    const auto feedback = recovery_feedback();
    std::lock_guard<std::mutex> lock(recovery_mutex_);
    require(recovery_observation_error_.empty(), "native recovery observation: " + recovery_observation_error_);
    return recovery_measurements_.admission(open, feedback, opened, receipt_clock());
  }

  void check_native_preclose_drift()
  {
    const auto sample = physical_sample();
    panda_manipulation_cpp::RecoveryPose reference;
    {
      std::lock_guard<std::mutex> lock(recovery_mutex_);
      reference = recovery_reference_ ? *recovery_reference_ : recovery_measurements_.reference_pose();
    }
    const double checked = receipt_clock();
    const double drift = (panda_manipulation_cpp::recovery_pose(sample.pose).translation() -
      panda_manipulation_cpp::recovery_pose(reference).translation()).norm();
    const bool valid = 0. <= checked - sample.received_monotonic_s && checked - sample.received_monotonic_s <= .15 && drift <= .002;
    std::ostringstream record;
    record << std::setprecision(17) << "{\"reference\":" << recovery_pose_json(reference) << ",\"sample\":"
           << recovery_sample_json(sample) << ",\"checked_monotonic_s\":" << checked << ",\"drift_m\":" << drift
           << ",\"valid\":" << (valid ? "true" : "false") << '}';
    native_preclose_drift_ = record.str();
    require(valid, "native preclose physical drift or freshness failed");
  }

  planning_scene::PlanningScenePtr rollback_failed_native_probe(const planning_scene::PlanningScene & attached)
  {
    native_rollback_ = "{\"state\":\"OPENING\",\"verified\":false}";
    execution_stage_ = "gripper_recovery_open";
    const auto measured = wait_for_measured_start();
    const double receipt_age = initial_receipt_age_s_;
    auto expected = attached.diff();
    expected->decoupleParent();
    expected->getCurrentStateNonConst().setVariablePositions(initial_joint_names_, measured.positions);
    expected->getCurrentStateNonConst().update();
    auto prepared = bounded_hand_ ? std::make_optional(bounded_hand_->prepare(measured.positions,.035,*computation_budget_)) : std::nullopt;
    audit_shared_hand(*expected, measured.positions, .035, prepared ? &prepared->samples : nullptr);
    const auto fresh = wait_for_measured_start();
    for (std::size_t index = 0; index < measured.positions.size(); ++index) {
      require(std::abs(fresh.positions[index] - measured.positions[index]) <= (index < 7 ? .001 : .0001),
        "native recovery open state changed during audit");
    }
    const auto goal = prepared ? prepared->goal :
      panda_manipulation_cpp::shared_hand_execution_goal({measured.positions[7], measured.positions[8]}, .035);
    verify_controller_scene(*expected, "before_command");
    record_command(goal.trajectory, measured.positions, &goal, measured.header_age_s, receipt_age, measured.velocities);
    send_controller_goal<control_msgs::action::FollowJointTrajectory>("/panda_hand_controller/follow_joint_trajectory", goal, 15.,
      prepared ? &*prepared : nullptr);
    if (bounded_hand_) {bounded_hand_->verify_terminal(*computation_budget_);}
    expected->getCurrentStateNonConst().setVariablePosition("panda_finger_joint1", .035);
    expected->getCurrentStateNonConst().setVariablePosition("panda_finger_joint2", .035);
    expected->getCurrentStateNonConst().update();
    verify_motion_end(expected->getCurrentState());
    const double opened = receipt_clock();
    const panda_manipulation_cpp::RecoveryOpenResult open{
      "gripper_recovery_open", execution_action_status_, execution_error_code_, true, false, recovery_feedback()};
    executed_stage_names_.push_back(execution_stage_);

    moveit_msgs::msg::PlanningScene expected_message;
    expected->getPlanningSceneMsg(expected_message);
    const std::string service = native_source_fault_profile_ == "none" ?
      "/get_planning_scene" : "/native_recovery_source_fault";
    panda_manipulation_cpp::RecoverySourceTrace trace;
    std::optional<panda_manipulation_cpp::RecoverySourceSnapshot> acquired;
    try {
      acquired = panda_manipulation_cpp::acquire_recovery_source(
        shared_from_this(), attached.getRobotModel(), expected_message, service,
        native_source_fault_profile_ == "none" ? nullptr : &trace);
    } catch (const std::exception & error) {
      if (native_source_fault_profile_ == "none") {throw;}
      require(std::string(error.what()) == panda_manipulation_cpp::source_fault_reason(native_source_fault_profile_),
        "configured native source fault not reached: " + std::string(error.what()));
      const auto feedback = recovery_feedback();
      panda_manipulation_cpp::recovery_hand_feedback(feedback, .15);
      require(!controller_stop_unconfirmed_ && controller_cancellations_.empty(), "source fault stop is unknown");
      for (std::size_t i = 0; i < 9; ++i) {
        require(std::abs(feedback.positions[i] - open.measured_feedback.positions[i]) <= (i < 7 ? .001 : .0001),
          "native source fault robot moved after strict opening");
      }
      require(trace.client_gid.size() == 32 && trace.client_gid != std::string(32, '0') &&
        trace.request_header_gid.size() == 32 && trace.request_header_gid != std::string(32, '0') &&
        trace.wall_s <= 2.05, "native source fault identity or deadline differs");
      require(native_source_fault_profile_ != "source_timeout_v1" || trace.pending_removed,
        "native source fault pending request not removed");
      native_rollback_ = "{\"state\":\"SOURCE_REJECTED\",\"verified\":false}";
      std::ostringstream failure;
      failure << std::setprecision(17) << "{\"state\":\"FAILED_CLOSED\",\"profile\":" << quote(native_source_fault_profile_)
        << ",\"reason\":" << quote(error.what()) << ",\"service\":" << quote(service)
        << ",\"source_components\":1023,\"opened_monotonic_s\":" << opened
        << ",\"requested_monotonic_s\":" << trace.started_monotonic_s << ",\"failed_monotonic_s\":" << receipt_clock()
        << ",\"response_monotonic_s\":" << trace.response_monotonic_s << ",\"wall_s\":" << trace.wall_s
        << ",\"client_gid\":" << quote(trace.client_gid) << ",\"request_sequence\":" << trace.request_sequence
        << ",\"request_header_gid\":" << quote(trace.request_header_gid)
        << ",\"identity_policy\":\"fastrtps_8_4_3_response_reader_v1\""
        << ",\"service_available\":" << (trace.available ? "true" : "false")
        << ",\"request_submitted\":" << (trace.submitted ? "true" : "false")
        << ",\"pending_request_removed\":" << (trace.pending_removed ? "true" : "false")
        << ",\"open_result\":{\"stage\":\"gripper_recovery_open\",\"action_status\":" << open.action_status
        << ",\"error_code\":" << open.error_code << ",\"success\":true,\"action_failure_promoted\":false,\"measured_feedback\":"
        << recovery_feedback_json(open.measured_feedback) << "},\"stopped_feedback\":" << recovery_feedback_json(feedback)
        << ",\"expected_yaml\":" << quote(scene_yaml(panda_manipulation_cpp::execution_scene_scope(expected_message)))
        << ",\"restart_required\":true,\"rollback_applied\":false,\"motion_continued\":false}";
      native_source_failure_ = failure.str();
      native_source_failure_handled_ = true;
      throw;
    }
    const double source_wall = acquired->wall_s;
    const auto & source_message = acquired->message;
    const auto & source = acquired->reconstructed;

    std::optional<panda_manipulation_cpp::RecoveryAdmissionEvidence> admitted;
    std::string rejection = "post-open observations missing";
    while (rclcpp::ok() && receipt_clock() - opened <= 3.) {
      try {admitted = recovery_admission(open, opened); break;}
      catch (const std::exception & error) {rejection = error.what();}
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    require(admitted.has_value(), "native post-open admission timed out: " + rejection);
    const auto canonical = panda_manipulation_cpp::admitted_recovery_scene_pose(*admitted, receipt_clock());
    moveit_msgs::msg::PlanningScene scoped = panda_manipulation_cpp::execution_scene_scope(source_message);
    auto object = *panda_manipulation_cpp::readback_ownership(scoped).object;
    object.header.frame_id = "world";
    object.pose = canonical.pose;
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    moveit_msgs::msg::RobotState seed;
    seed.joint_state.name = admitted->hand_feedback.joint_names;
    seed.joint_state.position = admitted->hand_feedback.positions;
    seed.joint_state.velocity = admitted->hand_feedback.velocities;
    auto world = panda_manipulation_cpp::payload_prediction_scene(source, seed, object, "ATTACHED_LIFT", "READY_WORLD");
    const auto represented = panda_manipulation_cpp::native_world_pose_projection(canonical);
    moveit_msgs::msg::PlanningScene representation_message;
    world->getPlanningSceneMsg(representation_message);
    require(panda_manipulation_cpp::readback_ownership(
      panda_manipulation_cpp::execution_scene_scope(representation_message)).object->pose == represented.pose,
      "native rollback admitted-to-MoveIt representation differs");
    require(!world->isStateColliding(world->getCurrentState()), "native released-world start is colliding");
    const auto before_apply = recovery_admission(open, opened);
    require(panda_manipulation_cpp::unchanged_recovery_release_errors(*admitted, before_apply).empty(),
      "native release changed before rollback apply");
    panda_manipulation_cpp::admitted_recovery_scene_pose(*admitted, receipt_clock());
    execution_stage_ = "native recovery rollback";
    payload_contact_phase_ = "READY_WORLD";
    apply_controller_scene(*world);
    const auto after = recovery_admission(open, opened);
    require(panda_manipulation_cpp::unchanged_recovery_release_errors(*admitted, after).empty(),
      "native release changed during acknowledged rollback");
    moveit_msgs::msg::PlanningScene desired;
    world->getPlanningSceneMsg(desired);
    std::ostringstream record;
    record << std::setprecision(17) << "{\"state\":\"ROLLED_BACK\",\"verified\":true,\"admission\":"
           << recovery_admission_json(*admitted) << ",\"before_apply\":" << recovery_admission_json(before_apply)
           << ",\"after_apply\":" << recovery_admission_json(after) << ",\"source_components\":1023,\"source_wall_s\":"
           << source_wall << ",\"source_yaml\":" << quote(scene_yaml(scoped)) << ",\"expected_yaml\":"
           << quote(scene_yaml(panda_manipulation_cpp::execution_scene_scope(desired)))
           << ",\"representation\":{\"policy\":" << quote(panda_manipulation_cpp::native_world_pose_projection_policy())
           << ",\"canonical_pose\":" << recovery_pose_json(canonical)
           << ",\"projected_pose\":" << recovery_pose_json(represented) << '}'
           << ",\"readback_sequence\":" << scene_readback_count_ << ",\"reapproach_implemented\":false}";
    native_rollback_ = record.str();
    native_rollback_verified_ = true;
    if (native_recovery_policy_ != "none" && native_recovery_attempt_ == 0) {
      recovery_reference_ = canonical;
      recovery_open_result_ = open;
      {
        std::lock_guard<std::mutex> lock(recovery_mutex_);
        recovery_opened_at_ = opened;
        recovery_acknowledged_ = false;
      }
      return world;
    }
    if (native_recovery_policy_ != "none") {
      throw std::runtime_error("native recovery attempt exhausted after a second failed measured probe");
    }
    throw std::runtime_error("native measured lift below 0.015 m; rollback verified; reapproach not implemented");
  }

  void record_native_pose_stability(const std::string & checkpoint,
    const panda_manipulation_cpp::RecoveryPoseSample & sample,
    const panda_manipulation_cpp::RecoveryHandFeedback & feedback, double observed_at)
  {
    if (native_payload_calibration_policy_ != panda_manipulation_cpp::native_pose_calibration_policy) {return;}
    require(calibration_measurement_sample_.has_value() && calibration_measurement_feedback_.has_value(),
      "native pose calibration stability reference unavailable");
    const auto & original = *calibration_measurement_sample_;
    require(original.pose.frame_id == "world" && sample.pose.frame_id == "world" &&
      sample.sequence >= original.sequence && sample.received_monotonic_s >= original.received_monotonic_s &&
      0. <= observed_at-sample.received_monotonic_s && observed_at-sample.received_monotonic_s <= .15,
      "native pose calibration observation is stale or out of order");
    panda_manipulation_cpp::calibration_hand_feedback(feedback);
    if (native_refresh_hold_feedback_) {panda_manipulation_cpp::validate_refresh_hold(*native_refresh_hold_feedback_,feedback);}
    for (std::size_t i = 0; i < 9; ++i) {
      require(std::abs(feedback.positions[i]-calibration_measurement_feedback_->positions[i]) <=
        (i < 7 ? .001 : .0001), "native pose calibration robot changed during model update");
    }
    const auto delta = panda_manipulation_cpp::calibration_pose_stability_delta(original.pose.pose, sample.pose.pose);
    const auto record = [&](bool verified, const std::string & reason) {
        std::ostringstream event;
        event << std::setprecision(17) << "{\"event\":" << quote(verified ? "native_calibration_stability" :
          "native_calibration_stability_rejected") << ",\"stage\":\"calibrated attachment\""
          << ",\"diagnostic_policy\":\"native_calibration_stability_observation_v1\""
          << ",\"checkpoint\":" << quote(checkpoint) << ",\"reference_sequence\":" << original.sequence
          << ",\"reference\":" << recovery_sample_json(original)
          << ",\"reference_feedback\":" << recovery_feedback_json(*calibration_measurement_feedback_)
          << ",\"sample\":" << recovery_sample_json(sample) << ",\"observed_monotonic_s\":" << observed_at
          << ",\"feedback\":" << recovery_feedback_json(feedback)
          << ",\"translation_delta_m\":" << delta.translation_m
          << ",\"orientation_delta_rad\":" << delta.orientation_rad
          << ",\"verified\":" << (verified ? "true" : "false") << ",\"reason\":" << quote(reason)
          << ",\"maximum_translation_delta_m\":0.002,\"maximum_orientation_delta_rad\":"
          << panda_manipulation_cpp::calibration_maximum_observation_rotation << '}';
        execution_events_.push_back(event.str());
      };
    try {
      panda_manipulation_cpp::validate_calibration_pose_stability(original.pose.pose, sample.pose.pose);
    } catch (const std::exception & error) {
      // Preserve this exact observation before the transaction aborts and the simulator keeps evolving.
      record(false, error.what());
      throw;
    }
    record(true, "");
  }

  void wait_payload_settling()
  {
    if (payload_settling_policy_ == "none") {return;}
    require(!controller_stop_unconfirmed_ && payload_contact_phase_ == "ATTACHED_LIFT", "settling requires an idle held payload");
    require(payload_settling_events_.size() < 3, "settling transaction capacity exceeded");
    require(computation_budget_ != nullptr, "settling computation budget unavailable");
    computation_budget_->admit("payload_settling");
    if (payload_settling_policy_ == panda_manipulation_cpp::payload_settling_reset_policy) {
      wait_payload_settling_reset();
      return;
    }
    panda_manipulation_cpp::PayloadSettlingWindow window(receipt_clock());
    payload_settling_events_.push_back(settling_event_json(window));
    try {
      while (receipt_clock()-window.began() <= 2.) {
        computation_budget_->check();
        try {
          const auto sample = physical_sample();
          const auto feedback = recovery_feedback(std::min(.15, std::max(0., 2.-(receipt_clock()-window.began()))));
          if (window.observe(sample, feedback, receipt_clock())) {
            settling_last_ = window.observations().back();
            payload_settling_events_.back() = settling_event_json(window);
            return;
          }
        } catch (const std::exception &) {
          if (!window.observations().empty()) {throw;}
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      throw std::runtime_error("payload did not settle within 2 s");
    } catch (...) {
      payload_settling_events_.back() = settling_event_json(window);
      throw;
    }
  }

  void wait_payload_settling_reset()
  {
    panda_manipulation_cpp::PayloadSettlingResetWindow window(receipt_clock());
    payload_settling_events_.push_back(settling_event_json(window));
    std::ostringstream marker;
    marker << std::setprecision(17) << "{\"step\":\"payload_settling\",\"mode\":\"observing\",\"settling_policy\":"
      << quote(panda_manipulation_cpp::payload_settling_reset_policy) << ",\"transaction\":"
      << payload_settling_events_.size() << ",\"started_monotonic_s\":" << window.began()
      << ",\"stamp_ns\":" << now().nanoseconds() << '}';
    std_msgs::msg::String progress;progress.data=marker.str();progress_publisher_->publish(progress);
    try {
      while (receipt_clock()-window.began() <= 2.) {
        require(rclcpp::ok() && !controller_stop_unconfirmed_, "settling reset stopped before admission");
        computation_budget_->check();
        const auto sample = physical_sample();
        const auto feedback = recovery_feedback(std::min(.15, std::max(0.,
          2.-(receipt_clock()-window.began()))), nullptr, nullptr, true);
        const bool accepted = window.observe(sample, feedback, receipt_clock());
        payload_settling_events_.back() = settling_event_json(window);
        if (accepted) {
          settling_last_ = window.observations().back().observation;
          return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      throw std::runtime_error("payload did not settle within 2 s");
    } catch (const std::exception & error) {
      window.reject(error.what());
      payload_settling_events_.back() = settling_event_json(window);
      throw;
    }
  }

  std::unique_ptr<mtc::Task> plan_calibrated_suffix(const planning_scene::PlanningScene & expected,
    planning_scene::PlanningScenePtr & calibrated)
  {
    require(calibration_reference_.has_value() && !native_payload_calibration_applied_ &&
      payload_contact_phase_ == "ATTACHED_LIFT" && !controller_stop_unconfirmed_,
      "native calibration phase or controller ownership differs");
    wait_payload_settling();
    moveit_msgs::msg::PlanningScene expected_message;
    expected.getPlanningSceneMsg(expected_message);
    const auto acquired = panda_manipulation_cpp::acquire_recovery_source(
      shared_from_this(), expected.getRobotModel(), expected_message);
    const double sampling_started = receipt_clock();
    sensor_msgs::msg::JointState::ConstSharedPtr original_joints;
    double original_received = 0.;
    auto feedback = recovery_feedback(.15, &original_joints, &original_received);
    panda_manipulation_cpp::calibration_hand_feedback(feedback);
    if (native_refresh_hold_feedback_) {panda_manipulation_cpp::validate_refresh_hold(*native_refresh_hold_feedback_,feedback);}
    auto seed = acquired.message.robot_state;
    auto state = acquired.reconstructed->getCurrentState();
    for (std::size_t i = 0; i < 9; ++i) {
      require(std::abs(state.getVariablePosition(feedback.joint_names[i]) - feedback.positions[i]) <=
        (i < 7 ? .001 : .0001), "native calibration source joints differ from fresh stationary feedback");
      state.setVariablePosition(feedback.joint_names[i], feedback.positions[i]);
    }
    state.update();
    moveit::core::robotStateToRobotStateMsg(state, seed);
    seed.attached_collision_objects.clear();
    const auto sample = physical_sample();
    double sampled_at = receipt_clock();
    require(sample.sequence > calibration_reference_->sequence &&
      0. <= sampled_at - sample.received_monotonic_s && sampled_at - sample.received_monotonic_s <= .15,
      "native calibration needs a distinct fresh post-probe measurement");
    const auto owner = panda_manipulation_cpp::readback_ownership(acquired.message);
    require(owner.attachment != nullptr, "native calibration source is not attached");
    const auto nominal_local = panda_manipulation_cpp::readback_box(*owner.object);
    require(state.getRobotModel()->getModelFrame() == "world", "shared FK requires admitted world-rooted robot model");
    auto request = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>(
      panda_manipulation_cpp::measured_fk_request(feedback, original_joints->header));
    if (!calibration_fk_client_) {calibration_fk_client_ = create_client<moveit_msgs::srv::GetPositionFK>("/compute_fk");}
    require(calibration_fk_client_->service_is_ready(), "calibration shared FK service unavailable");
    auto future = calibration_fk_client_->async_send_request(request);
    const double remaining_observation = .15 - (receipt_clock() - sampling_started);
    if (remaining_observation <= 0. || future.wait_for(std::chrono::duration<double>(remaining_observation)) != std::future_status::ready) {
      calibration_fk_client_->remove_pending_request(future);
      throw std::runtime_error("shared FK exceeded original 150 ms sampling budget");
    }
    const auto reply = future.get();
    require(reply != nullptr, "shared FK response missing");
    const auto sampled_fk = panda_manipulation_cpp::measured_fk_response(*reply);
    const auto hand_world = sampled_fk.hand_in_base;
    const auto model_to_base = sampled_fk.base_in_model.inverse();
    const auto local_base = state.getGlobalLinkTransform("panda_link0");
    const double local_fk_error = std::max((hand_world.matrix() -
      (local_base.inverse()*state.getGlobalLinkTransform(tool)).matrix()).norm(),
      (sampled_fk.base_in_model.matrix()-local_base.matrix()).norm());
    require(local_fk_error <= 1e-9, "shared FK differs from independent measured-state local FK");
    sampled_at = receipt_clock();
    const auto observed_ros_ns = now().nanoseconds();
    const auto original_stamp_ns = static_cast<int64_t>(original_joints->header.stamp.sec)*1000000000LL + original_joints->header.stamp.nanosec;
    feedback.header_age_s = static_cast<double>(observed_ros_ns-original_stamp_ns)*1e-9;
    feedback.receipt_age_s = sampled_at-original_received;
    panda_manipulation_cpp::calibration_hand_feedback(feedback);
    require(sampled_at-sampling_started <= .15 && 0. <= sampled_at-sample.received_monotonic_s &&
      sampled_at-sample.received_monotonic_s <= .15, "shared FK sampling/physical receipt became stale");
    if (payload_settling_policy_ != "none") {
      require(settling_last_.has_value(), "settling admission missing before calibration");
      panda_manipulation_cpp::validate_settling_bridge(*settling_last_, sample, feedback, sampled_at);
    }
    std::ostringstream fk;
    fk << std::setprecision(17) << "{\"policy\":\"shared_measured_fk_sampling_v2\",\"service\":\"/compute_fk\""
      << ",\"request_frame\":\"world\",\"request_links\":[\"panda_hand\",\"panda_link0\"],\"response_links\":[\"panda_hand\",\"panda_link0\"]"
      << ",\"request_state_is_diff\":" << (request->robot_state.is_diff ? "true" : "false")
      << ",\"request_joint_names\":" << string_array(request->robot_state.joint_state.name)
      << ",\"request_positions\":" << precise_number_array(request->robot_state.joint_state.position)
      << ",\"request_velocities\":" << precise_number_array(request->robot_state.joint_state.velocity)
      << ",\"request_stamp_ns\":" << original_stamp_ns << ",\"response_error_code\":" << reply->error_code.val
      << ",\"response_stamp_ns\":" << static_cast<int64_t>(reply->pose_stamped[0].header.stamp.sec)*1000000000LL+reply->pose_stamped[0].header.stamp.nanosec
      << ",\"response_stamps_ns\":[" << static_cast<int64_t>(reply->pose_stamped[0].header.stamp.sec)*1000000000LL+reply->pose_stamped[0].header.stamp.nanosec
      << ',' << static_cast<int64_t>(reply->pose_stamped[1].header.stamp.sec)*1000000000LL+reply->pose_stamped[1].header.stamp.nanosec << ']'
      << ",\"response_model_frame\":\"world\",\"response_poses\":[" << recovery_pose_json({"world",reply->pose_stamped[0].pose})
      << ',' << recovery_pose_json({"world",reply->pose_stamped[1].pose}) << ']'
      << ",\"response_pose\":" << recovery_pose_json({"panda_link0", tf2::toMsg(hand_world)})
      << ",\"started_monotonic_s\":" << sampling_started << ",\"completed_monotonic_s\":" << sampled_at
      << ",\"joint_received_monotonic_s\":" << original_received << ",\"ros_now_ns\":" << observed_ros_ns
      << ",\"local_fk_matrix_error\":" << local_fk_error << '}';
    const Eigen::Vector3d reference_xyz = panda_manipulation_cpp::recovery_pose(calibration_reference_->pose).translation();
    const Eigen::Vector3d measured_xyz = panda_manipulation_cpp::recovery_pose(sample.pose).translation();
    const bool full_pose = native_payload_calibration_policy_ == panda_manipulation_cpp::native_pose_calibration_policy;
    const auto measured = full_pose ? panda_manipulation_cpp::calibrated_attachment_pose(tf2::toMsg(hand_world),
      tf2::toMsg(model_to_base*calibration_nominal_world_), tf2::toMsg(nominal_local),
      tf2::toMsg(model_to_base*panda_manipulation_cpp::recovery_pose(calibration_reference_->pose)),
      tf2::toMsg(model_to_base*panda_manipulation_cpp::recovery_pose(sample.pose))) :
      panda_manipulation_cpp::calibrated_attachment(tf2::toMsg(hand_world),
      tf2::toMsg(model_to_base*calibration_nominal_world_), tf2::toMsg(nominal_local),
      model_to_base*reference_xyz, model_to_base*measured_xyz);
    if (full_pose) {
      calibration_measurement_sample_ = sample;
      calibration_measurement_feedback_ = feedback;
    }
    auto object = *owner.object;
    object.pose = tf2::toMsg(measured.object_in_hand);
    object.primitive_poses.front() = geometry_msgs::msg::Pose();
    object.primitive_poses.front().orientation.w = 1.;
    calibrated = panda_manipulation_cpp::payload_prediction_scene(acquired.reconstructed, seed, object,
      "ATTACHED_LIFT", "ATTACHED_LIFT");
    require(!calibrated->isStateColliding(calibrated->getCurrentState()),
      "native measured calibration start is colliding");
    moveit_msgs::msg::PlanningScene desired;
    calibrated->getPlanningSceneMsg(desired);
    std::ostringstream measurement;
    measurement << std::setprecision(17) << "{\"policy\":" << quote(native_payload_calibration_policy_)
      << ",\"source\":" << quote(full_pose ? "simulator_pose_delta_plus_initial_orientation_prior" :
        "simulator_translation_plus_nominal_orientation_prior") << ",\"visual_6d_pose\":false"
      << ",\"reference\":" << recovery_sample_json(*calibration_reference_)
      << ",\"reference_captured_monotonic_s\":" << calibration_reference_captured_at_
      << ",\"sample\":" << recovery_sample_json(sample) << ",\"sampled_monotonic_s\":" << sampled_at
      << ",\"feedback\":" << recovery_feedback_json(feedback)
      << ",\"sampling_policy\":\"shared_measured_fk_sampling_v2\",\"fk_sampling\":" << fk.str()
      << ",\"hand_world\":" << recovery_pose_json({"panda_link0", tf2::toMsg(hand_world)})
      << ",\"nominal_object_world\":" << recovery_pose_json({"panda_link0", tf2::toMsg(model_to_base*calibration_nominal_world_)})
      << ",\"nominal_object_in_hand\":" << recovery_pose_json({tool, tf2::toMsg(nominal_local)})
      << ",\"measured_object_in_hand\":" << recovery_pose_json({tool, object.pose})
      << ",\"translation_delta_m\":" << measured.translation_delta_m
      << ",\"maximum_translation_delta_m\":0.02";
    if (full_pose) {
      measurement << ",\"orientation_delta_rad\":" << measured.orientation_delta_rad
        << ",\"maximum_orientation_delta_rad\":" << panda_manipulation_cpp::calibration_maximum_rotation
        << ",\"maximum_observation_rotation_rad\":" << panda_manipulation_cpp::calibration_maximum_observation_rotation;
    }
    measurement << ",\"source_wall_s\":" << acquired.wall_s
      << ",\"source_yaml\":" << quote(scene_yaml(acquired.message))
      << ",\"calibrated_yaml\":" << quote(scene_yaml(desired)) << '}';
    native_payload_calibration_json_ = measurement.str();
    if (native_calibration_refresh_policy_ != "none") {
      std::ostringstream checkpoint;
      checkpoint << std::setprecision(17) << "{\"step\":\"native_calibration_suffix\",\"mode\":\"observing\""
        << ",\"refresh_policy\":" << quote(native_calibration_refresh_policy_) << ",\"phase\":\"ATTACHED_LIFT\""
        << ",\"model_applied\":false,\"transaction\":" << native_calibration_refresh_count_+1
        << ",\"started_monotonic_s\":" << receipt_clock() << ",\"stamp_ns\":" << now().nanoseconds() << '}';
      calibration_stress_checkpoints_.push_back(checkpoint.str());
      std_msgs::msg::String marker;marker.data=checkpoint.str();progress_publisher_->publish(marker);
    }

    auto sampling = make_sampling_planner("calibrated_suffix");
    auto interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    sampling->setMaxVelocityScalingFactor(.15); sampling->setMaxAccelerationScalingFactor(.15);
    interpolation->setMaxVelocityScalingFactor(.15); interpolation->setMaxAccelerationScalingFactor(.15);
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setStepSize(.005); cartesian->setMinFraction(1.);
    cartesian->setMaxVelocityScalingFactor(.2); cartesian->setMaxAccelerationScalingFactor(.2);
    const double remaining = computation_budget_ ? computation_budget_->admit("calibrated_suffix_search") :
      get_parameter("task_timeout_s").as_double() - planning_elapsed_s_;
    native_suffix_planning_budget_s_ = remaining;
    require(remaining > 0., "native calibration has no remaining task planning budget");
    auto tail = std::make_unique<mtc::Task>();
    tail->setName("native_measured_attachment_suffix");
    tail->setRobotModel(calibrated->getRobotModel());
    tail->setTimeout(remaining);
    tail->setProperty("group", arm); tail->setProperty("eef", hand); tail->setProperty("ik_frame", tool);
    tail->add(std::make_unique<mtc::stages::FixedState>("measured attached start", calibrated));
    auto lift = std::make_unique<mtc::SerialContainer>("calibrated lift");
    lift->add(relative(required_motions[4], "panda_link0", 1., .09, .09, cartesian));
    auto clear = std::make_unique<mtc::stages::ModifyPlanningScene>("clear support contact");
    clear->allowCollisions(payload, support, false);
    lift->add(std::move(clear));
    auto * picked = lift.get();
    tail->add(std::move(lift));
    configure_place_tail(*tail, picked, sampling, interpolation, cartesian,true);
    const auto planned_at = std::chrono::steady_clock::now();
    tail->init();
    require(tail->plan(1) && tail->numSolutions() > 0, "native calibrated suffix planning failed");
    native_suffix_planning_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - planned_at).count();
    require(native_suffix_planning_s_ <= remaining, "native calibrated suffix exceeded remaining planning budget");
    planning_elapsed_s_ += native_suffix_planning_s_;

    const auto old_motions = motion_names_, old_events = scene_events_, old_geometry = nominal_geometry_audits_;
    const auto old_samples = sample_count_, old_waypoints = waypoint_count_, old_cartesian = cartesian_motion_count_;
    const auto old_attached = attached_motion_count_, old_hand = gripper_motion_count_;
    const double old_lift = planned_lift_m_, old_place = place_error_m_, old_tilt = planned_tilt_rad_, old_home = home_error_rad_;
    const auto old_direct_samples = direct_transfer_samples_;
    const auto old_direct_pairs = direct_transfer_pairs_;
    const bool old_direct_blocked = direct_transfer_blocked_;
    motion_names_.clear(); scene_events_.clear(); nominal_geometry_audits_.clear();
    sample_count_ = waypoint_count_ = cartesian_motion_count_ = attached_motion_count_ = gripper_motion_count_ = 0;
    planned_lift_m_ = place_error_m_ = planned_tilt_rad_ = home_error_rad_ = 0.;
    direct_transfer_samples_ = 0; direct_transfer_pairs_.clear(); direct_transfer_blocked_ = false;
    const auto preserve_and_restore = [&]() {
        native_suffix_motion_names_ = motion_names_; native_suffix_geometry_ = nominal_geometry_audits_;
        native_suffix_validated_samples_ = sample_count_;
        std::ostringstream metrics;
        metrics << std::setprecision(17) << "{\"completed\":" << (native_suffix_audit_passed_ ? "true" : "false")
          << ",\"planned_lift_m\":" << planned_lift_m_ << ",\"place_error_m\":" << place_error_m_
          << ",\"tilt_rad\":" << planned_tilt_rad_ << ",\"home_error_rad\":" << home_error_rad_
          << ",\"direct_transfer_sample_count\":" << direct_transfer_samples_
          << ",\"direct_transfer_blocked\":" << (direct_transfer_blocked_ ? "true" : "false")
          << ",\"direct_transfer_collision_pairs\":" << string_array(direct_transfer_pairs_) << '}';
        native_suffix_metrics_ = metrics.str();
        motion_names_ = old_motions; scene_events_ = old_events; nominal_geometry_audits_ = old_geometry;
        sample_count_ = old_samples; waypoint_count_ = old_waypoints; cartesian_motion_count_ = old_cartesian;
        attached_motion_count_ = old_attached; gripper_motion_count_ = old_hand;
        planned_lift_m_ = old_lift; place_error_m_ = old_place; planned_tilt_rad_ = old_tilt; home_error_rad_ = old_home;
        direct_transfer_samples_ = old_direct_samples; direct_transfer_pairs_ = old_direct_pairs;
        direct_transfer_blocked_ = old_direct_blocked;
      };
    try {
      audit(*tail->solutions().front(), calibrated->getCurrentState(), true);
      native_suffix_audit_passed_ = true;
    } catch (...) {
      preserve_and_restore();
      throw;
    }
    preserve_and_restore();
    const auto fresh = postplan_hold_?observe_postplan_hold(feedback,sample):recovery_feedback();
    panda_manipulation_cpp::calibration_hand_feedback(fresh);
    for (std::size_t i = 0; i < 9; ++i) {
      require(std::abs(fresh.positions[i] - feedback.positions[i]) <= (i < 7 ? .001 : .0001),
        "native calibration robot moved during suffix planning");
    }
    const auto latest = physical_sample();
    const double completed_at = receipt_clock();
    require(0. <= completed_at - latest.received_monotonic_s && completed_at - latest.received_monotonic_s <= .15 &&
      (native_calibration_refresh_policy_ != "none" ||
      (panda_manipulation_cpp::recovery_pose(latest.pose).translation() - measured_xyz).norm() <= .002),
      "native calibration payload moved or became stale during suffix planning");
    record_native_pose_stability("after_suffix_plan", latest, fresh, completed_at);
    tail->introspection().publishSolution(*tail->solutions().front());
    return tail;
  }

  void execute_solution(const mtc::SolutionBase & solution, const planning_scene::PlanningScene & initial,
    bool recovery_retreat = false)
  {
    wait_for_active_controllers(stock_pitch_?panda_manipulation_cpp::ControllerGate::predispatch:
      panda_manipulation_cpp::ControllerGate::usual);
    if (native_recovery_attempt_ == 0) {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      require(latest_pose_ != nullptr,"detected center unavailable before execution");
      const double pose_age=std::chrono::duration<double>(std::chrono::steady_clock::now()-pose_received_at_).count();
      require(pose_age>=0. && pose_age<=0.5,"stale detected center before execution: receipt_age_s="+
        std::to_string(pose_age)+", stamp_ns="+std::to_string(rclcpp::Time(latest_pose_->header.stamp).nanoseconds())+
        ", ros_now_ns="+std::to_string(now().nanoseconds()));
      panda_manipulation_cpp::validate_detected_center(*latest_pose_, now().seconds());
      const auto & p = latest_pose_->pose.position;
      const Eigen::Vector3d current(p.x, p.y, p.z);
      const Eigen::Vector3d planned(target_position_input_[0], target_position_input_[1], target_position_input_[2]);
      require((current - planned).norm() <= 0.005, "target moved beyond 5 mm before execution");
      if (!controlled_target_snapshot_.empty()) {
        controlled_live_guard_verified_=true;
        const auto & q=latest_pose_->pose.orientation;
        std::ostringstream guard;
        guard << std::setprecision(17) << "{\"frame_id\":" << quote(latest_pose_->header.frame_id)
          << ",\"stamp_ns\":" << rclcpp::Time(latest_pose_->header.stamp).nanoseconds()
          << ",\"position\":{\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z
          << "},\"orientation\":{\"x\":" << q.x << ",\"y\":" << q.y << ",\"z\":" << q.z << ",\"w\":" << q.w
          << "},\"header_age_s\":" << now().seconds()-rclcpp::Time(latest_pose_->header.stamp).seconds()
          << ",\"receipt_age_s\":" << std::chrono::duration<double>(std::chrono::steady_clock::now()-pose_received_at_).count()
          << ",\"drift_m\":" << (current-planned).norm()
          << ",\"publication_rewritten\":false,\"input_is_fresh_detection\":false}";
        controlled_live_guard_ = guard.str();
      }
    } else {
      const auto observed = physical_sample();
      require(recovery_reference_.has_value() && receipt_clock() - observed.received_monotonic_s <= .15 &&
        (panda_manipulation_cpp::recovery_pose(observed.pose).translation() -
        panda_manipulation_cpp::recovery_pose(*recovery_reference_).translation()).norm() <= .002,
        "native admitted recovery target moved or became stale before execution");
    }
    auto read = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    require(read->wait_for_service(std::chrono::seconds(5)), "controller scene readback unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS;
    auto future = read->async_send_request(request);
    require(future.wait_for(std::chrono::seconds(5)) == std::future_status::ready,
      "controller scene readback timed out");
    require(future.get()->scene.robot_state.attached_collision_objects.empty(),
      "another task owns an attached object");
    apply_controller_scene(initial);
    if (!recovery_retreat && native_payload_calibration_policy_ != "none") {
      calibration_reference_ = physical_sample();
      calibration_reference_captured_at_ = receipt_clock();
      const double age = calibration_reference_captured_at_ - calibration_reference_->received_monotonic_s;
      require(0. <= age && age <= .15, "native calibration initial world reference is stale");
      calibration_nominal_world_ = initial.getFrameTransform(payload);
    }
    std::vector<const mtc::SubTrajectory *> segments;
    collect_segments(solution, segments);
    std::unique_ptr<mtc::Task> calibrated_task;
    const auto started = std::chrono::steady_clock::now();
    std::size_t segment_index = 0;
    while (segment_index < segments.size()) {
      const auto * segment = segments.at(segment_index);
      execution_stage_ = segment->creator()->name();
      if (segment->trajectory() && segment->trajectory()->getWayPointCount() > 0) {
        if (native_lift_probe_policy_ != "none" && execution_stage_ == "close gripper") {check_native_preclose_drift();}
        std::optional<panda_manipulation_cpp::RecoveryPoseSample> probe_start;
        double probe_started = 0.;
        sensor_msgs::msg::JointState::ConstSharedPtr arm_original;
        const auto measured = wait_for_measured_start(native_arm_cancel_probe_ && execution_stage_=="move to pick" ? &arm_original : nullptr);
        const double measured_receipt_age = initial_receipt_age_s_;
        if (arm_original) {
          arm_probe_start_positions_=measured.positions;
          arm_probe_start_stamp_=static_cast<std::int64_t>(arm_original->header.stamp.sec)*1000000000+arm_original->header.stamp.nanosec;
          std::ostringstream out;out << std::setprecision(17) << "{\"positions\":" << precise_number_array(measured.positions)
            << ",\"velocities\":" << precise_number_array(measured.velocities) << ",\"stamp_ns\":" << arm_probe_start_stamp_
            << ",\"header_age_s\":" << measured.header_age_s << ",\"receipt_age_s\":" << measured_receipt_age << '}';
          native_arm_start_json_=out.str();
        }
        const auto & start = segment->trajectory()->getFirstWayPoint();
        for (std::size_t index = 0; index < measured.positions.size(); ++index) {
          const double delta = std::abs(measured.positions[index] - start.getVariablePosition(initial_joint_names_[index]));
          require(delta <= (index < 7 ? 0.03 : 0.004),
            "execution start mismatch at " + execution_stage_ + ": " + initial_joint_names_[index] +
            ", measured=" + std::to_string(measured.positions[index]) +
            ", planned=" + std::to_string(start.getVariablePosition(initial_joint_names_[index])));
        }
        moveit_msgs::msg::RobotTrajectory trajectory;
        segment->trajectory()->getRobotTrajectoryMsg(trajectory);
        const bool gripper = execution_stage_ == "open gripper" || execution_stage_ == "close gripper" ||
          execution_stage_ == "release gripper";
        RCLCPP_INFO(get_logger(), "MTC executing stage: %s", execution_stage_.c_str());
        if (gripper) {
          control_msgs::action::FollowJointTrajectory::Goal goal;
          std::optional<panda_manipulation_cpp::NativeBoundedHandRuntime::Prepared> prepared;
          if (shared_hand_execution_active()) {
            const double target = execution_stage_ == "close gripper" ? 0.024 : 0.035;
            if (bounded_hand_) {prepared = bounded_hand_->prepare(
              measured.positions,target,*computation_budget_,execution_stage_=="release gripper");}
            goal = prepared ? prepared->goal : panda_manipulation_cpp::shared_hand_execution_goal(
              {measured.positions[7], measured.positions[8]}, target);
            audit_shared_hand(*segment->start()->scene(), measured.positions, target, prepared ? &prepared->samples : nullptr);
          } else {
            goal.trajectory = panda_manipulation_cpp::physical_finger_trajectory(trajectory.joint_trajectory);
            goal.goal_time_tolerance.sec = 4;
          }
          const auto check_and_record_hand = [&] {
              if (shared_hand_execution_active()) {
                const auto fresh = wait_for_measured_start();
                for (std::size_t index = 0; index < fresh.positions.size(); ++index) {
                  require(std::abs(fresh.positions[index]-measured.positions[index]) <= (index < 7 ? 0.001 : 0.0001),
                    "shared hand state changed during collision audit");
                }
              }
              verify_controller_scene(*segment->start()->scene(), "before_command");
              if (native_centered_ && execution_stage_=="release gripper") {check_outside_upright(execution_stage_);}
              record_command(goal.trajectory, measured.positions, &goal, measured.header_age_s,
                measured_receipt_age, measured.velocities);
            };
          const bool initial_open=prepared && execution_stage_=="open gripper" && !execution_performed_ && !recovery_retreat;
          if (!initial_open) {check_and_record_hand();}
          send_controller_goal<control_msgs::action::FollowJointTrajectory>(
            "/panda_hand_controller/follow_joint_trajectory", goal, 15.0, prepared ? &*prepared : nullptr,
            initial_open ? std::function<void()>(check_and_record_hand) : std::function<void()>{});
          if (bounded_hand_) {bounded_hand_->verify_terminal(*computation_budget_);}
        } else {
          robot_trajectory::RobotTrajectory timed(*segment->trajectory(), true);
          if (arm_timing_policy_!="none") {
            const auto report=panda_manipulation_cpp::apply_shared_arm_timing(timed,payload_contact_phase_);
            std::ostringstream event;
            event << std::setprecision(17);
            event << "{\"event\":\"shared_arm_timing\",\"stage\":" << quote(execution_stage_)
              << ",\"phase\":" << quote(payload_contact_phase_) << ",\"velocity\":" << report.spec.velocity
              << ",\"acceleration\":" << report.spec.acceleration
              << ",\"path_tolerance\":0.00001,\"resample_dt\":0.02,\"min_angle\":0.000001"
              << ",\"input_waypoints\":" << report.input_waypoints << ",\"timed_waypoints\":" << report.timed_waypoints
              << ",\"duration_s\":" << report.duration_s << ",\"raw_start_velocities\":" << precise_number_array(report.raw_start_velocities)
              << ",\"raw_end_velocities\":" << precise_number_array(report.raw_end_velocities) << '}';
            execution_events_.push_back(event.str());
            if (execution_stage_=="move to place" && native_transfer_wall_fit_profile_!="none") {
              require(native_transfer_wall_fit_checked_>native_transfer_wall_fit_rejected_,
                "retimed transfer has no accepted deadline screening evidence");
              require(payload_contact_phase_=="ATTACHED_TRANSFER" &&
                panda_manipulation_cpp::native_transfer_fits_wall_deadline(report.duration_s),
                "retimed transfer cannot fit the existing wall deadline at the registered simulation pace");
            }
          } else {
            trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.00001, 0.02, 0.000001);
            require(timing.computeTimeStamps(timed, 0.15, 0.15), "arm stop-to-stop retiming failed");
          }
          const auto previous_samples = sample_count_;
          const auto previous_waypoints = waypoint_count_;
          const auto previous_cartesian = cartesian_motion_count_;
          audit_motion(*segment, *segment->start()->scene(), &timed);
          if (payload_contact_policy_ == "shared_payload_contacts_v1" && execution_stage_ == "approach object") {
            verify_native_preclose(*segment, timed);
          }
          execution_validated_samples_ += sample_count_ - previous_samples;
          sample_count_ = previous_samples;
          waypoint_count_ = previous_waypoints;
          cartesian_motion_count_ = previous_cartesian;
          ++execution_validated_arm_stages_;
          moveit_msgs::action::ExecuteTrajectory::Goal goal;
          timed.getRobotTrajectoryMsg(goal.trajectory);
          auto & endpoint = goal.trajectory.joint_trajectory.points.back();
          execution_events_.push_back("{\"event\":\"raw_TOTG_endpoint_velocity\",\"stage\":" + quote(execution_stage_) +
            ",\"velocities\":" + number_array(endpoint.velocities) + ",\"numeric_limit_rad_s\":0.00000001}");
          endpoint.velocities = panda_manipulation_cpp::bounded_rest_velocity(endpoint.velocities);
          require(!goal.trajectory.joint_trajectory.points.back().velocities.empty() &&
            std::all_of(goal.trajectory.joint_trajectory.points.back().velocities.begin(),
              goal.trajectory.joint_trajectory.points.back().velocities.end(), [](double value) {return value == 0.0;}),
            "retimed arm motion does not stop at its endpoint");
          goal.controller_names = {"panda_arm_controller"};
          verify_controller_scene(*segment->start()->scene(), "before_command");
          record_command(goal.trajectory.joint_trajectory, measured.positions);
          if (native_lift_probe_policy_ != "none" && execution_stage_ == "cartesian_grasp_probe") {
            probe_start = physical_sample();
            probe_started = receipt_clock();
            require(0. <= probe_started - probe_start->received_monotonic_s &&
              probe_started - probe_start->received_monotonic_s <= .15, "native probe initial pose stale");
            std_msgs::msg::String progress;
            progress.data = "{\"mode\":\"executing\",\"step\":\"cartesian_grasp_probe\"}";
            progress_publisher_->publish(progress);
          }
          send_controller_goal<moveit_msgs::action::ExecuteTrajectory>("/execute_trajectory", goal,
            panda_manipulation_cpp::native_arm_result_wall_s);
        }
        verify_motion_end(segment->trajectory()->getLastWayPoint());
        executed_stage_names_.push_back(execution_stage_);
        if (native_centered_ && (execution_stage_=="move to place" || execution_stage_=="lower object")) {
          check_outside_upright(execution_stage_);
        }
        execution_events_.push_back("{\"event\":\"motion_completed\",\"stage\":" + quote(execution_stage_) + "}");
        if (probe_start) {
          const double motion_completed = receipt_clock();
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          const auto current = physical_sample();
          const double evaluated = receipt_clock();
          const double delta = panda_manipulation_cpp::native_probe_delta(*probe_start, current, probe_started, evaluated);
          std::ostringstream record;
          record << std::setprecision(17) << "{\"initial_sample\":" << recovery_sample_json(*probe_start)
                 << ",\"current_sample\":" << recovery_sample_json(current) << ",\"started_monotonic_s\":" << probe_started
                 << ",\"motion_completed_monotonic_s\":" << motion_completed << ",\"evaluated_monotonic_s\":" << evaluated
                 << ",\"minimum_lift_m\":0.015,\"delta_m\":" << delta << ",\"success\":" << (delta >= .015 ? "true" : "false") << '}';
          native_probe_observations_.push_back(record.str());
          if (delta < .015) {
            auto released = rollback_failed_native_probe(*segment->end()->scene());
            execute_native_recovery(std::move(released));
            return;
          }
          if (native_payload_calibration_policy_ != "none") {
            apply_controller_scene(*segment->end()->scene());
            planning_scene::PlanningScenePtr calibrated;
            if (native_calibration_refresh_policy_ == "none") {
              calibrated_task = plan_calibrated_suffix(*segment->end()->scene(), calibrated);
            } else {
              calibrated_task = panda_manipulation_cpp::plan_with_calibration_refresh(*computation_budget_,
                [&]() {return plan_calibrated_suffix(*segment->end()->scene(), calibrated);},
                [&](double remaining) {
                  require(!native_payload_calibration_applied_ && !controller_stop_unconfirmed_ &&
                    payload_contact_phase_ == "ATTACHED_LIFT" && native_calibration_refresh_count_ == 0 &&
                    native_suffix_audit_passed_ && !native_payload_calibration_json_.empty(),
                    "refresh cannot discard an applied, unaudited or repeated suffix");
                  ++native_calibration_refresh_count_;
                  std::ostringstream record;
                  record << std::setprecision(17) << "{\"event\":\"native_calibration_refresh\",\"policy\":"
                    << quote(native_calibration_refresh_policy_) << ",\"attempt\":1,\"checkpoint\":\"after_suffix_plan\""
                    << ",\"model_applied\":false,\"controller_commanded\":false,\"suffix_discarded\":true"
                    << ",\"at\":" << receipt_clock() << ",\"remaining_budget_s\":" << remaining
                    << ",\"budget_admitted_at\":" << computation_budget_->last_observed_monotonic_s()
                    << ",\"prior_measurement\":" << native_payload_calibration_json_
                    << ",\"prior_suffix_metrics\":" << native_suffix_metrics_
                    << ",\"prior_suffix_planning_s\":" << native_suffix_planning_s_
                    << ",\"prior_suffix_planning_budget_s\":" << native_suffix_planning_budget_s_
                    << ",\"prior_suffix_motion_names\":" << string_array(native_suffix_motion_names_)
                    << ",\"prior_suffix_geometry\":[";
                  for (std::size_t i = 0; i < native_suffix_geometry_.size(); ++i) {
                    if (i) {record << ',';} record << native_suffix_geometry_[i];
                  }
                  record << ']'
                    << ",\"prior_suffix_samples\":" << native_suffix_validated_samples_ << '}';
                  execution_events_.push_back(record.str());
                  native_refresh_hold_feedback_=calibration_measurement_feedback_;
                  calibrated.reset();
                  calibration_measurement_sample_.reset(); calibration_measurement_feedback_.reset(); settling_last_.reset();
                  native_suffix_audit_passed_ = false; native_suffix_validated_samples_ = 0;
                  native_suffix_motion_names_.clear(); native_suffix_geometry_.clear(); native_suffix_metrics_.clear();
                  native_payload_calibration_json_.clear();
                  native_suffix_planning_s_ = native_suffix_planning_budget_s_ = 0.;
                });
            }
            execution_stage_ = "calibrated attachment";
            verify_controller_scene(*segment->end()->scene(), "before_calibration");
            apply_controller_scene(*calibrated);
            native_payload_calibration_applied_ = true;
            if (native_payload_calibration_policy_ == panda_manipulation_cpp::native_pose_calibration_policy) {
              const auto stable_feedback = recovery_feedback();
              const auto stable_sample = physical_sample();
              const double stable_at = receipt_clock();
              record_native_pose_stability("after_apply", stable_sample, stable_feedback, stable_at);
            }
            segments.clear();
            collect_segments(*calibrated_task->solutions().front(), segments);
            segment_index = 0;
            continue;
          }
        }
      }
      apply_controller_scene(*segment->end()->scene());
      ++segment_index;
    }
    const auto expected_motions = recovery_retreat ? std::vector<std::string>{"native recovery retreat"} :
      panda_manipulation_cpp::native_probe_motions(required_motions, native_lift_probe_policy_ != "none");
    require(executed_stage_names_ == expected_motions,
      "not all MTC motions executed");
    if (recovery_retreat) {
      execution_elapsed_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      return;
    }
    const auto final = wait_for_measured_start();
    for (std::size_t index = 0; index < home.size(); ++index) {
      require(std::abs(final.positions[index] - home[index]) <= 0.03, "measured return home failed");
    }
    executed_home_verified_ = true;
    final_joint_positions_ = final.positions;
    execution_elapsed_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  }

  void reset_recovery_attempt(planning_scene::PlanningScene & scene)
  {
    require(!controller_stop_unconfirmed_ && controller_cancellations_.empty() &&
      !scene.getCurrentState().hasAttachedBody(payload), "recovery cannot discard an active or attached controller state");
    const auto measured = wait_for_measured_start();
    auto & state = scene.getCurrentStateNonConst();
    for (std::size_t index = 0; index < measured.positions.size(); ++index) {
      const auto & bounds = state.getRobotModel()->getVariableBounds(initial_joint_names_[index]);
      state.setVariablePosition(initial_joint_names_[index], panda_manipulation_cpp::bounded_measured_position(
        measured.positions[index], bounds.min_position_, bounds.max_position_));
    }
    state.update();
    require(state.satisfiesBounds() && !scene.isStateColliding(state), "fresh recovery start is colliding or out of bounds");
    measured_joint_positions_ = measured.positions;
    initial_joint_positions_.clear();
    for (const auto & name : initial_joint_names_) {initial_joint_positions_.push_back(state.getVariablePosition(name));}
    initial_joint_velocities_ = measured.velocities;
    initial_header_age_s_ = measured.header_age_s;
    detected_center_verified_ = false;
    initial_payload_position_ = scene.getFrameTransform(payload).translation();
    const auto center = scene.getFrameTransform("panda_link0").inverse() * initial_payload_position_;
    target_position_input_ = {center.x(), center.y(), center.z()};
    const auto base=scene.getFrameTransform("panda_link0"),object=scene.getFrameTransform(payload);
    recovery_target_projection_json_="{\"policy\":\"supported_recovery_target_projection_v1\",\"world_from_base\":"+
      recovery_pose_json({"world",tf2::toMsg(base)})+",\"target_world\":"+recovery_pose_json({"world",tf2::toMsg(object)})+
      ",\"target_base\":"+recovery_pose_json({"panda_link0",tf2::toMsg(base.inverse()*object)})+"}";
    executed_stage_names_.clear();
    execution_events_.clear();
    native_preclose_checks_.clear();
    native_probe_observations_.clear();
    native_preclose_drift_.clear();
    native_rollback_.clear();
    native_rollback_verified_ = false;
    scene_readback_count_ = 0;
    motion_names_.clear();
    scene_events_.clear();
    direct_transfer_pairs_.clear();
    sample_count_ = waypoint_count_ = cartesian_motion_count_ = gripper_motion_count_ = attached_motion_count_ = 0;
    execution_validated_samples_ = execution_validated_arm_stages_ = direct_transfer_samples_ = 0;
    shared_grasp_endpoint_verified_ = audit_passed_ = executed_home_verified_ = direct_transfer_blocked_ = false;
    shared_grasp_selected_id_.clear();
    nominal_geometry_audits_.clear();
    planned_lift_m_ = place_error_m_ = planned_tilt_rad_ = home_error_rad_ = planning_elapsed_s_ = 0.;
    final_joint_positions_.clear();
    payload_contact_phase_ = "READY_WORLD";
    calibration_reference_.reset();
    calibration_measurement_sample_.reset();
    calibration_measurement_feedback_.reset();
    settling_last_.reset();
    native_payload_calibration_json_.clear();
    native_payload_calibration_applied_ = native_suffix_audit_passed_ = false;
    native_suffix_motion_names_.clear(); native_suffix_geometry_.clear();
    native_suffix_validated_samples_ = 0; native_suffix_planning_s_ = 0.;
    native_suffix_metrics_.clear();
  }

  void execute_native_recovery(planning_scene::PlanningScenePtr released)
  {
    require(native_recovery_policy_ == "native_failed_lift_recovery_v1" && native_recovery_attempt_ == 0 &&
      native_rollback_verified_ && !controller_stop_unconfirmed_, "native recovery budget or rollback admission failed");
    native_recovery_original_ = result_json(false, "native measured lift below 0.015 m; rollback verified; recovery pending", false);
    std_msgs::msg::String checkpoint;
    checkpoint.data = native_recovery_original_;
    recovery_checkpoint_publisher_->publish(checkpoint);
    const auto stationary_start = recovery_feedback();
    const double stopped_at = receipt_clock();
    native_recovery_stopped_at_ = stopped_at;
    while (receipt_clock() - stopped_at < 2.) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      const double remaining = 2. - (receipt_clock() - stopped_at);
      if (remaining <= 0.) {break;}
      const auto feedback = recovery_feedback(std::min(.15, remaining));
      for (std::size_t index = 0; index < 9; ++index) {
        require(std::abs(feedback.positions[index] - stationary_start.positions[index]) <= (index < 7 ? .001 : .0001),
          "native recovery post-rollback robot moved before retreat");
      }
      std::lock_guard<std::mutex> lock(recovery_mutex_);
      if (receipt_clock() - stopped_at >= 1.3 && recovery_acknowledged_) {break;}
    }
    {
      std::lock_guard<std::mutex> lock(recovery_mutex_);
      require(recovery_acknowledged_, "native recovery independent stationarity acknowledgement missing");
    }
    const auto fresh_admission = recovery_admission(*recovery_open_result_, recovery_opened_at_);
    const auto canonical = panda_manipulation_cpp::admitted_recovery_scene_pose(fresh_admission, receipt_clock());
    recovery_reference_ = canonical;
    moveit_msgs::msg::CollisionObject refreshed_object;
    require(released->getCollisionObjectMsg(refreshed_object, payload), "native recovery shape missing after stopping");
    refreshed_object.header.frame_id = "world";
    refreshed_object.pose = canonical.pose;
    refreshed_object.operation = moveit_msgs::msg::CollisionObject::ADD;
    require(released->processCollisionObjectMsg(refreshed_object), "native admitted recovery geometry refresh failed");
    execution_stage_ = "native recovery refresh";
    apply_controller_scene(*released);
    const auto represented = panda_manipulation_cpp::native_world_pose_projection(canonical);
    std::ostringstream refresh;
    refresh << "{\"admission\":" << recovery_admission_json(fresh_admission)
            << ",\"canonical_pose\":" << recovery_pose_json(canonical)
            << ",\"projected_pose\":" << recovery_pose_json(represented)
            << ",\"readback\":" << execution_events_.back() << '}';
    native_recovery_refresh_ = refresh.str();
    native_recovery_attempt_ = 1;
    reset_recovery_attempt(*released);
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setStepSize(.005);
    cartesian->setMinFraction(1.);
    cartesian->setMaxVelocityScalingFactor(.2);
    cartesian->setMaxAccelerationScalingFactor(.2);
    mtc::Task retreat;
    retreat.setName("native_admitted_recovery_retreat");
    retreat.setRobotModel(released->getRobotModel());
    retreat.setTimeout(computation_budget_ ? std::min(10.,computation_budget_->admit("recovery_retreat_search")) : 10.);
    retreat.add(std::make_unique<mtc::stages::FixedState>("admitted recovery start", released));
    retreat.add(relative("native recovery retreat", "panda_link0", 1., .05, .05, cartesian));
    retreat.init();
    require(retreat.plan(1) && retreat.numSolutions() > 0, "native admitted recovery retreat planning failed");
    std::vector<const mtc::SubTrajectory *> segments;
    collect_segments(*retreat.solutions().front(), segments);
    require(segments.size() == 1 && segments.front()->creator()->name() == "native recovery retreat",
      "native recovery retreat plan contains unexpected stages");
    for (const auto * segment : segments) {
      moveit_msgs::msg::PlanningScene snapshot;
      segment->start()->scene()->getPlanningSceneMsg(snapshot);
      require(panda_manipulation_cpp::payload_phase_errors(snapshot, "READY_WORLD").empty(),
        "native retreat masked released-payload contacts");
      audit_motion(*segment, *segment->start()->scene());
    }
    motion_names_ = {"native recovery retreat"};
    audit_passed_ = true;
    execute_solution(*retreat.solutions().front(), *released, true);
    native_recovery_retreat_ = result_json(false, "admitted collision-checked recovery retreat completed", false, true);
    auto refreshed = segments.back()->end()->scene()->diff();
    refreshed->decoupleParent();
    reset_recovery_attempt(*refreshed);
    mtc::Task retry;
    retry.setName("native_refreshed_failed_lift_recovery");
    retry.setRobotModel(refreshed->getRobotModel());
    retry.setTimeout(computation_budget_ ? computation_budget_->admit("recovery_retry_search") :
      get_parameter("task_timeout_s").as_double());
    retry.setProperty("group", arm);
    retry.setProperty("eef", hand);
    retry.setProperty("ik_frame", tool);
    retry.add(std::make_unique<mtc::stages::FixedState>("fresh measured recovery start", refreshed));
    configure_task(retry);
    retry.init();
    const double planned_at = receipt_clock();
    native_recovery_planned_at_ = planned_at;
    require(retry.plan(1) && retry.numSolutions() > 0, "native refreshed recovery planning failed");
    native_recovery_plan_completed_at_ = receipt_clock();
    planning_elapsed_s_ = receipt_clock() - planned_at;
    solution_count_ = retry.numSolutions();
    audit(*retry.solutions().front(), refreshed->getCurrentState());
    retry.introspection().publishSolution(*retry.solutions().front());
    execute_solution(*retry.solutions().front(), *refreshed);
    native_recovery_completed_ = true;
  }

  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr admission_controller_client_;
  void wait_for_active_controllers(panda_manipulation_cpp::ControllerGate gate=panda_manipulation_cpp::ControllerGate::usual)
  {
    using Gate=panda_manipulation_cpp::ControllerGate;
    if (gate==Gate::preplan) {admission_controller_client_=create_client<controller_manager_msgs::srv::ListControllers>(
        "/controller_manager/list_controllers");}
    auto client=gate==Gate::usual?create_client<controller_manager_msgs::srv::ListControllers>(
        "/controller_manager/list_controllers"):admission_controller_client_;
    require(client!=nullptr,"missing admitted lifecycle client");
    panda_manipulation_cpp::wait_for_controller_readiness(client, []() {return rclcpp::ok();},
      [this,gate](const panda_manipulation_cpp::ControllerReadinessRead & read) {
        std::string event = "{\"event\":\"controller_lifecycle_read\",\"attempt\":" +
          std::to_string(read.attempt) + ",\"outcome\":" + quote(read.outcome) +
          ",\"elapsed_s\":" + std::to_string(read.elapsed_s);
        if (gate!=Gate::usual) {event+=",\"phase\":"+quote(gate==Gate::preplan?"preplan":"predispatch");}
        if (read.pending_removed.has_value()) {
          event += std::string(",\"pending_removed\":") + (*read.pending_removed ? "true" : "false");
        } else {
          event += ",\"controllers\":[";
          bool first = true;
          for (const auto & controller : read.controllers) {
            if (!first) {event += ",";}
            first = false;
            event += "{\"name\":" + quote(controller.first) + ",\"state\":" + quote(controller.second) + "}";
          }
          event += "]";
        }
        execution_events_.push_back(event + "}");
      },gate);
    execution_events_.push_back(gate==Gate::preplan?"{\"event\":\"preplan_controllers_active_verified\"}":
      "{\"event\":\"controllers_active_verified\"}");
  }

  void verify_motion_end(const moveit::core::RobotState & expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    double maximum_arm_error = 0.0;
    double maximum_finger_error = 0.0;
    do {
      const auto measured = wait_for_measured_start();
      maximum_arm_error = maximum_finger_error = 0.0;
      for (std::size_t index = 0; index < measured.positions.size(); ++index) {
        const double delta = std::abs(measured.positions[index] - expected.getVariablePosition(initial_joint_names_[index]));
        auto & maximum = index < 7 ? maximum_arm_error : maximum_finger_error;
        maximum = std::max(maximum, delta);
      }
      if (maximum_arm_error <= 0.03 && maximum_finger_error <= 0.004) {
        execution_events_.push_back("{\"event\":\"measured_endpoint\",\"stage\":" + quote(execution_stage_) +
          ",\"positions\":" + number_array(measured.positions) +
          ",\"header_age_s\":" + std::to_string(measured.header_age_s) +
          ",\"receipt_age_s\":" + std::to_string(initial_receipt_age_s_) +
          (shared_hand_execution_active() ?
          ",\"velocities\":" + number_array(measured.velocities) : "") + "}");
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("measured endpoint failed at " + execution_stage_ +
      ": arm_error=" + std::to_string(maximum_arm_error) + ", finger_error=" + std::to_string(maximum_finger_error));
  }

  bool precise_execution_evidence() const
  {
    return native_hand_cancel_probe_ || payload_contact_policy_ == "shared_payload_contacts_v1";
  }

  void audit_shared_hand(const planning_scene::PlanningScene & scene,
    const std::vector<double> & measured, double target,
    const std::vector<std::vector<double>> * prepared = nullptr)
  {
    const auto samples = prepared ? *prepared : panda_manipulation_cpp::shared_hand_audit_samples(measured, target);
    const auto started = std::chrono::steady_clock::now();
    moveit::core::RobotState state(scene.getCurrentState());
    for (const auto & positions : samples) {
      require(std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() <= 5.0,
        "shared hand collision audit exceeded wall-time budget");
      for (std::size_t index = 0; index < positions.size(); ++index) {
        state.setVariablePosition(initial_joint_names_[index], positions[index]);
      }
      state.update();
      require(state.satisfiesBounds() && !scene.isStateColliding(state),
        "shared hand measured-path collision audit failed at " + execution_stage_);
    }
    std::string raw_samples;
    if (native_hand_cancel_probe_ || native_arm_cancel_probe_ || prepared) {
      raw_samples = ",\"samples\":[";
      for (std::size_t index = 0; index < samples.size(); ++index) {
        if (index) {raw_samples += ',';}
        raw_samples += precise_number_array(samples[index]);
      }
      raw_samples += ']';
    }
    execution_events_.push_back("{\"event\":\"hand_path_audit\",\"stage\":" + quote(execution_stage_) +
      ",\"validated_samples\":" + std::to_string(samples.size()) +
      ",\"measured_positions\":" + (precise_execution_evidence() ? precise_number_array(measured) : number_array(measured)) +
      ",\"target\":" + std::to_string(target) + raw_samples +
      ",\"collision_policy_modified\":false}");
  }

  void record_command(const trajectory_msgs::msg::JointTrajectory & command,
    const std::vector<double> & measured,
    const control_msgs::action::FollowJointTrajectory::Goal * hand_goal = nullptr,
    double header_age_s = 0.0, double receipt_age_s = 0.0,
    const std::vector<double> & measured_velocities = {})
  {
    std::ostringstream event;
    const bool precise = precise_execution_evidence();
    const auto numbers = precise ? precise_number_array : number_array;
    if (precise) {event << std::setprecision(17);}
    event << "{\"event\":\"controller_command\",\"stage\":" << quote(execution_stage_)
          << ",\"joint_names\":" << string_array(command.joint_names)
          << ",\"measured_positions\":" << numbers(measured);
    if (native_recovery_policy_ != "none") {
      event << ",\"commanded_monotonic_s\":" << std::setprecision(17) << receipt_clock()
            << ",\"native_recovery_attempt\":" << native_recovery_attempt_;
    }
    event << ",\"points\":[";
    for (std::size_t index = 0; index < command.points.size(); ++index) {
      if (index) {event << ',';}
      const auto & point = command.points[index];
      event << "{\"positions\":" << numbers(point.positions)
            << ",\"velocities\":" << numbers(point.velocities)
            << ",\"accelerations\":" << numbers(point.accelerations)
            << ",\"effort\":" << numbers(point.effort)
            << ",\"time_from_start_s\":" << (point.time_from_start.sec + point.time_from_start.nanosec * 1e-9) << '}';
    }
    event << ']';
    if (hand_goal && shared_hand_execution_active()) {
      event << ",\"execution_policy\":" << quote(gripper_execution_policy_)
            << ",\"measured_velocities\":" << numbers(measured_velocities)
            << ",\"header_age_s\":" << header_age_s << ",\"receipt_age_s\":" << receipt_age_s
            << ",\"goal_time_tolerance_s\":" << hand_goal->goal_time_tolerance.sec
            << ",\"path_tolerance\":[";
      const auto tolerance_array = [&event](const auto & tolerances) {
          for (std::size_t index = 0; index < tolerances.size(); ++index) {
            if (index) {event << ',';}
            const auto & value = tolerances[index];
            event << "{\"name\":" << quote(value.name) << ",\"position\":" << value.position
                  << ",\"velocity\":" << value.velocity << ",\"acceleration\":" << value.acceleration << '}';
          }
        };
      tolerance_array(hand_goal->path_tolerance);
      event << "],\"goal_tolerance\":[";
      tolerance_array(hand_goal->goal_tolerance);
      event << ']';
    }
    event << '}';
    execution_events_.push_back(event.str());
  }

  using JointState = sensor_msgs::msg::JointState;
  using JointSubscription = rclcpp::Subscription<JointState>;
  using JointIngress = panda_manipulation_cpp::InitialJointIngress;
  using JointWaitClock = std::chrono::steady_clock;

  static std::int64_t joint_stamp_ns(const JointState & message)
  {
    const auto & stamp = message.header.stamp;
    return stamp.sec < 0 || stamp.nanosec >= 1000000000U ? -1 :
           static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }

  static std::int64_t joint_wait_elapsed_ns(JointWaitClock::time_point opened)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(JointWaitClock::now() - opened).count();
  }

  JointSubscription::SharedPtr make_joint_subscription(unsigned lease)
  {
    return create_subscription<JointState>("/joint_states", rclcpp::SensorDataQoS(),
      [this, lease](JointState::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        const auto receipt = joint_ingress_.classify(lease, joint_stamp_ns(*message));
        if (receipt == JointIngress::Receipt::wrong_lease) {
          ++joint_noncurrent_receipts_;
          return;
        }
        if (receipt == JointIngress::Receipt::before_watermark) {
          ++joint_pre_watermark_receipts_;
          return;
        }
        latest_joints_ = std::move(message);
        joint_received_at_ = JointWaitClock::now();
      });
  }

  void try_initial_joint_reenrollment(JointWaitClock::time_point opened)
  {
    initial_joint_check_elapsed_ns_ = joint_wait_elapsed_ns(opened);
    try {
      initial_joint_matched_publishers_ = static_cast<std::int64_t>(joint_subscription_->get_publisher_count());
      const auto publishers = get_publishers_info_by_topic("/joint_states");
      initial_joint_graph_publishers_ = static_cast<std::int64_t>(publishers.size());
      initial_joint_expected_broadcaster_ = publishers.size() == 1 &&
        publishers.front().node_name() == "joint_state_broadcaster" &&
        publishers.front().node_namespace() == "/" &&
        publishers.front().topic_type() == "sensor_msgs/msg/JointState" &&
        publishers.front().qos_profile().get_rmw_qos_profile().reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE;
      if (!initial_joint_expected_broadcaster_) {
        initial_joint_transition_ = "no_unique_expected_broadcaster";
        return;
      }
      if (joint_wait_elapsed_ns(opened) >= JointIngress::deadline_ns || now().nanoseconds() <= 0) {
        initial_joint_transition_ = "clock_or_deadline_refused";
        return;
      }
      {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        if (latest_joints_) {
          initial_joint_transition_ = "primary_arrived";
          return;
        }
      }
      auto prepared = make_joint_subscription(joint_ingress_.lease() + 1);
      JointSubscription::SharedPtr retiring;
      {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        const auto watermark = now().nanoseconds();
        const auto elapsed = joint_wait_elapsed_ns(opened);
        if (!joint_ingress_.activate(elapsed, watermark, bool(latest_joints_), publishers.size(),
          initial_joint_expected_broadcaster_))
        {
          initial_joint_transition_ = latest_joints_ ? "primary_arrived" : "clock_or_deadline_refused";
          return;
        }
        retiring = std::move(joint_subscription_);
        joint_subscription_ = std::move(prepared);
        initial_joint_activation_elapsed_ns_ = elapsed;
        initial_joint_transition_ = "reenrolled";
      }
    } catch (const std::exception & error) {
      initial_joint_transition_ = "transport_check_failed";
      initial_joint_transport_error_ = error.what();
    }
  }

  panda_manipulation_cpp::MeasuredStartState wait_for_measured_start(
    JointState::ConstSharedPtr * original=nullptr, bool allow_reenrollment=false)
  {
    const double timeout = get_parameter("joint_state_wait_timeout_s").as_double();
    require(!shared_hand_execution_active() || timeout == 10.0,
      "shared hand snapshot wait budget differs from 10 seconds");
    const double max_age = get_parameter("joint_state_max_age_s").as_double();
    require(std::isfinite(timeout) && timeout > 0.0 && timeout <= 30.0,
      "invalid joint state wait timeout");
    require(std::isfinite(max_age) && max_age > 0.0 && max_age <= 1.0,
      "invalid joint state maximum age");
    maximum_joint_state_age_s_ = max_age;
    const auto opened = JointWaitClock::now();
    const auto deadline = opened + std::chrono::duration<double>(timeout);
    if (allow_reenrollment) {
      require(timeout == 10.0 && joint_subscription_, "initial joint re-enrollment requires the original 10 second window");
      initial_joint_ingress_enabled_ = true;
    }
    std::string rejection = "/joint_states unavailable";
    while (rclcpp::ok() && JointWaitClock::now() < deadline) {
      bool inspect_transport = false;
      {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        if (latest_joints_) {
          try {
            const double receipt_age = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - joint_received_at_).count();
            require(receipt_age <= max_age, "joint state receipt is stale");
            auto measured = panda_manipulation_cpp::validate_measured_start_state(
              *latest_joints_, now().seconds(), max_age);
            if (allow_reenrollment) {
              const auto elapsed = joint_wait_elapsed_ns(opened);
              require(elapsed < JointIngress::deadline_ns, "first measured joint sample exceeded original deadline");
              initial_joint_accepted_elapsed_ns_ = elapsed;
              initial_joint_accepted_stamp_ns_ = joint_stamp_ns(*latest_joints_);
            }
            initial_receipt_age_s_ = receipt_age;
            if (original) {*original=latest_joints_;}
            return measured;
          } catch (const std::exception & error) {
            rejection = error.what();
          }
        } else if (allow_reenrollment) {
          inspect_transport = joint_ingress_.begin_check(joint_wait_elapsed_ns(opened), false);
        }
      }
      if (inspect_transport) {try_initial_joint_reenrollment(opened);}
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("measured start rejected: " + rejection);
  }

  void configure_scene(planning_scene::PlanningScene & scene)
  {
    const auto ids = get_parameter("scene_object_ids").as_string_array();
    const auto dimensions = get_parameter("scene_dimensions").as_double_array();
    const auto positions = get_parameter("scene_positions").as_double_array();
    require(!ids.empty() && dimensions.size() == 3 * ids.size() &&
      positions.size() == dimensions.size(), "invalid shared scene arrays");
    require(scene_profile_ != "baseline" || ids.size() == 3, "invalid baseline object count");
    require(std::set<std::string>(ids.begin(), ids.end()).size() == ids.size(), "duplicate scene ids");
    const auto frame = get_parameter("scene_frame").as_string();
    require(frame == "panda_link0", "scene frame must be panda_link0");
    robot_model_frame_ = scene.getRobotModel()->getModelFrame();
    const auto base_transform = scene.getFrameTransform(frame);
    require((base_transform.linear() - Eigen::Matrix3d::Identity()).norm() < 1e-8,
      "rotated Panda base is not supported");
    std::vector<double> base_translation = {
      base_transform.translation().x(), base_transform.translation().y(), base_transform.translation().z(),
    };
    if (scene_profile_ == "gazebo_world") {
      require(robot_model_frame_ == "world", "Gazebo robot model must be world-mounted");
      const auto expected_base = get_parameter("expected_base_translation_world").as_double_array();
      require(expected_base.size() == 3, "invalid expected mounting translation");
      for (std::size_t axis = 0; axis < 3; ++axis) {
        require(std::isfinite(expected_base[axis]) &&
          std::abs(expected_base[axis] - base_translation[axis]) < 1e-8,
          "robot mounting does not match imported SDF coordinates");
      }
    }
    std::ostringstream geometry;
    geometry << "{\"frame_id\":" << quote(frame) << ",\"base_translation_world\":"
             << number_array(base_translation) << ",\"boxes\":[";
    for (std::size_t index = 0; index < ids.size(); ++index) {
      moveit_msgs::msg::CollisionObject object;
      object.header.frame_id = frame;
      object.id = ids[index];
      object.operation = moveit_msgs::msg::CollisionObject::ADD;
      shape_msgs::msg::SolidPrimitive shape;
      shape.type = shape_msgs::msg::SolidPrimitive::BOX;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const double size = dimensions[3 * index + axis];
        require(std::isfinite(size) && size > 0.0 &&
          std::isfinite(positions[3 * index + axis]), "non-finite scene geometry");
        shape.dimensions.push_back(size);
      }
      object.pose.orientation.w = 1.0;
      object.pose.position.x = positions[3 * index];
      object.pose.position.y = positions[3 * index + 1];
      object.pose.position.z = positions[3 * index + 2];
      object.primitives.push_back(shape);
      geometry_msgs::msg::Pose origin;
      origin.orientation.w = 1.0;
      object.primitive_poses.push_back(origin);
      require(scene.processCollisionObjectMsg(object), "scene object rejected: " + object.id);
      const auto loaded = scene.getWorld()->getObject(object.id);
      require(loaded && loaded->shapes_.size() == 1 &&
        loaded->shapes_[0]->type == shapes::BOX, "loaded box shape differs from input");
      const auto * loaded_box = static_cast<const shapes::Box *>(loaded->shapes_[0].get());
      for (std::size_t axis = 0; axis < 3; ++axis) {
        require(std::abs(loaded_box->size[axis] - shape.dimensions[axis]) < 1e-8,
          "loaded box dimensions differ from input");
      }
      Eigen::Isometry3d expected_pose = base_transform;
      expected_pose.translate(Eigen::Vector3d(object.pose.position.x,
        object.pose.position.y, object.pose.position.z));
      require((loaded->global_shape_poses_.at(0).matrix() - expected_pose.matrix()).norm() < 1e-8,
        "loaded box pose differs from imported world");
      if (index > 0) {geometry << ',';}
      geometry << "{\"id\":" << quote(object.id) << ",\"size\":"
               << number_array(std::vector<double>(shape.dimensions.begin(), shape.dimensions.end()))
               << ",\"pose_xyz\":" << number_array(std::vector<double>{
          object.pose.position.x, object.pose.position.y, object.pose.position.z}) << '}';
    }
    geometry << "],\"planes\":[";
    if (scene_profile_ == "gazebo_world") {
      const auto plane_ids = get_parameter("scene_plane_ids").as_string_array();
      const auto coefficients = get_parameter("scene_plane_coefficients").as_double_array();
      const auto plane_positions = get_parameter("scene_plane_positions").as_double_array();
      require(!plane_ids.empty() && coefficients.size() == 4 * plane_ids.size() &&
        plane_positions.size() == 3 * plane_ids.size(), "invalid plane arrays");
      std::set<std::string> unique_ids(ids.begin(), ids.end());
      for (std::size_t index = 0; index < plane_ids.size(); ++index) {
        require(unique_ids.insert(plane_ids[index]).second, "duplicate plane id");
        moveit_msgs::msg::CollisionObject object;
        object.id = plane_ids[index];
        object.header.frame_id = frame;
        object.operation = moveit_msgs::msg::CollisionObject::ADD;
        object.pose.orientation.w = 1.0;
        for (std::size_t axis = 0; axis < 3; ++axis) {
          require(std::isfinite(plane_positions[3 * index + axis]), "non-finite plane position");
        }
        object.pose.position.x = plane_positions[3 * index];
        object.pose.position.y = plane_positions[3 * index + 1];
        object.pose.position.z = plane_positions[3 * index + 2];
        shape_msgs::msg::Plane plane;
        for (std::size_t axis = 0; axis < 4; ++axis) {
          require(std::isfinite(coefficients[4 * index + axis]), "non-finite plane coefficient");
          plane.coef[axis] = coefficients[4 * index + axis];
        }
        require(std::abs(plane.coef[0] * plane.coef[0] + plane.coef[1] * plane.coef[1] +
          plane.coef[2] * plane.coef[2] - 1.0) < 1e-8, "plane normal must be normalized");
        require(plane.coef[3] == 0.0, "use a local zero-offset plane and explicit pose");
        object.planes.push_back(plane);
        geometry_msgs::msg::Pose origin;
        origin.orientation.w = 1.0;
        object.plane_poses.push_back(origin);
        require(scene.processCollisionObjectMsg(object), "scene plane rejected: " + object.id);
        const auto loaded = scene.getWorld()->getObject(object.id);
        require(loaded && loaded->shapes_.size() == 1 &&
          loaded->shapes_[0]->type == shapes::PLANE, "loaded plane shape differs from input");
        Eigen::Isometry3d expected_pose = base_transform;
        expected_pose.translate(Eigen::Vector3d(object.pose.position.x,
          object.pose.position.y, object.pose.position.z));
        require((loaded->global_shape_poses_.at(0).matrix() - expected_pose.matrix()).norm() < 1e-8,
          "loaded plane pose differs from imported world");
        const auto fcl_geometry = collision_detection::createCollisionGeometry(
          loaded->shapes_[0], loaded.get());
        require(fcl_geometry != nullptr, "plane FCL geometry was not created");
        fcl::CollisionObjectd fcl_plane(fcl_geometry->collision_geometry_, expected_pose);
        for (const double distance : {-0.05, -0.005, 0.005, 0.05}) {
          Eigen::Isometry3d probe_pose = expected_pose;
          probe_pose.translate(Eigen::Vector3d(plane.coef[0], plane.coef[1], plane.coef[2]) * distance);
          fcl::CollisionObjectd probe(std::make_shared<fcl::Sphered>(0.01), probe_pose);
          fcl::CollisionResultd probe_result;
          fcl::collide(&fcl_plane, &probe, fcl::CollisionRequestd(), probe_result);
          require(probe_result.isCollision() == (std::abs(distance) < 0.01),
            "plane above/below/intersection probe failed");
          ++plane_probe_count_;
        }
        if (index > 0) {geometry << ',';}
        geometry << "{\"id\":" << quote(object.id) << ",\"coefficients\":"
                 << number_array(std::vector<double>(plane.coef.begin(), plane.coef.end()))
                 << ",\"pose_xyz\":" << number_array(std::vector<double>{
            object.pose.position.x, object.pose.position.y, object.pose.position.z}) << '}';
      }
    }
    geometry << "],\"mounting_contacts\":[";
    if (scene_profile_ == "gazebo_world") {
      require(scene.getWorld()->hasObject("robot_pedestal"), "robot mounting pedestal is missing");
      const auto pedestal = std::find(ids.begin(), ids.end(), "robot_pedestal");
      require(pedestal != ids.end(), "mounting pedestal must be a box");
      const auto pedestal_index = pedestal - ids.begin();
      require(std::abs(positions[3 * pedestal_index + 2] + dimensions[3 * pedestal_index + 2] / 2) < 1e-8,
        "pedestal top does not match Panda mounting plane");
      scene.getAllowedCollisionMatrixNonConst().setEntry("robot_pedestal", "panda_link0", true);
      geometry << "{\"object\":\"robot_pedestal\",\"link\":\"panda_link0\"}";
    }
    geometry << "]}";
    scene_geometry_json_ = geometry.str();
    geometry_audit_passed_ = true;
    require(scene.getWorld()->hasObject(payload) && scene.getWorld()->hasObject(support) &&
      scene.getWorld()->hasObject("obstacle_block"), "shared scene ids are incomplete");
    scene_object_count_ = scene.getWorld()->size();
    initial_payload_position_ = scene.getFrameTransform(payload).translation();
    const auto place = get_parameter("place_position").as_double_array();
    require(place.size() == 3, "place_position must contain XYZ");
    for (const double value : place) {require(std::isfinite(value), "invalid place position");}
    place_position_ = Eigen::Vector3d(place[0], place[1], place[2]);
    place_world_position_ = base_transform * place_position_;
  }

  std::unique_ptr<mtc::stages::MoveRelative> relative(
    const std::string & name, const std::string & frame, double sign,
    double minimum, double maximum, const mtc::solvers::CartesianPathPtr & solver)
  {
    auto stage = std::make_unique<mtc::stages::MoveRelative>(name, solver);
    stage->setGroup(arm);
    stage->setIKFrame(tool);
    stage->setMinMaxDistance(minimum, maximum);
    geometry_msgs::msg::Vector3Stamped direction;
    direction.header.frame_id = frame;
    direction.vector.z = sign;
    stage->setDirection(direction);
    return stage;
  }

  std::unique_ptr<mtc::stages::ComputeIK> grasp_ik(
    mtc::Stage * monitored, double pitch_deg)
  {
    auto grasp = std::make_unique<mtc::stages::GenerateGraspPose>("sample grasp yaw");
    grasp->setEndEffector(hand);
    grasp->setObject(payload);
    grasp->setPreGraspPose("open");
    grasp->setAngleDelta(scene_profile_ == "gazebo_world" ?
      0.7853981633974483 : 1.5707963267948966);
    grasp->setMonitoredStage(monitored);
    auto ik = std::make_unique<mtc::stages::ComputeIK>(
      "grasp IK pitch " + std::to_string(pitch_deg), std::move(grasp));
    ik->setGroup(arm);
    ik->setEndEffector(hand);
    ik->setMaxIKSolutions(scene_profile_ == "gazebo_world" ? 12 : 8);
    ik->setMinSolutionDistance(scene_profile_ == "gazebo_world" ? 0.2 : 0.5);
    Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
    // Keep palm clearance; tilt alternatives change approach, not the object goal.
    tcp.translation().z() = 0.115;
    tcp.linear() = (
      Eigen::AngleAxisd(3.141592653589793, Eigen::Vector3d::UnitX()) *
      Eigen::AngleAxisd(pitch_deg * 3.141592653589793 / 180.0, Eigen::Vector3d::UnitY())
    ).toRotationMatrix();
    ik->setIKFrame(tcp, tool);
    ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
    return ik;
  }

  std::shared_ptr<mtc::solvers::PipelinePlanner> make_sampling_planner(const std::string & context)
  {
    panda_manipulation_cpp::AuditedMtcPipelinePlanner::Audit audit;
    if (execute_task_ && payload_contact_policy_ != "legacy") {
      audit = [this](const panda_manipulation_cpp::OmplResponseTiming & timing, double group_fraction) {
        if (ompl_timing_reported_) {return;}
        RCLCPP_INFO(get_logger(),
          "PANDA_NATIVE_MTC_OMPL_RESPONSE_TIMING {\"policy\":\"%s\",\"path_tolerance\":%.12g,"
          "\"resample_dt\":%.12g,\"min_angle_change\":%.12g,\"pre_validation\":true,\"post_validation\":true,"
          "\"longest_valid_segment_fraction\":%.12g,\"planner_manager_group_fraction\":%.12g,\"display\":%s}",
          panda_manipulation_cpp::ompl_response_timing_policy, timing.path_tolerance, timing.resample_dt,
          timing.min_angle_change, timing.edge_fraction, group_fraction, timing.display ? "true" : "false");
        ompl_timing_reported_ = true;
      };
    }
    if (numeric_limits_policy_=="none") {
      return std::make_shared<panda_manipulation_cpp::AuditedMtcPipelinePlanner>(
        shared_from_this(), planner_id_, std::move(audit));
    }
    return std::make_shared<panda_manipulation_cpp::NumericPipelinePlanner>(shared_from_this(),planner_id_,
      [this](){return computation_budget_->check();},
      [this,context](double limit,double remaining,unsigned attempts,double velocity,double acceleration) {
        require(numeric_planning_calls_.size()<1024,"numeric planning evidence capacity exceeded");
        std::ostringstream out;out << std::setprecision(17) << "{\"sequence\":" << numeric_planning_calls_.size()+1
          << ",\"context\":" << quote(context) << ",\"group\":\"panda_arm\",\"planner_id\":" << quote(planner_id_)
          << ",\"planning_attempts\":" << attempts << ",\"effective_timeout_s\":" << limit
          << ",\"remaining_before_s\":" << remaining << ",\"monotonic_s\":" << computation_budget_->last_observed_monotonic_s()
          << ",\"velocity_scaling\":" << velocity << ",\"acceleration_scaling\":" << acceleration << '}';
        numeric_planning_calls_.push_back(out.str());
      },std::move(audit));
  }

  void configure_task(mtc::Task & task)
  {
    grasp_selection_costs_.clear();
    grasp_selection_selected_cost_verified_=false;
    auto sampling = make_sampling_planner(native_recovery_attempt_ ? "recovery_retry" : "nominal");
    auto interpolation = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    if (execute_task_) {
      sampling->setMaxVelocityScalingFactor(0.15);
      sampling->setMaxAccelerationScalingFactor(0.15);
      interpolation->setMaxVelocityScalingFactor(0.15);
      interpolation->setMaxAccelerationScalingFactor(0.15);
    }
    cartesian->setStepSize(0.005);
    cartesian->setMinFraction(1.0);
    cartesian->setMaxVelocityScalingFactor(0.2);
    cartesian->setMaxAccelerationScalingFactor(0.2);

    auto open = std::make_unique<mtc::stages::MoveTo>(required_motions[0], interpolation);
    open->setGroup(hand);
    open->setGoal("open");
    if (gripper_command_policy_ == "shared_hand_goals_v1") {
      open->setGoal(std::map<std::string, double>{{"panda_finger_joint1", gripper_open_position_}});
    }
    mtc::Stage * open_stage = open.get();
    task.add(std::move(open));

    auto connect_pick = std::make_unique<mtc::stages::Connect>(required_motions[1],
      mtc::stages::Connect::GroupPlannerVector{{arm, sampling}});
    connect_pick->setTimeout(numeric_limits_policy_=="none" ? 10. : 5.);
    task.add(std::move(connect_pick));
    auto pick = std::make_unique<mtc::SerialContainer>("pick");
    auto contact = std::make_unique<mtc::stages::ModifyPlanningScene>("allow finger contact");
    contact->allowCollisions(std::vector<std::string>{payload}, fingers, true);
    if (payload_contact_policy_ == "shared_payload_contacts_v1") {pick->add(std::move(contact));}
    auto approach_motion = relative(required_motions[2], tool, 1.0,
      task_geometry_policy_ == "legacy" ? .06 : .08, .08, cartesian);
    if (native_centered_) {
      geometry_msgs::msg::Vector3Stamped direction; direction.header.frame_id="panda_link0";
      const auto axis=panda_manipulation_cpp::outside_approach_axis(stock_pitch_);
      direction.vector.x=axis.x();direction.vector.z=axis.z();approach_motion->setDirection(direction);
    }
    mtc::Stage::pointer approach=std::move(approach_motion);
    if (payload_contact_policy_ == "shared_payload_contacts_v1") {
      approach = std::make_unique<panda_manipulation_cpp::PlannedOpenApproachFilter>(
        std::move(approach), [this](const auto & check, const auto & segment) {
          record_native_preclose(check, segment, "planning_filter");
        });
    }
    pick->add(std::move(approach));

    if (native_centered_) {
      const auto pose=panda_manipulation_cpp::centered_stock_hand(get_parameter("stock_support_vertex_z").as_double(),
        get_parameter("stock_palm_support_z").as_double(),stock_pitch_);
      pick->add(outside_generator(pose,open_stage,false));
    } else if (grasp_candidate_policy_ == "shared_palm_v1") {
      auto alternatives = std::make_unique<mtc::Alternatives>("shared object-frame palm candidates");
      for (std::size_t index = 0; index < shared_grasp_poses_.size(); ++index) {
        auto generator = std::make_unique<mtc::stages::GeneratePose>(shared_grasp_ids_[index]);
        double bias=0.;
        if (grasp_selection_policy_!="none") {
          bias=panda_manipulation_cpp::grasp_pose_bias(shared_grasp_poses_[index].pose.orientation).cost;
          mtc::CostTermConstPtr term=std::make_shared<mtc::cost::Constant>(bias);
          generator->setCostTerm(term);
        }
        grasp_selection_costs_.push_back(bias);
        generator->setPose(shared_grasp_poses_[index]);
        generator->setMonitoredStage(open_stage);
        mtc::Stage::pointer generated = std::move(generator);
        if (payload_contact_policy_ == "shared_payload_contacts_v1") {
          generated = std::make_unique<panda_manipulation_cpp::ContactPhaseGenerator>(
            std::move(generated), "APPROACH_WORLD");
        }
        auto ik = std::make_unique<mtc::stages::ComputeIK>(
          "shared grasp IK " + shared_grasp_ids_[index], std::move(generated));
        ik->setGroup(arm);
        ik->setEndEffector(hand);
        ik->setMaxIKSolutions(12);
        ik->setMinSolutionDistance(0.2);
        ik->setIKFrame(tool);
        ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        alternatives->add(std::move(ik));
      }
      pick->add(std::move(alternatives));
    } else if (scene_profile_ == "gazebo_world") {
      auto alternatives = std::make_unique<mtc::Alternatives>("bounded grasp pitch families");
      for (const double pitch : {0.0, -20.0, 20.0, -35.0, 35.0}) {
        alternatives->add(grasp_ik(open_stage, pitch));
      }
      pick->add(std::move(alternatives));
    } else {
      pick->add(grasp_ik(open_stage, 0.0));
    }

    if (contact) {pick->add(std::move(contact));}
    auto close = std::make_unique<mtc::stages::MoveTo>(required_motions[3], interpolation);
    close->setGroup(hand);
    close->setGoal(std::map<std::string, double>{{"panda_finger_joint1", 0.024}});
    pick->add(std::move(close));
    auto attach = std::make_unique<mtc::stages::ModifyPlanningScene>("attach payload");
    attach->attachObject(payload, tool);
    attach->allowCollisions(payload, support, true);
    pick->add(std::move(attach));
    if (native_lift_probe_policy_ != "none") {
      pick->add(relative("cartesian_grasp_probe", "panda_link0", 1.0, .03, .03, cartesian));
    }
    pick->add(relative(required_motions[4], "panda_link0", 1.0,
      task_geometry_policy_ == "legacy" ? .08 : .09, task_geometry_policy_ == "legacy" ? .10 : .09, cartesian));
    auto clear_support = std::make_unique<mtc::stages::ModifyPlanningScene>("clear support contact");
    clear_support->allowCollisions(payload, support, false);
    pick->add(std::move(clear_support));
    mtc::Stage * picked = pick.get();
    task.add(std::move(pick));

    configure_place_tail(task, picked, sampling, interpolation, cartesian);
  }

  void configure_place_tail(mtc::Task & task, mtc::Stage * picked,
    const std::shared_ptr<mtc::solvers::PipelinePlanner> & sampling,
    const std::shared_ptr<mtc::solvers::JointInterpolationPlanner> & interpolation,
    const mtc::solvers::CartesianPathPtr & cartesian,bool calibrated=false)
  {
    auto transfer = std::make_unique<mtc::stages::Connect>(required_motions[5],
      mtc::stages::Connect::GroupPlannerVector{{arm, sampling}});
    transfer->setTimeout(numeric_limits_policy_=="none" ? 10. : 5.);
    if (native_transfer_wall_fit_profile_!="none") {
      mtc::CostTermConstPtr fit = std::make_shared<mtc::LambdaCostTerm>(
        mtc::LambdaCostTerm::SubTrajectorySignature{[this](const mtc::SubTrajectory & candidate, std::string & comment) {
          computation_budget_->check();
          ++native_transfer_wall_fit_checked_;
          bool fits=false;
          try {
            require(candidate.trajectory()!=nullptr, "missing transfer trajectory");
            robot_trajectory::RobotTrajectory timed(*candidate.trajectory(),true);
            const auto report=panda_manipulation_cpp::apply_shared_arm_timing(timed,"ATTACHED_TRANSFER");
            fits=panda_manipulation_cpp::native_transfer_fits_wall_deadline(report.duration_s);
            if (!fits) {
              comment="retimed transfer cannot fit the existing wall deadline at the registered simulation pace";
            }
          } catch (const std::exception & error) {
            comment=error.what();
          }
          computation_budget_->check();
          if (fits) {return candidate.cost();}
          ++native_transfer_wall_fit_rejected_;
          return std::numeric_limits<double>::infinity();
        }});
      transfer->setCostTerm(fit);
    }
    task.add(std::move(transfer));
    auto place = std::make_unique<mtc::SerialContainer>("place");
    auto place_contact = std::make_unique<mtc::stages::ModifyPlanningScene>("allow place support contact");
    place_contact->allowCollisions(payload, support, true);
    place->add(std::move(place_contact));
    place->add(relative(required_motions[6], "panda_link0", -1.0,
      task_geometry_policy_ == "legacy" ? .08 : .12, task_geometry_policy_ == "legacy" ? .10 : .12, cartesian));
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "panda_link0";
    pose.pose.orientation.w = 1.0;
    pose.pose.position.x = place_position_.x();
    pose.pose.position.y = place_position_.y();
    pose.pose.position.z = place_position_.z();
    if (native_centered_) {place->add(outside_generator(pose,picked,true,native_clear_palm_ && !calibrated));}
    else {
    auto goal = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
    goal->setObject(payload);
    goal->setMonitoredStage(picked);
    goal->setPose(pose);
    mtc::Stage::pointer generated_place = std::move(goal);
    if (payload_contact_policy_ == "shared_payload_contacts_v1") {
      generated_place = std::make_unique<panda_manipulation_cpp::ContactPhaseGenerator>(
        std::move(generated_place), "ATTACHED_DESCENT");
    }
    auto place_ik = std::make_unique<mtc::stages::ComputeIK>("place IK", std::move(generated_place));
    place_ik->setGroup(arm);
    place_ik->setEndEffector(hand);
    place_ik->setMaxIKSolutions(scene_profile_ == "gazebo_world" ? 16 : 4);
    // GeneratePlacePose supplies the attached-object frame, not the palm frame.
    place_ik->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose", "ik_frame"});
    place->add(std::move(place_ik));
    }
    auto release = std::make_unique<mtc::stages::MoveTo>(required_motions[7], interpolation);
    release->setGroup(hand);
    release->setGoal("open");
    if (gripper_command_policy_ == "shared_hand_goals_v1") {
      release->setGoal(std::map<std::string, double>{{"panda_finger_joint1", gripper_open_position_}});
    }
    place->add(std::move(release));
    auto detach = std::make_unique<mtc::stages::ModifyPlanningScene>("detach payload");
    detach->detachObject(payload, tool);
    place->add(std::move(detach));
    auto clear_hand = std::make_unique<mtc::stages::ModifyPlanningScene>("clear finger contact");
    clear_hand->allowCollisions(std::vector<std::string>{payload}, fingers, false);
    clear_hand->allowCollisions(payload, support, false);
    if (payload_contact_policy_ == "legacy") {place->add(std::move(clear_hand));}
    place->add(relative(required_motions[8], task_geometry_policy_ == "legacy" ? tool : "panda_link0",
      task_geometry_policy_ == "legacy" ? -1. : 1., task_geometry_policy_ == "legacy" ? .06 : .12,
      task_geometry_policy_ == "legacy" ? .08 : .12, cartesian));
    if (clear_hand) {place->add(std::move(clear_hand));}
    task.add(std::move(place));
    auto return_home = std::make_unique<mtc::stages::MoveTo>(required_motions[9], sampling);
    return_home->setGroup(arm);
    return_home->setTimeout(numeric_limits_policy_=="none" ? 10. : 5.);
    std::map<std::string, double> home_goal;
    const auto names = task.getRobotModel()->getJointModelGroup(arm)->getVariableNames();
    require(names.size() == home.size(), "invalid Panda home group");
    for (std::size_t joint = 0; joint < home.size(); ++joint) {
      home_goal[names[joint]] = home[joint];
    }
    return_home->setGoal(home_goal);
    task.add(std::move(return_home));
  }

  void audit(const mtc::SolutionBase & solution, const moveit::core::RobotState & initial, bool suffix = false)
  {
    std::vector<const mtc::SubTrajectory *> segments;
    collect_segments(solution, segments);
    moveit::core::RobotState previous(initial);
    bool attached = suffix;
    std::string contact_phase = suffix ? "ATTACHED_LIFT" : "READY_WORLD";
    for (const auto * segment : segments) {
      const auto & name = segment->creator()->name();
      const auto & from = *segment->start()->scene();
      const auto & to = *segment->end()->scene();
      if (payload_contact_policy_ == "shared_payload_contacts_v1") {
        moveit_msgs::msg::PlanningScene snapshot;
        from.getPlanningSceneMsg(snapshot);
        require(panda_manipulation_cpp::payload_phase_errors(snapshot, contact_phase).empty(),
          "shared payload start-phase audit failed: " + name);
        contact_phase = panda_manipulation_cpp::payload_phase_after(name, contact_phase);
        to.getPlanningSceneMsg(snapshot);
        require(panda_manipulation_cpp::payload_phase_errors(snapshot, contact_phase).empty(),
          "shared payload end-phase audit failed: " + name);
      }
      const bool motion = segment->trajectory() && segment->trajectory()->getWayPointCount() > 0;
      std::optional<robot_trajectory::RobotTrajectory> open_hold;
      if (motion && native_recovery_attempt_ == 1 && name == "open gripper" &&
        native_recovery_policy_ == "native_failed_lift_recovery_v1" &&
        gripper_execution_policy_ == "shared_hand_execution_v1" && segment->trajectory()->getWayPointCount() == 1)
      {
        // MTC solutions stay immutable; the shared hand adapter still executes its audited waveform.
        open_hold.emplace(*segment->trajectory());
        native_recovery_open_hold_expanded_ = panda_manipulation_cpp::expand_recovery_open_hold(
          *open_hold, from.getCurrentState(), to.getCurrentState());
      }
      const auto * audited = open_hold ? &*open_hold : segment->trajectory().get();
      const auto & start = motion ? audited->getFirstWayPoint() : from.getCurrentState();
      check_continuity(previous, start, name);
      if (motion) {
        audit_motion(*segment, from, open_hold ? &*open_hold : nullptr);
        if (payload_contact_policy_ == "shared_payload_contacts_v1" && name == "approach object") {
          const auto check = panda_manipulation_cpp::check_planned_open_approach(from, *segment->trajectory());
          record_native_preclose(check, *segment, "planned_audit");
          require(check.valid, "selected native planned-open admission failed: " + check.reason);
        }
        if (scene_profile_ == "gazebo_world" && name == "move to place") {
          audit_direct_transfer(*segment, from);
        }
        previous = audited->getLastWayPoint();
        motion_names_.push_back(name);
        if (native_centered_ && (name=="approach object" || name=="lower object")) {
          const bool release=name=="lower object";
          const auto & state=audited->getLastWayPoint();
          const auto found=std::find_if(outside_rows_.begin(),outside_rows_.end(),[&](const auto & r){
            if (!r.clear || !r.matched || r.release!=release ||
                (native_clear_palm_ && release && r.nominal_open_check==suffix)) {return false;}
            for (int j=0;j<7;++j) {
              if (std::abs(r.proposal.joints[j]-state.getVariablePosition("panda_joint"+std::to_string(j+1)))>.001) {return false;}
            }
            return true;
          });
          require(found!=outside_rows_.end(),"native segment endpoint differs from generated IK branches");
          const std::string id=(stock_pitch_?"outside_stock_pivot40_v1_w":native_clear_palm_?"outside_stock_palm_clearance_v1_w":"outside_stock_axis_center_v1_w")+
            std::to_string(found->proposal.wrist_index)+"_b"+std::to_string(found->proposal.branch);
          if (!release) {shared_grasp_selected_id_=id;shared_grasp_endpoint_verified_=true;}
          else {outside_release_id_=id;if (!suffix){outside_nominal_release_id_=id;}}
        } else if (grasp_candidate_policy_ == "shared_palm_v1" && name == "approach object") {
          const Eigen::Isometry3d actual = from.getFrameTransform(payload).inverse() *
            previous.getGlobalLinkTransform(tool);
          for (std::size_t index = 0; index < shared_grasp_poses_.size(); ++index) {
            const auto & pose = shared_grasp_poses_[index].pose;
            const Eigen::Quaterniond rotation(pose.orientation.w, pose.orientation.x,
              pose.orientation.y, pose.orientation.z);
            const double position_error = (actual.translation() -
              Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z)).norm();
            const double angle_error = Eigen::AngleAxisd(
              actual.rotation().transpose() * rotation.toRotationMatrix()).angle();
            if (position_error <= 0.001 && angle_error <= 0.01) {
              shared_grasp_selected_id_ = shared_grasp_ids_[index];
              grasp_selection_selected_cost_=grasp_selection_costs_.at(index);
              shared_grasp_endpoint_verified_ = true;
              break;
            }
          }
          require(shared_grasp_endpoint_verified_, "approach endpoint differs from shared candidates");
        }
        const bool carries = previous.hasAttachedBody(payload);
        require(carries == attached, "unexpected payload state during motion: " + name);
        if (carries) {++attached_motion_count_;}
        if (name == "lift object") {
          planned_lift_m_ = previous.getAttachedBody(payload)->getGlobalPose().translation().z() -
            initial_payload_position_.z();
          require(planned_lift_m_ >= 0.079, "planned payload lift is incomplete");
        }
        if (name == "close gripper" || name == "release gripper" || name == "open gripper") {
          const double expected = name == "close gripper" ? 0.024 : gripper_open_position_;
          for (const auto & joint : {"panda_finger_joint1", "panda_finger_joint2"}) {
            require(std::abs(previous.getVariablePosition(joint) - expected) <= 0.0001,
              "finger target was not reached: " + name);
          }
          ++gripper_motion_count_;
        }
      } else {
        check_continuity(from.getCurrentState(), to.getCurrentState(), name);
        previous = to.getCurrentState();
        require(previous.satisfiesBounds() && !to.isStateColliding(previous),
          "scene-transition collision/bounds audit failed: " + name);
        if (name == "attach payload" || name == "detach payload") {
          const bool expected = name == "attach payload";
          require(from.getCurrentState().hasAttachedBody(payload) != expected &&
            to.getCurrentState().hasAttachedBody(payload) == expected &&
            to.getWorld()->hasObject(payload) != expected, "invalid payload scene transition");
          require((from.getFrameTransform(payload).matrix() -
            to.getFrameTransform(payload).matrix()).norm() < 1e-5, "payload jumped at attach/detach");
          attached = expected;
          scene_events_.push_back(name);
        }
        // Contact exceptions must never disable payload/arm or payload/obstacle checks.
        for (const auto & link : previous.getRobotModel()->getLinkModelNames()) {
          if (std::find(fingers.begin(), fingers.end(), link) == fingers.end()) {
            require(!allowed(to, payload, link), "overbroad payload collision permission: " + link);
          }
        }
        require(!allowed(to, payload, "obstacle_block"), "payload/obstacle collision is disabled");
        if (scene_profile_ == "gazebo_world") {
          const auto world_objects = to.getWorld()->getObjectIds();
          for (const auto & object : world_objects) {
            if (object != payload && object != support) {
              require(!allowed(to, payload, object), "payload/environment collision is disabled");
            }
          }
        }
      }
    }
    const auto expected_motions = suffix ? std::vector<std::string>(required_motions.begin() + 4, required_motions.end()) :
      panda_manipulation_cpp::native_probe_motions(required_motions, native_lift_probe_policy_ != "none");
    require(motion_names_ == expected_motions,
      "complete ordered motion chain is missing");
    require(scene_events_ == (suffix ? std::vector<std::string>{"detach payload"} :
      std::vector<std::string>{"attach payload", "detach payload"}),
      "payload attach/detach sequence is incomplete");
    const std::size_t probe_count = native_lift_probe_policy_ == "none" ? 0 : 1;
    require(attached_motion_count_ == (suffix ? 4 : 4 + probe_count) &&
      gripper_motion_count_ == (suffix ? 1 : 3) && cartesian_motion_count_ == (suffix ? 3 : 4 + probe_count),
      "manipulation audit coverage is incomplete");
    require(!attached, "payload remained attached at task end");
    const auto & final_scene = *segments.back()->end()->scene();
    place_error_m_ = (final_scene.getFrameTransform(payload).translation() - place_world_position_).norm();
    require(place_error_m_ <= 0.005, "planned payload placement misses target");
    const auto payload_up = final_scene.getFrameTransform(payload).linear() * Eigen::Vector3d::UnitZ();
    planned_tilt_rad_ = std::acos(std::clamp(payload_up.z(), -1.0, 1.0));
    require(planned_tilt_rad_ <= 0.001, "planned payload placement is not upright");
    for (const auto & link : fingers) {
      require(!allowed(final_scene, payload, link), "finger collision permission was not restored");
    }
    require(!allowed(final_scene, payload, support), "support collision permission was not restored");
    const auto * group = previous.getRobotModel()->getJointModelGroup(arm);
    std::vector<double> end;
    previous.copyJointGroupPositions(group, end);
    for (std::size_t joint = 0; joint < home.size(); ++joint) {
      home_error_rad_ = std::max(home_error_rad_, std::abs(end[joint] - home[joint]));
    }
    require(home_error_rad_ <= 0.001, "planned return-home is incomplete");
    if (!suffix) {grasp_selection_solution_cost_=solution.cost();}
    if (!suffix && grasp_selection_policy_!="none") {
      require(std::isfinite(grasp_selection_solution_cost_) &&
        grasp_selection_solution_cost_+1e-9>=grasp_selection_selected_cost_,
        "selected finite generator cost not retained in task solution");
      grasp_selection_selected_cost_verified_=true;
    }
    audit_passed_ = true;
  }

  void record_native_preclose(const panda_manipulation_cpp::PlannedOpenApproachCheck & check,
    const mtc::SubTrajectory & segment, const std::string & checkpoint, double acquisition_wall_s = -1.)
  {
    require(native_preclose_checks_.size() < 256, "native preclose check budget exceeded");
    auto matrix = [](const std::vector<std::vector<double>> & rows) {
        std::ostringstream output;
        output << '[';
        for (std::size_t index = 0; index < rows.size(); ++index) {
          if (index) {output << ',';}
          output << precise_number_array(rows[index]);
        }
        output << ']';
        return output.str();
      };
    std::ostringstream event;
    event << std::setprecision(17) << "{\"sequence\":" << native_preclose_checks_.size() + 1
          << ",\"policy\":\"planned_open_preclose_v1\",\"checkpoint\":" << quote(checkpoint)
          << ",\"stage\":" << quote(segment.creator()->name())
          << ",\"private_phase\":\"READY_WORLD\",\"source_phase\":\"APPROACH_WORLD\""
          << ",\"finger_position_m\":0.035,\"required_fraction\":1.0,\"global_scene_modified\":false"
          << ",\"sample_step_rad\":0.01,\"max_samples\":4096,\"executed\":false"
          << ",\"valid\":" << (check.valid ? "true" : "false")
          << ",\"source_unchanged\":" << (check.source_unchanged ? "true" : "false")
          << ",\"reason\":" << quote(check.reason) << ",\"joint_names\":"
          << string_array(panda_manipulation_cpp::planned_open_joint_names())
          << ",\"path\":" << matrix(check.path) << ",\"samples\":" << matrix(check.samples)
          << ",\"expected_samples\":" << check.expected_samples
          << ",\"collision_pairs\":" << string_array(check.collision_pairs)
          << ",\"source_yaml\":" << quote(scene_yaml(check.source_scope))
          << ",\"predicted_yaml\":" << quote(scene_yaml(check.predicted_scope))
          << ",\"source_acquisition\":" << quote(checkpoint == "before_command" ? "full_rpc_snapshot_v1" : "mtc_interface")
          << ",\"source_components\":" << (checkpoint == "before_command" ? 1023 : 0)
          << ",\"source_acquisition_wall_s\":" << acquisition_wall_s << '}';
    native_preclose_checks_.push_back(event.str());
  }

  void verify_native_preclose(const mtc::SubTrajectory & segment, const robot_trajectory::RobotTrajectory & timed)
  {
    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started + std::chrono::seconds(2);
    auto client = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    require(client->wait_for_service(std::chrono::seconds(2)), "native preclose source RPC unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = panda_manipulation_cpp::prediction_source_components();
    auto future = client->async_send_request(request);
    if (future.wait_until(deadline) != std::future_status::ready) {
      client->remove_pending_request(future);
      throw std::runtime_error("native preclose source RPC timed out");
    }
    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    require(wall_s <= 2.05, "native preclose source RPC exceeded wall budget");
    const auto full = future.get()->scene;
    auto acquired = panda_manipulation_cpp::prediction_source_scene(segment.start()->scene()->getRobotModel(), full);
    moveit_msgs::msg::PlanningScene expected;
    segment.start()->scene()->getPlanningSceneMsg(expected);
    require(panda_manipulation_cpp::execution_scene_errors(
        panda_manipulation_cpp::execution_scene_scope(expected),
        panda_manipulation_cpp::execution_scene_scope(full)).empty(), "native preclose source owner/ACM differs");
    const auto check = panda_manipulation_cpp::check_planned_open_approach(*acquired, timed);
    record_native_preclose(check, segment, "before_command", wall_s);
    require(check.valid, "native retimed planned-open admission failed: " + check.reason);
  }

  void check_continuity(const moveit::core::RobotState & previous,
    const moveit::core::RobotState & next, const std::string & name)
  {
    const auto & names = previous.getRobotModel()->getVariableNames();
    for (const auto & variable : names) {
      const double gap = std::abs(previous.getVariablePosition(variable) - next.getVariablePosition(variable));
      const bool finger = variable.find("panda_finger_joint") == 0;
      require(std::isfinite(gap) && gap <= (finger ? 0.0001 : 0.001),
        "joint continuity violation: " + name + ", " + variable);
    }
  }

  void audit_direct_transfer(const mtc::SubTrajectory & segment,
    const planning_scene::PlanningScene & scene)
  {
    const auto & start = segment.trajectory()->getFirstWayPoint();
    const auto & end = segment.trajectory()->getLastWayPoint();
    std::size_t intervals = 1;
    for (const auto & variable : start.getRobotModel()->getVariableNames()) {
      intervals = std::max(intervals, static_cast<std::size_t>(std::ceil(
        std::abs(end.getVariablePosition(variable) - start.getVariablePosition(variable)) / 0.01)));
    }
    moveit::core::RobotState sample(start);
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 20;
    for (std::size_t step = 0; step <= intervals; ++step) {
      start.interpolate(end, double(step) / intervals, sample);
      sample.update();
      ++direct_transfer_samples_;
      collision_detection::CollisionResult result;
      scene.checkCollision(request, result, sample);
      if (result.collision) {
        direct_transfer_blocked_ = true;
        for (const auto & contact : result.contacts) {
          direct_transfer_pairs_.push_back(contact.first.first + " - " + contact.first.second);
        }
        break;
      }
    }
  }

  void audit_motion(const mtc::SubTrajectory & segment, const planning_scene::PlanningScene & scene,
    const robot_trajectory::RobotTrajectory * retimed = nullptr)
  {
    const auto & trajectory = retimed ? *retimed : *segment.trajectory();
    const auto & name = segment.creator()->name();
    std::unique_ptr<panda_manipulation_cpp::CommandWorldClearance> clearance;
    if (retimed && command_clearance_policy_!="none") {
      require(command_clearance_records_.size()<64,"command clearance record capacity exceeded");
      clearance=std::make_unique<panda_manipulation_cpp::CommandWorldClearance>(scene,arm,std::min(6.,computation_budget_->check()));
    }
    require(trajectory.getWayPointCount() >= 2, "motion has too few waypoints: " + name);
    const bool cartesian = name == "approach object" || name == "lift object" ||
      name == "lower object" || name == "retreat" || name == "cartesian_grasp_probe" || name == "native recovery retreat";
    const auto first_pose = trajectory.getFirstWayPoint().getGlobalLinkTransform(tool);
    Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    if (name == "approach object" || (name == "retreat" && task_geometry_policy_ == "legacy"))
    {axis = first_pose.linear() * axis;}
    if (native_centered_ && name=="approach object") {
      axis=scene.getFrameTransform("panda_link0").linear()*panda_manipulation_cpp::outside_approach_axis(stock_pitch_);
    }
    if (name == "lower object" || (name == "retreat" && task_geometry_policy_ == "legacy")) {axis *= -1.0;}
    check_continuity(scene.getCurrentState(), trajectory.getFirstWayPoint(), name + " start");
    check_continuity(trajectory.getLastWayPoint(), segment.end()->scene()->getCurrentState(),
      name + " end");
    moveit::core::RobotState sample(trajectory.getFirstWayPoint());
    const auto & variable_names = sample.getRobotModel()->getVariableNames();
    for (std::size_t waypoint = 0; waypoint < trajectory.getWayPointCount(); ++waypoint) {
      const auto & current = trajectory.getWayPoint(waypoint);
      const auto & prior = trajectory.getWayPoint(waypoint == 0 ? 0 : waypoint - 1);
      double subdivisions = 1.0;
      for (const auto & variable : variable_names) {
        const bool finger = variable.find("panda_finger_joint") == 0;
        const double delta = std::abs(current.getVariablePosition(variable) - prior.getVariablePosition(variable));
        require(std::isfinite(delta), "non-finite trajectory position");
        subdivisions = std::max(subdivisions, std::ceil(delta / (finger ? 0.001 : 0.01)));
      }
      const auto intervals = static_cast<std::size_t>(subdivisions);
      panda_manipulation_cpp::visit_command_audit_waypoint(waypoint, intervals, [&](double fraction) {
        if (fraction == 1.0) {sample = current;}
        else {prior.interpolate(current, fraction, sample);}
        sample.update();
        require(sample.satisfiesBounds() && !scene.isStateColliding(sample),
          "dense trajectory bounds/collision audit failed: " + name);
        if (clearance) {clearance->observe(sample);}
        if (cartesian) {
          const auto pose = sample.getGlobalLinkTransform(tool);
          const Eigen::Vector3d displacement = pose.translation() - first_pose.translation();
          require((displacement - displacement.dot(axis) * axis).norm() <= 0.002 &&
            Eigen::AngleAxisd(first_pose.linear().transpose() * pose.linear()).angle() <= 0.01,
            "dense Cartesian path deviates from requested translation: " + name);
        }
        ++sample_count_;
      });
      ++waypoint_count_;
    }
    if (clearance) {
      command_clearance_records_.push_back({name,payload_contact_phase_,clearance->report(),clearance->wall_time_s(),false});
      if (native_clear_palm_ && (payload_contact_phase_=="ATTACHED_TRANSFER" || payload_contact_phase_=="ATTACHED_DESCENT")) {
        require(clearance->report().distance>=.005,"native loaded command below 5 mm world clearance");
      }
    }
    if (cartesian) {
      const auto last_pose = trajectory.getLastWayPoint().getGlobalLinkTransform(tool);
      const Eigen::Vector3d delta = last_pose.translation() - first_pose.translation();
      const double minimum = task_geometry_policy_ != "legacy" ?
        (name == "native recovery retreat" ? .05 : name == "cartesian_grasp_probe" ? .03 :
        name == "approach object" ? .08 : name == "lift object" ? .09 : .12) :
        (name == "native recovery retreat" ? .05 : name == "cartesian_grasp_probe" ? .03 :
        name == "approach object" || name == "retreat" ? .06 : .08);
      require(delta.dot(axis) >= minimum - 0.001 && delta.dot(axis) <= minimum +
        (task_geometry_policy_ != "legacy" || name == "cartesian_grasp_probe" || name == "native recovery retreat" ? .001 : .021),
        "Cartesian stage travel is outside requested range: " + name);
      ++cartesian_motion_count_;
      if (task_geometry_policy_ != "legacy") {
        std::ostringstream record;
        record << std::setprecision(17) << "{\"stage\":" << quote(name)
          << ",\"checkpoint\":" << quote(retimed ? "execution_retimed" : "planned")
          << ",\"travel_m\":" << delta.dot(axis) << ",\"requested_m\":" << minimum
          << ",\"axis_world\":[" << axis.x() << ',' << axis.y() << ',' << axis.z() << "]}";
        nominal_geometry_audits_.push_back(record.str());
      }
    }
  }

  bool wait_for_guarded_initial_discovery(std::chrono::steady_clock::time_point deadline)
  {
    using panda_manipulation_cpp::StartDiscovery;
    const auto & client = initial_scene_readiness_client_;
    guarded_initial_readiness_ = panda_manipulation_cpp::wait_for_native_start_discovery(deadline,
      []() {return std::chrono::steady_clock::now();},
      [&](auto until) {
        if (!rclcpp::ok()) {return StartDiscovery::Invalid;}
        if (!client->service_is_ready() || !initial_scene_admission_client_->service_is_ready()) {
          return StartDiscovery::Waiting;
        }
        const auto at = std::chrono::steady_clock::now();
        if (at >= until) {return StartDiscovery::Waiting;}
        ++initial_readiness_query_count_;
        auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        const auto cap = std::min(until, at + panda_manipulation_cpp::native_start_discovery_response);
        if (future.wait_until(cap) != std::future_status::ready) {
          client->remove_pending_request(future);
          return StartDiscovery::Waiting;
        }
        const auto reply = future.get();
        return reply ? panda_manipulation_cpp::classify_start_readiness(reply->success, reply->message) :
          StartDiscovery::Invalid;
      }, [](auto wake) {std::this_thread::sleep_until(wake);});
    return guarded_initial_readiness_;
  }

  void stamp_initial_admission_rpc(const char * stage,
    std::chrono::steady_clock::time_point at = std::chrono::steady_clock::now())
  {
    initial_admission_rpc_stages_.emplace_back(stage, std::chrono::duration_cast<std::chrono::nanoseconds>(
      at.time_since_epoch()).count());
  }

  std::string initial_admission_rpc_json() const
  {
    if (initial_admission_rpc_stages_.empty()) {return "null";}
    std::ostringstream out;
    out << "{\"policy\":\"pre_registered_single_shared_admission_v1\",\"discovery_budget_ms\":2000"
        << ",\"response_budget_ms\":2100,\"request_attempts\":" << initial_admission_request_attempts_
        << ",\"pending_request_removed\":" << (initial_admission_pending_removed_ ? "true" : "false")
        << ",\"response_success\":" << (!initial_admission_response_seen_ ? "null" :
            initial_admission_response_success_ ? "true" : "false")
        << ",\"response_bytes\":" << initial_admission_payload_bytes_;
    if (initial_scene_readiness_client_) {
      out << ",\"guarded_readiness\":{\"queries\":" << initial_readiness_query_count_
          << ",\"ready\":" << (guarded_initial_readiness_ ? "true" : "false") << '}';
    }
    out << ",\"stages\":[";
    for (const auto & entry : initial_admission_rpc_stages_) {
      if (&entry != &initial_admission_rpc_stages_.front()) {out << ',';}
      out << '[' << quote(entry.first) << ',' << entry.second << ']';
    }
    return out.str() + "]}";
  }

  std::string initial_joint_ingress_json()
  {
    if (!initial_joint_ingress_enabled_) {return "null";}
    std::lock_guard<std::mutex> lock(joint_mutex_);
    std::ostringstream out;
    out << "{\"policy\":" << quote(JointIngress::policy)
        << ",\"check_after_ns\":" << JointIngress::check_after_ns
        << ",\"deadline_ns\":" << JointIngress::deadline_ns
        << ",\"transition\":" << quote(initial_joint_transition_)
        << ",\"check_elapsed_ns\":" << initial_joint_check_elapsed_ns_
        << ",\"matched_publishers\":" << initial_joint_matched_publishers_
        << ",\"graph_publishers\":" << initial_joint_graph_publishers_
        << ",\"expected_broadcaster\":" << (initial_joint_expected_broadcaster_ ? "true" : "false")
        << ",\"transport_error\":" << quote(initial_joint_transport_error_)
        << ",\"subscription_lease\":" << joint_ingress_.lease()
        << ",\"reenrolled_elapsed_ns\":" << initial_joint_activation_elapsed_ns_
        << ",\"watermark_ns\":" << joint_ingress_.watermark_ns()
        << ",\"first_wait_accepted_elapsed_ns\":" << initial_joint_accepted_elapsed_ns_
        << ",\"first_wait_accepted_stamp_ns\":" << initial_joint_accepted_stamp_ns_
        << ",\"noncurrent_callbacks_discarded\":" << joint_noncurrent_receipts_
        << ",\"pre_watermark_callbacks_discarded\":" << joint_pre_watermark_receipts_ << '}';
    return out.str();
  }

  std::string computation_budget_json()
  {
    if (!computation_budget_) {return "null";}
    computation_budget_->observe();
    const auto & budget=*computation_budget_;
    std::ostringstream out;
    out << std::setprecision(17) << "{\"policy\":" << quote(computation_budget_policy_)
      << ",\"limit_s\":40.0,\"started\":" << (budget.started() ? "true" : "false")
      << ",\"terminal\":" << (budget.terminal() ? "true" : "false")
      << ",\"consumed_s\":" << budget.consumed() << ",\"remaining_s\":" << std::max(0.,40.-budget.consumed())
      << ",\"exhausted\":" << (budget.exhausted() ? "true" : "false")
      << ",\"controller_wait_open\":" << (budget.paused() ? "true" : "false") << ",\"events\":[";
    const auto & events=budget.events();
    for (std::size_t i=0;i<events.size();++i) {
      const auto & event=events[i];if (i) {out << ',';}
      out << "{\"sequence\":" << i+1 << ",\"kind\":" << quote(event.kind) << ",\"label\":" << quote(event.label)
        << ",\"monotonic_s\":" << event.at << ",\"consumed_s\":" << event.consumed;
      if (event.kind=="controller_wait_end") {out << ",\"request_completed\":" << (event.request_completed ? "true" : "false");}
      out << '}';
    }
    out << "]}";return out.str();
  }

  std::string result_json(bool success, const std::string & reason, bool include_recovery = true,bool released_retreat = false)
  {
    std::ostringstream result;
    result << std::fixed << std::setprecision(6)
           << "{\"planning_framework\":\"moveit_task_constructor\","
           << "\"task_profile\":\"manipulation\",\"scene_profile\":" << quote(scene_profile_)
           << ",\"final_state\":" << quote(success ? "SUCCESS" : "FAILED")
           << ",\"planner_id\":" << quote(planner_id_)
           << ",\"grasp_candidate_policy\":" << quote(grasp_candidate_policy_)
           << ",\"shared_grasp_ids\":" << string_array(shared_grasp_ids_)
           << ",\"shared_grasp_pose_values\":" << number_array(shared_grasp_values_)
           << ",\"shared_grasp_endpoint_verified\":" << (shared_grasp_endpoint_verified_ ? "true" : "false")
           << ",\"native_center_stock_pinch\":" << (native_centered_?"true":"false")
           << ",\"native_model_palm_clearance\":" << (native_clear_palm_?"true":"false")
           << ",\"native_release_midpoints\":" << (native_release_midpoints_?"true":"false")
           << ",\"stock_pitch_compensation\":" << (stock_pitch_?"true":"false")
           << ",\"native_postplan_hold\":" << (postplan_hold_?"true":"false")
           << (fixed_pad_scene_.empty()?"":",\"fixed_pad_diagnostic\":true,\"fixed_pad_scene\":"+
                quote(fixed_pad_scene_)+",\"finger_contact_profile\":\"flat_pad_v1\"")
           << ",\"native_bounded_hand_runtime\":" << (bounded_hand_ ? bounded_hand_->report() : "null")
           << ",\"postplan_hold_record\":" << hold_record_
           << ",\"native_calibrated_floor_screen\":" << (native_release_midpoints_?"true":"false")
           << ",\"native_outside_branches\":" << outside_json()
           << ",\"native_outside_release_id\":" << quote(outside_release_id_)
           << ",\"native_outside_nominal_release_id\":" << quote(outside_nominal_release_id_)
           << ",\"native_outside_upright\":" << outside_upright_json()
           << ",\"shared_grasp_selected_id\":" << quote(shared_grasp_selected_id_)
           << ",\"grasp_selection_policy\":" << quote(grasp_selection_policy_)
           << ",\"grasp_selection_costs\":" << number_array(grasp_selection_costs_)
           << ",\"grasp_selection_selected_cost\":" << grasp_selection_selected_cost_
           << ",\"grasp_selection_solution_cost\":" << grasp_selection_solution_cost_
           << ",\"grasp_selection_selected_cost_verified\":" << (grasp_selection_selected_cost_verified_?"true":"false")
           << ",\"grasp_selection_global_optimum_verified\":false"
           << ",\"start_state_source\":" << quote(start_state_source_)
           << ",\"measured_start_verified\":" << (measured_start_verified_ ? "true" : "false")
           << ",\"initial_joint_ingress\":" << initial_joint_ingress_json()
           << ",\"initial_admission_rpc\":" << initial_admission_rpc_json()
           << ",\"start_scene_admission_policy\":" << quote(get_parameter("start_scene_admission_policy").as_string())
           << ",\"start_scene_admission_verified\":" << (start_scene_admission_verified_ ? "true" : "false")
           << ",\"start_scene_admission\":" << (start_scene_admission_json_.empty() ? "null" : start_scene_admission_json_)
           << ",\"start_scene_admission_clock\":" << start_scene_admission_clock_json_
           << ",\"endpoint_fk_agreement\":" << endpoint_fk_json_
           << ",\"initial_joint_velocities\":" << number_array(initial_joint_velocities_)
           << ",\"measured_joint_positions\":" << number_array(measured_joint_positions_)
           << ",\"maximum_bounds_adjustment\":" << std::setprecision(12) << maximum_bounds_adjustment_
           << ",\"maximum_bounds_adjustment_limit\":0.000001" << std::setprecision(6)
           << ",\"initial_header_age_s\":" << initial_header_age_s_
           << ",\"initial_receipt_age_s\":" << initial_receipt_age_s_
           << ",\"joint_state_max_age_s\":" << maximum_joint_state_age_s_
           << ",\"solution_count\":" << solution_count_
           << ",\"initial_joint_names\":" << string_array(initial_joint_names_)
           << ",\"initial_joint_positions\":" << number_array(initial_joint_positions_)
           << ",\"execution_performed\":" << (execution_performed_ ? "true" : "false")
           << ",\"physical_execution_verified\":false"
           << ",\"execute_task_requested\":" << (execute_task_ ? "true" : "false")
           << ",\"controller_client_lifetime_policy\":\"node_owned_action_clients_v1\""
           << ",\"controller_client_creations\":{\"arm\":" << arm_action_client_.creations()
           << ",\"hand\":" << hand_action_client_.creations() << "},\"controller_client_history\":[";
    for (std::size_t i=0;i<controller_client_history_.size();++i) {
      if (i) {result << ',';}
      result << controller_client_history_[i];
    }
    result << ']'
           << ",\"execution_backend\":\"moveit_arm_dual_finger_controller_adapter\""
           << ",\"executed_stage_names\":" << string_array(executed_stage_names_)
           << ",\"execution_events\":[";
    for (std::size_t index = 0; index < execution_events_.size(); ++index) {
      if (index) {result << ',';}
      result << execution_events_[index];
    }
    result << ']' << ",\"native_preclose_approach_policy\":"
           << quote(payload_contact_policy_ == "shared_payload_contacts_v1" ? "planned_open_native_v1" : "none")
           << ",\"native_preclose_approach_checks\":[";
    for (std::size_t index = 0; index < native_preclose_checks_.size(); ++index) {
      if (index) {result << ',';}
      result << native_preclose_checks_[index];
    }
    result << ']'
           << ",\"verify_execution_scene\":" << (verify_execution_scene_ ? "true" : "false")
           << ",\"execution_scene_readback_policy\":\"payload_acm_readback_v1\""
           << ",\"execution_scene_readback_count\":" << scene_readback_count_
           << ",\"payload_contact_policy\":" << quote(payload_contact_policy_)
           << ",\"payload_contact_phase\":" << quote(payload_contact_phase_)
           << ",\"execution_stage\":" << quote(execution_stage_)
           << ",\"execution_action_status\":" << execution_action_status_
           << ",\"execution_error_code\":" << execution_error_code_
           << ",\"cancellation_acknowledged\":" << (cancellation_acknowledged_ ? "true" : "false")
           << ",\"cancellation_terminal_confirmed\":" << (cancellation_terminal_confirmed_ ? "true" : "false")
           << ",\"controller_stop_unconfirmed\":" << (controller_stop_unconfirmed_ ? "true" : "false")
           << ",\"native_hand_cancel_probe\":" << (native_hand_cancel_probe_ ? "true" : "false")
           << ",\"native_arm_cancel_probe\":" << (native_arm_cancel_probe_ ? "true" : "false")
           << ",\"command_clearance_policy\":" << quote(command_clearance_policy_) << ",\"command_clearance_events\":[";
    for (std::size_t i=0;i<command_clearance_records_.size();++i) {
      const auto & record=command_clearance_records_[i];const auto & value=record.minimum;
      if (i) {result << ',';}
      result << std::setprecision(17) << "{\"sequence\":" << i+1 << ",\"policy\":" << quote(command_clearance_policy_)
        << ",\"scope\":\"active_arm_world_effective_phase_acm\",\"sampling_rule\":\"native_joint_step_0.01\""
        << ",\"stage\":" << quote(record.stage) << ",\"phase\":" << quote(record.phase)
        << ",\"minimum_world_clearance_m\":" << value.distance << ",\"sample_index\":" << value.sample_index
        << ",\"samples\":" << value.samples << ",\"robot_body\":" << quote(value.robot_body)
        << ",\"world_object\":" << quote(value.world_object) << ",\"wall_time_s\":" << record.wall
        << ",\"controller_commanded\":" << (record.commanded ? "true" : "false") << '}';
    }
    result << "]" << std::setprecision(6)
           << ",\"native_arm_cancel_probe_contract\":" << (native_arm_cancel_probe_ ? panda_manipulation_cpp::native_arm_cancel_spec_json() : "null")
           << ",\"native_arm_probe_start\":" << (native_arm_start_json_.empty() ? "null" : native_arm_start_json_)
           << ",\"native_arm_probe_trigger\":" << (native_arm_trigger_json_.empty() ? "null" : native_arm_trigger_json_)
           << std::setprecision(17) << ",\"native_arm_probe_times\":{\"sent_s\":" << arm_goal_sent_s_
           << ",\"accepted_s\":" << arm_goal_accepted_s_ << ",\"cancel_s\":" << arm_cancel_requested_s_
           << ",\"completed_s\":" << arm_cancel_completed_s_ << '}' << std::setprecision(6)
           << ",\"native_hand_cancel_probe_contract\":" << (native_hand_cancel_probe_ ?
                panda_manipulation_cpp::native_hand_cancel_probe_spec_json() : "null")
           << ",\"native_hand_cancel_probe_observation\":" <<
                (native_cancel_probe_observation_.empty() ? "null" : native_cancel_probe_observation_)
           << ",\"controller_cancellations\":[";
    for (std::size_t index = 0; index < controller_cancellations_.size(); ++index) {
      if (index) {result << ',';}
      result << controller_cancellations_[index];
    }
    result << ']'
           << ",\"final_joint_positions\":" << number_array(final_joint_positions_)
           << ",\"executed_home_verified\":" << (executed_home_verified_ ? "true" : "false")
           << ",\"execution_elapsed_s\":" << execution_elapsed_s_
           << ",\"execution_retiming\":" << quote(arm_timing_policy_=="none" ? "MoveIt_TOTG_tolerance_1e-5_dt_0.02_scaling_0.15" : arm_timing_policy_)
           << ",\"arm_timing_policy\":" << quote(arm_timing_policy_)
           << ",\"computation_budget_policy\":" << quote(computation_budget_policy_)
           << ",\"numeric_limits_policy\":" << quote(numeric_limits_policy_)
           << ",\"native_transfer_wall_fit_profile\":" << quote(native_transfer_wall_fit_profile_)
           << ",\"native_transfer_wall_fit_checked\":" << native_transfer_wall_fit_checked_
           << ",\"native_transfer_wall_fit_rejected\":" << native_transfer_wall_fit_rejected_
           << ",\"numeric_limits_contract\":" << (numeric_limits_policy_=="none" ? "null" :
              "{\"policy\":\"shared_planning_numeric_limits_v1\",\"planning_attempts\":1,\"planner_call_limit_s\":5.0,\"planning_velocity_scaling\":0.15,\"planning_acceleration_scaling\":0.15,\"maximum_recovery_retries\":1,\"outer_trial_timeout_s\":240.0,\"computation_limit_s\":40.0}")
           << ",\"numeric_planning_calls\":[";
    for (std::size_t i=0;i<numeric_planning_calls_.size();++i) {if (i) {result << ',';}result << numeric_planning_calls_[i];}
    result << ']'
           << ",\"computation_budget_fault_profile\":" << quote(computation_budget_fault_profile_)
           << ",\"computation_budget_fault_handled\":" << (computation_budget_fault_handled_ ? "true" : "false")
           << ",\"computation_budget\":" << computation_budget_json()
           << ",\"native_payload_calibration_policy\":" << quote(native_payload_calibration_policy_)
           << ",\"native_calibration_refresh_policy\":" << quote(native_calibration_refresh_policy_)
           << ",\"native_calibration_refresh_count\":" << native_calibration_refresh_count_
           << ",\"calibration_stress_checkpoints\":[";
    for (std::size_t i=0;i<calibration_stress_checkpoints_.size();++i) {
      if (i) {result << ',';} result << calibration_stress_checkpoints_[i];
    }
    result << ']'
           << ",\"payload_settling_policy\":" << quote(payload_settling_policy_)
           << ",\"payload_settling_contract\":" << (payload_settling_policy_ == "none" ? "null" : settling_contract_json(payload_settling_policy_))
           << ",\"payload_settling_events\":[";
    for (std::size_t i = 0; i < payload_settling_events_.size(); ++i) {if (i) {result << ',';} result << payload_settling_events_[i];}
    result << ']'
           << ",\"calibration_sampling_policy\":" << quote(native_payload_calibration_policy_ == "none" ? "none" :
                panda_manipulation_cpp::calibration_sampling_policy)
           << ",\"native_payload_calibration\":" << (native_payload_calibration_json_.empty() ? "null" : native_payload_calibration_json_)
           << ",\"native_payload_calibration_applied\":" << (native_payload_calibration_applied_ ? "true" : "false")
           << ",\"nominal_suffix_superseded\":" << (native_payload_calibration_applied_ ? "true" : "false")
           << ",\"native_suffix_audit_passed\":" << (native_suffix_audit_passed_ ? "true" : "false")
           << ",\"native_suffix_motion_names\":" << string_array(native_suffix_motion_names_)
           << ",\"native_suffix_validated_samples\":" << native_suffix_validated_samples_
           << ",\"native_suffix_planning_s\":" << std::setprecision(17) << native_suffix_planning_s_
           << ",\"native_suffix_planning_budget_s\":" << native_suffix_planning_budget_s_
           << std::setprecision(6)
           << ",\"native_suffix_metrics\":" << (native_suffix_metrics_.empty() ? "null" : native_suffix_metrics_)
           << ",\"native_suffix_geometry\":[";
    for (std::size_t index = 0; index < native_suffix_geometry_.size(); ++index) {
      if (index) {result << ',';}
      result << native_suffix_geometry_[index];
    }
    result << ']'
           << ",\"execution_validated_arm_stages\":" << execution_validated_arm_stages_
           << ",\"execution_validated_samples\":" << execution_validated_samples_
           << ",\"target_pose_source\":" << quote(target_pose_source_)
           << ",\"target_effective_source\":" << quote(native_recovery_attempt_ == 0 ?
                (controlled_target_snapshot_.empty() ? target_pose_source_ : "controlled_rgbd_control_snapshot") : "supported_world_recovery_admission")
           << ",\"controlled_target_snapshot\":" << (controlled_target_snapshot_.empty() ? "null" : controlled_target_snapshot_)
           << ",\"controlled_live_guard_verified\":" << (controlled_live_guard_verified_ ? "true" : "false")
           << ",\"controlled_live_guard\":" << (controlled_live_guard_.empty() ? "null" : controlled_live_guard_)
           << ",\"target_orientation_policy\":\"known_upright_box_center_only\""
           << ",\"detected_center_verified\":" << (detected_center_verified_ ? "true" : "false")
           << ",\"detected_center_age_s\":" << detected_center_age_s_
           << (initial_detection_rejection_.empty() ? "" :
                ",\"initial_detection_rejection\":" + initial_detection_rejection_)
           << (clock_ingress_ ? ",\"native_clock_reenrollment\":" + clock_reenrollment_.receipt() : "")
           << ",\"target_position_input\":" << number_array(target_position_input_)
           << ",\"trajectory_validation_passed\":" << (audit_passed_ &&
             (native_payload_calibration_policy_ == "none" || native_suffix_audit_passed_) ? "true" : "false")
           << ",\"current_task_audit_passed\":" << (audit_passed_ ? "true" : "false")
           << ",\"trajectory_validation_scope\":" << quote(released_retreat ? "released_world_retreat" : "nominal_task")
           << ",\"scene_object_count\":" << scene_object_count_
           << ",\"robot_model_frame\":" << quote(robot_model_frame_)
           << ",\"collision_model_input_sha256\":" << quote(model_input_sha256_)
           << ",\"scene_geometry\":" << (scene_geometry_json_.empty() ? "null" : scene_geometry_json_)
           << ",\"scene_geometry_scope\":\"frozen_world_before_optional_detected_center_update\""
           << ",\"geometry_validation_passed\":" << (geometry_audit_passed_ ? "true" : "false")
           << ",\"plane_probe_count\":" << plane_probe_count_
           << ",\"direct_transfer_blocked\":" << (direct_transfer_samples_ == 0 ? "null" :
        (direct_transfer_blocked_ ? "true" : "false"))
           << ",\"direct_transfer_sample_count\":" << direct_transfer_samples_
           << ",\"direct_transfer_collision_pairs\":" << string_array(direct_transfer_pairs_)
           << ",\"motion_stage_count\":" << motion_names_.size()
           << ",\"stage_names\":" << string_array(motion_names_)
           << ",\"payload_scene_events\":" << string_array(scene_events_)
           << ",\"validated_sample_count\":" << sample_count_
           << ",\"validated_waypoint_count\":" << waypoint_count_
           << ",\"validated_motion_stage_count\":" << motion_names_.size()
           << ",\"cartesian_motion_stage_count\":" << cartesian_motion_count_
           << ",\"gripper_motion_stage_count\":" << gripper_motion_count_
           << ",\"attached_payload_motion_stage_count\":" << attached_motion_count_
           << ",\"validation_max_joint_step_rad\":0.01,\"validation_max_finger_step_m\":0.001"
           << ",\"gripper_open_position_m\":" << gripper_open_position_
           << ",\"gripper_command_policy\":" << quote(gripper_command_policy_)
           << ",\"gripper_execution_policy\":" << quote(gripper_execution_policy_)
           << ",\"native_lift_probe_policy\":" << quote(native_lift_probe_policy_)
           << ",\"native_lift_probe_contract\":" << (native_lift_probe_policy_ == "none" ? "null" :
                panda_manipulation_cpp::native_lift_probe_spec_json())
           << ",\"native_preclose_drift\":" << (native_preclose_drift_.empty() ? "null" : native_preclose_drift_)
           << ",\"native_recovery_rollback\":" << (native_rollback_.empty() ? "null" : native_rollback_)
           << ",\"native_payload_probe_observations\":[";
    for (std::size_t index = 0; index < native_probe_observations_.size(); ++index) {
      if (index) {result << ',';}
      result << native_probe_observations_[index];
    }
    result << ']'
           << ",\"shared_hand_execution_contract\":" << (gripper_execution_policy_ == "shared_hand_execution_v1" ?
                panda_manipulation_cpp::shared_hand_execution_spec_json() : "null")
           << ",\"place_goal_base_m\":" << number_array(get_parameter("place_position").as_double_array())
           << ",\"gripper_goal_positions_m\":" << number_array({gripper_open_position_, 0.024, gripper_open_position_})
           << ",\"planned_payload_lift_m\":" << planned_lift_m_
           << ",\"planned_placement_error_m\":" << place_error_m_
           << ",\"planned_final_payload_tilt_rad\":" << planned_tilt_rad_
           << ",\"planned_home_error_rad\":" << home_error_rad_
           << ",\"elapsed_s\":" << planning_elapsed_s_ << ",\"reason\":" << quote(reason)
           << ",\"failure_reason\":" << (success ? "null" : quote(reason))
           << ",\"native_recovery_policy\":" << quote(native_recovery_policy_)
           << ",\"task_geometry_policy\":" << quote(task_geometry_policy_)
           << ",\"shared_nominal_geometry_contract\":" << (task_geometry_policy_ == "legacy" ? "null" :
                panda_manipulation_cpp::nominal_geometry_spec_json())
           << ",\"nominal_geometry_audits\":[";
    for (std::size_t i = 0; i < nominal_geometry_audits_.size(); ++i) {
      if (i) {result << ',';}
      result << nominal_geometry_audits_[i];
    }
    result << ']'
           << ",\"native_source_fault_profile\":" << quote(native_source_fault_profile_)
           << ",\"native_source_failure\":" << (native_source_failure_.empty() ? "null" : native_source_failure_)
           << ",\"native_source_failure_handled\":" << (native_source_failure_handled_ ? "true" : "false")
           << ",\"native_recovery_attempt\":" << native_recovery_attempt_
           << ",\"native_recovery_maximum_attempts\":" << (native_recovery_policy_ == "none" ? 0 : 1)
           << ",\"native_recovery_original\":" << (include_recovery && !native_recovery_original_.empty() ? native_recovery_original_ : "null")
           << ",\"native_recovery_retreat\":" << (include_recovery && !native_recovery_retreat_.empty() ? native_recovery_retreat_ : "null")
           << ",\"native_recovery_refresh\":" << (native_recovery_refresh_.empty() ? "null" : native_recovery_refresh_)
           << ",\"native_recovery_target_projection\":" << (recovery_target_projection_json_.empty() ? "null" : recovery_target_projection_json_)
           << ",\"native_recovery_stationarity_acknowledged\":" << (recovery_acknowledged_ ? "true" : "false")
           << ",\"native_runtime_recovery_completed\":" << (success && native_recovery_completed_ ? "true" : "false")
           << ",\"native_recovery_open_hold_expanded\":" << (native_recovery_open_hold_expanded_ ? "true" : "false")
           << ",\"native_recovery_stopped_at\":" << std::setprecision(17) << native_recovery_stopped_at_
           << ",\"native_recovery_planned_at\":" << native_recovery_planned_at_
           << ",\"native_recovery_plan_completed_at\":" << native_recovery_plan_completed_at_
           << ",\"total_execution_scene_readback_count\":" << total_scene_readback_count_
           << ",\"native_recovery_clock_alignment_policy\":\"immutable_clock_catchup_v1\",\"native_recovery_clock_waits\":[";
    for (std::size_t i = 0; i < native_clock_waits_.size(); ++i) {
      if (i) {result << ',';}
      result << native_clock_waits_[i];
    }
    result << "]}";
    return result.str();
  }

  void publish(bool success, const std::string & reason)
  {
    if (computation_budget_) {computation_budget_->finish(success);}
    std_msgs::msg::String message;
    message.data = result_json(success, reason);
    publisher_->publish(message);
    if (success) {RCLCPP_INFO(get_logger(), "%s", message.data.c_str());}
    else {RCLCPP_ERROR(get_logger(), "%s", message.data.c_str());}
  }

  std::string planner_id_;
  std::string computation_budget_policy_{"none"};
  std::string numeric_limits_policy_{"none"};
  std::string native_transfer_wall_fit_profile_{"none"};
  std::size_t native_transfer_wall_fit_checked_{0}, native_transfer_wall_fit_rejected_{0};
  std::vector<std::string> numeric_planning_calls_;
  std::unique_ptr<panda_manipulation_cpp::ComputationBudget> computation_budget_;
  std::string computation_budget_fault_profile_{"none"};
  bool computation_budget_fault_handled_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr computation_budget_checkpoint_;
  panda_manipulation_cpp::NodeOwnedActionClient<moveit_msgs::action::ExecuteTrajectory> arm_action_client_;
  panda_manipulation_cpp::NodeOwnedActionClient<control_msgs::action::FollowJointTrajectory> hand_action_client_;
  std::vector<std::string> controller_client_history_;
  std::string task_geometry_policy_{"legacy"};
  std::string grasp_selection_policy_{"none"};
  std::string arm_timing_policy_{"none"};
  bool ompl_timing_reported_{false};
  std::string native_payload_calibration_policy_{"none"};
  std::string native_calibration_refresh_policy_{"none"};
  unsigned native_calibration_refresh_count_{0};
  std::vector<std::string> calibration_stress_checkpoints_;
  std::optional<panda_manipulation_cpp::RecoveryHandFeedback> native_refresh_hold_feedback_;
  std::string payload_settling_policy_{"none"};
  std::vector<std::string> payload_settling_events_;
  std::optional<panda_manipulation_cpp::PayloadSettlingObservation> settling_last_;
  rclcpp::Client<moveit_msgs::srv::GetPositionFK>::SharedPtr calibration_fk_client_;
  std::optional<panda_manipulation_cpp::RecoveryPoseSample> calibration_reference_;
  std::optional<panda_manipulation_cpp::RecoveryPoseSample> calibration_measurement_sample_;
  std::optional<panda_manipulation_cpp::RecoveryHandFeedback> calibration_measurement_feedback_;
  Eigen::Isometry3d calibration_nominal_world_{Eigen::Isometry3d::Identity()};
  std::string native_payload_calibration_json_, native_suffix_metrics_;
  bool native_payload_calibration_applied_{false}, native_suffix_audit_passed_{false};
  std::vector<std::string> native_suffix_motion_names_, native_suffix_geometry_;
  std::size_t native_suffix_validated_samples_{0};
  double native_suffix_planning_s_{0.};
  double native_suffix_planning_budget_s_{0.}, calibration_reference_captured_at_{0.};
  std::vector<double> grasp_selection_costs_;
  double grasp_selection_selected_cost_{0.};
  double grasp_selection_solution_cost_{0.};
  bool grasp_selection_selected_cost_verified_{false};
  std::string controlled_target_snapshot_, controlled_live_guard_;
  std::vector<double> controlled_target_xyz_;
  bool controlled_live_guard_verified_{false};
  std::vector<std::string> nominal_geometry_audits_;
  std::string native_source_fault_profile_{"none"}, native_source_failure_;
  bool native_source_failure_handled_{false};
  std::vector<std::string> native_clock_waits_;
  std::string grasp_candidate_policy_{"legacy"};
  std::vector<std::string> shared_grasp_ids_;
  std::vector<double> shared_grasp_values_;
  std::vector<geometry_msgs::msg::PoseStamped> shared_grasp_poses_;
  std::string shared_grasp_selected_id_;
  bool shared_grasp_endpoint_verified_{false};
  bool native_centered_{false};
  bool native_clear_palm_{false};
  bool native_release_midpoints_{false};
  bool stock_pitch_{false};
  std::string fixed_pad_scene_;
  bool postplan_hold_{false},hold_left_{false},hold_right_{false},hold_foreign_{false};
  double hold_contact_received_{0.},last_hold_contact_loss_{0.};
  std::vector<std::string> hold_contact_pairs_;
  std::string hold_record_{"null"};
  panda_manipulation_cpp::PostplanLossWitness hold_loss_witness_;

  panda_manipulation_cpp::RecoveryHandFeedback observe_postplan_hold(
    const panda_manipulation_cpp::RecoveryHandFeedback & reference,const panda_manipulation_cpp::RecoveryPoseSample & pose)
  {
    const double began=receipt_clock();
    require(hold_record_=="null" && native_calibration_refresh_policy_=="none" && native_suffix_audit_passed_ &&
      !native_payload_calibration_applied_,"postplan hold not at the first unapplied audited suffix");
    panda_manipulation_cpp::PostplanHold window(began,reference,pose);
    std::vector<std::string> samples;
    std::optional<panda_manipulation_cpp::ContactLossFrame> refused_frame;
    auto save=[&](bool accepted,const std::string & why) {
      std::ostringstream out;out<<std::setprecision(17)<<"{\"policy\":\"postplan_contact_hold_v1\",\"started\":"<<began
        <<",\"completed\":"<<receipt_clock()<<",\"accepted\":"<<(accepted?"true":"false")<<",\"commands\":0,\"reason\":"<<quote(why)
        <<",\"contact_witness_schema\":1,\"refusal_contact_frame\":";
      if (refused_frame) {
        const auto & f=*refused_frame;
        out<<"{\"sequence\":"<<f.sequence<<",\"received\":"<<f.receipt<<",\"stamp_sec\":"<<f.sec
          <<",\"stamp_nanosec\":"<<f.nanosec<<",\"left\":"<<(f.left?"true":"false")
          <<",\"right\":"<<(f.right?"true":"false")<<",\"foreign\":"<<(f.foreign?"true":"false")
          <<",\"contact_count\":"<<f.count<<",\"pairs_complete\":"<<(f.count==f.pairs.size()?"true":"false")
          <<",\"pairs\":[";
        for (size_t i=0;i<f.pairs.size();++i) {
          if (i) {out<<',';}
          out<<'['<<quote(f.pairs[i].first)<<','<<quote(f.pairs[i].second)<<']';
        }
        out<<"]}";
      } else {out<<"null";}
      out<<",\"samples\":[";
      for (size_t j=0;j<samples.size();++j) {if(j){out<<',';}out<<samples[j];}
      out<<"]}";hold_record_=out.str();
    };
    try {
      while (rclcpp::ok() && samples.size()<64) {
        computation_budget_->check();
        require(!controller_stop_unconfirmed_ && payload_contact_phase_=="ATTACHED_LIFT","postplan hold lost ownership");
        const double remaining=.15-(receipt_clock()-began);
        require(remaining>0.,"postplan hold exceeded 150 ms");
        sensor_msgs::msg::JointState::ConstSharedPtr original;double received;
        const auto fb=recovery_feedback(std::min(.15,remaining),&original,&received,true);
        const int64_t stamp=rclcpp::Time(original->header.stamp).nanoseconds();
        panda_manipulation_cpp::PostplanObservation obs{stamp,received,0.,0.,false,false,pose,fb};double last_loss;
        std::vector<std::string> pairs;bool foreign;
        {
          std::lock_guard<std::mutex> lock(recovery_mutex_);
          require(recovery_observation_error_.empty() && latest_physical_pose_.has_value(),"postplan physical streams invalid");
          obs.object=*latest_physical_pose_;obs.left=hold_left_;obs.right=hold_right_;
          obs.contact_received=hold_contact_received_;last_loss=last_hold_contact_loss_;
          pairs=hold_contact_pairs_;foreign=hold_foreign_;
          if (foreign || last_loss>=began) {refused_frame=hold_loss_witness_.last();}
        }
        obs.checked=receipt_clock();
        std::ostringstream row;row<<std::setprecision(17)<<"{\"stamp_ns\":"<<stamp<<",\"received\":"<<received
          <<",\"checked\":"<<obs.checked<<",\"contact_received\":"<<obs.contact_received<<",\"last_contact_loss\":"<<last_loss
          <<",\"left\":"<<(obs.left?"true":"false")<<",\"right\":"<<(obs.right?"true":"false")
          <<",\"contact_pairs\":"<<string_array(pairs)
          <<",\"object\":"<<recovery_sample_json(obs.object)<<",\"feedback\":"<<recovery_feedback_json(fb)<<"}";
        samples.push_back(row.str());
        require(!foreign && last_loss<began,"postplan bilateral-only contact changed during observation");
        if (window.observe(obs)) {
          require(receipt_clock()-began<=.15,"postplan hold exceeded 150 ms");
          save(true,"");return fb;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
      }
      throw std::runtime_error("postplan observation capacity or shutdown");
    } catch (const std::exception & e) {save(false,e.what());throw;}
  }
  std::vector<panda_manipulation_cpp::OutsideBranchRecord> outside_rows_;
  std::string outside_release_id_,outside_nominal_release_id_;
  std::vector<std::string> outside_upright_;
  void check_outside_upright(const std::string & stage)
  {
    const auto sample=physical_sample();const double now=receipt_clock();
    const auto & q=sample.pose.pose.orientation;
    const Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    require(rot.coeffs().allFinite() && std::abs(rot.squaredNorm()-1.)<=1e-4 &&
      now>=sample.received_monotonic_s && now-sample.received_monotonic_s<=.15,"missing recent native upright receipt at "+stage);
    const double tilt=std::acos(std::clamp(rot.normalized().toRotationMatrix()(2,2),-1.,1.))*180./M_PI;
    std::ostringstream out;out<<std::setprecision(17)<<"{\"stage\":"<<quote(stage)<<",\"tilt_deg\":"<<tilt
      <<",\"received\":"<<sample.received_monotonic_s<<",\"checked\":"<<now<<",\"quaternion\":"
      <<precise_number_array({q.x,q.y,q.z,q.w})<<"}";
    outside_upright_.push_back(out.str());require(tilt<=20.,"native outside upright limit exceeded at "+stage);
  }
  std::string outside_upright_json() const
  {
    std::ostringstream out;out<<'[';
    for (std::size_t i=0;i<outside_upright_.size();++i){if(i){out<<',';}out<<outside_upright_[i];}
    out<<']';return out.str();
  }

  mtc::Stage::pointer outside_generator(const geometry_msgs::msg::PoseStamped & pose,mtc::Stage * monitored,bool release,
    bool screen_open=false)
  {
    auto generator=std::make_unique<mtc::stages::GeneratePose>(release?"outside object placement":"outside centered palm");
    generator->setPose(pose);generator->setMonitoredStage(monitored);
    auto phase=std::make_unique<panda_manipulation_cpp::ContactPhaseGenerator>(std::move(generator),
      release?"ATTACHED_DESCENT":"APPROACH_WORLD",false);
    return std::make_unique<panda_manipulation_cpp::OutsideBranchStage>(std::move(phase),release,[this](const auto & row){
      require(outside_rows_.size()<512,"native branch witness budget exhausted");
      outside_rows_.push_back(row);
    },screen_open,native_release_midpoints_,stock_pitch_);
  }
  std::string outside_json() const
  {
    std::ostringstream out;out<<std::setprecision(17)<<'[';
    for (std::size_t i=0;i<outside_rows_.size();++i) {
      const auto & r=outside_rows_[i];if(i){out<<',';}
      out<<"{\"release\":"<<(r.release?"true":"false")<<",\"wrist\":"<<r.proposal.wrist_index<<",\"branch\":"<<r.proposal.branch
         <<",\"joints\":"<<precise_number_array({r.proposal.joints.begin(),r.proposal.joints.end()})
         <<",\"hand\":"<<precise_number_array({r.hand.begin(),r.hand.end()})
         <<",\"position_error_m\":"<<r.position_error<<",\"angle_error_rad\":"<<r.angle_error<<",\"clear\":"<<(r.clear?"true":"false")
         <<",\"pregrasp_matched\":"<<(r.matched?"true":"false")<<",\"nominal_open_check\":"<<(r.nominal_open_check?"true":"false")
         <<",\"open_gap_m\":"<<r.open_gap<<",\"calibrated_loaded_check\":"<<(r.calibrated_loaded_check?"true":"false")
         <<",\"loaded_gap_m\":"<<r.loaded_gap<<'}';
    }
    out<<']';return out.str();
  }
  bool execute_task_{false};
  bool execution_performed_{false};
  bool executed_home_verified_{false};
  bool cancellation_acknowledged_{false};
  bool cancellation_terminal_confirmed_{false};
  bool controller_stop_unconfirmed_{false};
  bool native_hand_cancel_probe_{false};
  bool native_arm_cancel_probe_{false};
  struct CommandClearanceRecord {std::string stage,phase;panda_manipulation_cpp::CommandWorldMinimum minimum;double wall;bool commanded;};
  std::string command_clearance_policy_{"none"};
  std::vector<CommandClearanceRecord> command_clearance_records_;
  std::vector<double> arm_probe_start_positions_;
  std::int64_t arm_probe_start_stamp_{0};
  std::string native_arm_start_json_,native_arm_trigger_json_;
  double arm_goal_sent_s_{0.},arm_goal_accepted_s_{0.},arm_cancel_requested_s_{0.},arm_cancel_completed_s_{0.};
  bool verify_execution_scene_{false};
  std::string native_lift_probe_policy_{"none"};
  std::string native_recovery_policy_{"none"};
  std::size_t native_recovery_attempt_{0};
  bool native_recovery_completed_{false};
  bool native_recovery_open_hold_expanded_{false};
  double native_recovery_stopped_at_{0.};
  double native_recovery_planned_at_{0.};
  double native_recovery_plan_completed_at_{0.};
  std::string native_recovery_original_;
  std::string native_recovery_retreat_;
  std::string native_recovery_refresh_;
  std::string recovery_target_projection_json_;
  std::atomic<bool> recovery_acknowledged_{false};
  double recovery_opened_at_{0.};
  std::optional<panda_manipulation_cpp::RecoveryOpenResult> recovery_open_result_;
  std::optional<panda_manipulation_cpp::RecoveryPose> recovery_reference_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr recovery_checkpoint_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr recovery_ack_subscription_;
  std::mutex recovery_mutex_;
  panda_manipulation_cpp::RecoveryMeasurements recovery_measurements_;
  std::optional<panda_manipulation_cpp::RecoveryPoseSample> latest_physical_pose_;
  std::uint64_t physical_pose_sequence_{0};
  std::string recovery_observation_error_;
  std::string native_preclose_drift_;
  std::string native_rollback_;
  bool native_rollback_verified_{false};
  std::vector<std::string> native_probe_observations_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr progress_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr physical_pose_subscription_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr physical_contact_subscription_;
  std::string payload_contact_policy_{"legacy"};
  std::string payload_contact_phase_{"READY_WORLD"};
  std::size_t scene_readback_count_{0};
  std::size_t total_scene_readback_count_{0};
  std::string native_cancel_probe_observation_;
  std::vector<std::string> controller_cancellations_;
  bool controller_payload_attached_{false};
  std::vector<double> final_joint_positions_;
  bool detected_center_verified_{false};
  int execution_action_status_{0};
  int execution_error_code_{0};
  double execution_elapsed_s_{0.0};
  std::size_t execution_validated_arm_stages_{0};
  std::size_t execution_validated_samples_{0};
  double detected_center_age_s_{0.0};
  std::string initial_detection_rejection_;
  std::string execution_stage_;
  std::string target_pose_source_;
  std::vector<std::string> executed_stage_names_;
  std::vector<std::string> execution_events_;
  std::vector<std::string> native_preclose_checks_;
  std::vector<double> target_position_input_;
  panda_manipulation_cpp::NativeClockReenrollment & clock_reenrollment_;
  std::unique_ptr<panda_manipulation_cpp::NativeClockIngress> clock_ingress_;
  bool clock_restart_requested_{false};
  std::mutex pose_mutex_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr latest_pose_;
  std::chrono::steady_clock::time_point pose_received_at_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscription_;
  std::string start_state_source_;
  std::vector<double> initial_joint_velocities_;
  std::vector<double> measured_joint_positions_;
  double maximum_bounds_adjustment_{0.0};
  double initial_header_age_s_{0.0};
  double initial_receipt_age_s_{0.0};
  double maximum_joint_state_age_s_{0.5};
  bool measured_start_verified_{false};
  bool start_scene_admission_verified_{false};
  std::string endpoint_fk_json_{"null"};
  std::string start_scene_admission_json_;
  std::string start_scene_admission_clock_json_{"null"};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr initial_scene_admission_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr initial_scene_readiness_client_;
  unsigned initial_readiness_query_count_{0};
  bool guarded_initial_readiness_{false};
  std::vector<std::pair<std::string,std::int64_t>> initial_admission_rpc_stages_;
  std::size_t initial_admission_payload_bytes_{0};
  unsigned initial_admission_request_attempts_{0};
  bool initial_admission_pending_removed_{false};
  bool initial_admission_response_seen_{false};
  bool initial_admission_response_success_{false};
  std::mutex joint_mutex_;
  sensor_msgs::msg::JointState::ConstSharedPtr latest_joints_;
  std::chrono::steady_clock::time_point joint_received_at_;
  JointSubscription::SharedPtr joint_subscription_;
  JointIngress joint_ingress_;
  bool initial_joint_ingress_enabled_{false};
  bool initial_joint_expected_broadcaster_{false};
  std::string initial_joint_transition_{"primary"};
  std::string initial_joint_transport_error_;
  std::int64_t initial_joint_check_elapsed_ns_{-1};
  std::int64_t initial_joint_matched_publishers_{-1};
  std::int64_t initial_joint_graph_publishers_{-1};
  std::int64_t initial_joint_activation_elapsed_ns_{-1};
  std::int64_t initial_joint_accepted_elapsed_ns_{-1};
  std::int64_t initial_joint_accepted_stamp_ns_{-1};
  unsigned joint_noncurrent_receipts_{0};
  unsigned joint_pre_watermark_receipts_{0};
  std::string scene_profile_;
  std::string robot_model_frame_;
  std::string model_input_sha256_;
  std::string scene_geometry_json_;
  Eigen::Vector3d initial_payload_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d place_position_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d place_world_position_{Eigen::Vector3d::Zero()};
  std::vector<std::string> motion_names_;
  std::vector<std::string> scene_events_;
  std::vector<std::string> direct_transfer_pairs_;
  std::vector<std::string> initial_joint_names_;
  std::vector<double> initial_joint_positions_;
  std::size_t solution_count_{0};
  std::size_t scene_object_count_{0};
  std::size_t sample_count_{0};
  std::size_t waypoint_count_{0};
  std::size_t cartesian_motion_count_{0};
  std::size_t gripper_motion_count_{0};
  std::size_t attached_motion_count_{0};
  std::size_t direct_transfer_samples_{0};
  std::size_t plane_probe_count_{0};
  double planning_elapsed_s_{0.0};
  double planned_lift_m_{0.0};
  double place_error_m_{0.0};
  double planned_tilt_rad_{0.0};
  double home_error_rad_{0.0};
  double gripper_open_position_{0.0};
  std::string gripper_command_policy_{"legacy"};
  std::string gripper_execution_policy_{"legacy"};
  std::unique_ptr<panda_manipulation_cpp::NativeBoundedHandRuntime> bounded_hand_;
  bool audit_passed_{false};
  bool direct_transfer_blocked_{false};
  bool geometry_audit_passed_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
  const auto env = [](const char * name) -> std::string {
      const auto * value = std::getenv(name);
      return value ? value : "";
    };
  const auto diagnostic_case = env("PANDA_NATIVE_CLOCK_RECOVERY_TEST_MODE");
  std::ifstream scope("/proc/self/cgroup");
  std::ostringstream scope_text;
  scope_text << scope.rdbuf();
  if ((diagnostic_case != "first_reader_incompatible" && diagnostic_case != "persistent_incompatible") ||
      env("PANDA_NATIVE_STARTUP_SCOPE") != "de33_native_startup_no_commands_v1" ||
      env("ROS_DOMAIN_ID") != "227" || env("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" ||
      env("GZ_PARTITION").rfind("panda_de33_native_recovery_",0) != 0 ||
      !env("ROS_STATIC_PEERS").empty() || !env("ROS_DISCOVERY_SERVER").empty() ||
      scope_text.str().find("0::/panda-collector-") == std::string::npos) {
    std::fputs("REFUSED: dedicated clock recovery diagnostic scope required\n",stderr);
    return 2;
  }
#endif
  rclcpp::init(argc, argv);
  panda_manipulation_cpp::NativeClockReenrollment recovery;
  bool clean_exit = false;
  for (;;) {
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
#ifdef PANDA_NATIVE_CLOCK_RECOVERY_PROBE
    if (!recovery.replacement_started() || diagnostic_case == "persistent_incompatible") {
      options.clock_qos(rclcpp::ClockQoS().reliable());
    }
#endif
    auto node = std::make_shared<MtcManipulationSmoke>(options, recovery);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin([&executor]() {executor.spin();});
    clean_exit = node->run();
    executor.cancel();
    spin.join();
    executor.remove_node(node);
    if (!node->clock_restart_requested()) {break;}
    if (!rclcpp::ok() || !recovery.start_replacement(panda_manipulation_cpp::native_clock_steady_ns())) {
      node->report_clock_restart_expired();
      break;
    }
  }
  rclcpp::shutdown();
  return clean_exit ? 0 : 1;
}
