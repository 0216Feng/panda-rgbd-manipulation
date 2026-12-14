import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from panda_manipulation.shared_recovery import DISTURBANCE_PROFILES, DEFAULT_DISTURBANCE_PROFILE
from panda_manipulation.settling_disturbance import PROFILES as SETTLING_FAULT_PROFILES, launch_fixture as settling_fixture
from panda_manipulation.grasp_selection_bias import PYTHON_POLICIES
from panda_manipulation.loaded_transfer_orientation import PROFILES as LOADED_TILT_PROFILES
from panda_manipulation.finger_contact_geometry import PROFILES as FINGER_PROFILES
from panda_manipulation.admission_model import python_launch_binding


def generate_launch_description():
    recovery_profile = LaunchConfiguration('recovery_disturbance_profile')

    def fault_value(field, index=None):
        values = {name: spec[field] if index is None else spec[field][index]
                  for name, spec in DISTURBANCE_PROFILES.items()}
        return ParameterValue(PythonExpression([repr(values), "['", recovery_profile, "']"]), value_type=float)

    gui = LaunchConfiguration("gui")
    gui_config = LaunchConfiguration("gui_config")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    world = LaunchConfiguration("world")
    target_x = LaunchConfiguration("target_x")
    target_y = LaunchConfiguration("target_y")
    place_x = LaunchConfiguration("place_x")
    place_y = LaunchConfiguration("place_y")
    planning_pipeline_id = LaunchConfiguration("planning_pipeline_id")
    planner_ids_csv = LaunchConfiguration("planner_ids_csv")
    ompl_velocity_scaling_factor = LaunchConfiguration(
        "ompl_velocity_scaling_factor"
    )
    payload_transfer_velocity_scaling_factor = LaunchConfiguration(
        "payload_transfer_velocity_scaling_factor"
    )
    place_descent_velocity_scaling_factor = LaunchConfiguration(
        "place_descent_velocity_scaling_factor"
    )
    place_descent_recovery_velocity_scaling_factor = LaunchConfiguration(
        "place_descent_recovery_velocity_scaling_factor"
    )
    place_descent_stage_count = LaunchConfiguration("place_descent_stage_count")
    place_descent_backend = LaunchConfiguration("place_descent_backend")
    servo_fault_injection_type = LaunchConfiguration(
        "servo_fault_injection_type"
    )
    servo_fault_injection_stage = LaunchConfiguration(
        "servo_fault_injection_stage"
    )
    servo_fault_injection_delay_s = LaunchConfiguration(
        "servo_fault_injection_delay_s"
    )
    enable_physical_disturbance = LaunchConfiguration(
        "enable_physical_disturbance"
    )
    physical_disturbance_stage = LaunchConfiguration(
        "physical_disturbance_stage"
    )
    physical_disturbance_delay_s = LaunchConfiguration(
        "physical_disturbance_delay_s"
    )
    physical_disturbance_duration_s = LaunchConfiguration(
        "physical_disturbance_duration_s"
    )
    physical_disturbance_force_x_n = LaunchConfiguration(
        "physical_disturbance_force_x_n"
    )
    physical_disturbance_force_y_n = LaunchConfiguration(
        "physical_disturbance_force_y_n"
    )
    physical_disturbance_force_z_n = LaunchConfiguration(
        "physical_disturbance_force_z_n"
    )
    pre_place_joint_replay_positions_csv = LaunchConfiguration(
        "pre_place_joint_replay_positions_csv"
    )
    obstacle_x = LaunchConfiguration("obstacle_x")
    obstacle_y = LaunchConfiguration("obstacle_y")
    obstacle_z = LaunchConfiguration("obstacle_z")
    obstacle_size_x = LaunchConfiguration("obstacle_size_x")
    obstacle_size_y = LaunchConfiguration("obstacle_size_y")
    obstacle_size_z = LaunchConfiguration("obstacle_size_z")
    diagnose_direct_path = LaunchConfiguration("diagnose_direct_path")
    require_direct_path_blocked = LaunchConfiguration("require_direct_path_blocked")
    use_ompl_for_place = LaunchConfiguration("use_ompl_for_place")
    use_cartesian_pre_place_transfer = LaunchConfiguration(
        "use_cartesian_pre_place_transfer"
    )
    pre_grasp_orientation_tolerance = LaunchConfiguration(
        "pre_grasp_orientation_tolerance"
    )
    use_camera_perception = LaunchConfiguration("use_camera_perception")
    use_rgbd_target_perception = LaunchConfiguration(
        "use_rgbd_target_perception"
    )
    marker_size_m = LaunchConfiguration("marker_size_m")
    object_center_offset_z_m = LaunchConfiguration(
        "object_center_offset_z_m"
    )
    grasp_preclose_max_target_drift_m = LaunchConfiguration(
        "grasp_preclose_max_target_drift_m"
    )
    grasp_height_offset = LaunchConfiguration("grasp_height_offset")
    gripper_closed_position = LaunchConfiguration("gripper_closed_position")
    enable_tactile_grasp_supervision = LaunchConfiguration(
        "enable_tactile_grasp_supervision"
    )
    enable_physical_grasp_verification = LaunchConfiguration(
        "enable_physical_grasp_verification"
    )
    release_clearance_height = LaunchConfiguration("release_clearance_height")
    ompl_execution_backend = LaunchConfiguration("ompl_execution_backend")
    enable_dynamic_replanning = LaunchConfiguration("enable_dynamic_replanning")
    maximum_dynamic_replans = LaunchConfiguration("maximum_dynamic_replans")
    enable_grasp_candidate_prevalidation = LaunchConfiguration(
        "enable_grasp_candidate_prevalidation"
    )
    stop_after_grasp_candidate_prevalidation = LaunchConfiguration(
        "stop_after_grasp_candidate_prevalidation"
    )
    execute_trajectories = LaunchConfiguration("execute_trajectories")
    visualize_only_execution = LaunchConfiguration("visualize_only_execution")
    execute_gripper = LaunchConfiguration("execute_gripper")
    use_fixed_home_start = LaunchConfiguration("use_fixed_home_start")
    pre_place_candidate_attempts = LaunchConfiguration(
        "pre_place_candidate_attempts"
    )
    direct_place_candidate_attempts = LaunchConfiguration(
        "direct_place_candidate_attempts"
    )
    run_pick_validator = LaunchConfiguration("run_pick_validator")
    grasp_candidate_prevalidation_max_rounds = LaunchConfiguration(
        "grasp_candidate_prevalidation_max_rounds"
    )
    grasp_candidate_prevalidation_samples_per_yaw = LaunchConfiguration(
        "grasp_candidate_prevalidation_samples_per_yaw"
    )
    grasp_candidate_min_obstacle_clearance_m = LaunchConfiguration(
        "grasp_candidate_min_obstacle_clearance_m"
    )
    restrict_grasp_yaw_to_nominal = LaunchConfiguration(
        "restrict_grasp_yaw_to_nominal"
    )
    force_grasp_yaw_offset = LaunchConfiguration("force_grasp_yaw_offset")
    forced_grasp_yaw_offset_deg = LaunchConfiguration(
        "forced_grasp_yaw_offset_deg"
    )
    rotate_equivalent_grasp_approach = LaunchConfiguration(
        "rotate_equivalent_grasp_approach"
    )
    defer_grasp_candidate_prevalidation_until_dynamic_replan = LaunchConfiguration(
        "defer_grasp_candidate_prevalidation_until_dynamic_replan"
    )
    enable_transfer_diagnostics = LaunchConfiguration(
        "enable_transfer_diagnostics"
    )
    transfer_diagnostics_csv_path = LaunchConfiguration(
        "transfer_diagnostics_csv_path"
    )
    transfer_diagnostics_summary_path = LaunchConfiguration(
        "transfer_diagnostics_summary_path"
    )
    transfer_diagnostics_label = LaunchConfiguration(
        "transfer_diagnostics_label"
    )
    package_share = get_package_share_directory("panda_manipulation")
    panda_moveit_share = get_package_share_directory(
        "moveit_resources_panda_moveit_config"
    )
    default_world = os.path.join(package_share, "worlds", "panda_table.sdf")
    default_gui_config = os.path.join(
        package_share,
        "config",
        "gazebo_demo.gui.config",
    )
    moveit_gazebo_launch = os.path.join(
        package_share,
        "launch",
        "moveit_gazebo.launch.py",
    )

    native_witness=os.environ.get('PANDA_NATIVE_PULSE_STREAM')
    lift_witness=os.environ.get('PANDA_NATIVE_LIFT_STREAM')
    finger_witness=os.environ.get('PANDA_NATIVE_FINGER_STREAM')
    carry_witness=os.environ.get('PANDA_NATIVE_CARRY_STREAM')
    if carry_witness and (native_witness or lift_witness or finger_witness or not os.path.isabs(carry_witness)):
        raise ValueError('carry witness requires one absolute standalone output path')
    if finger_witness and (native_witness or lift_witness or not os.path.isabs(finger_witness)):
        raise ValueError('finger witness requires one absolute standalone output path')
    if lift_witness and (native_witness or not os.path.isabs(lift_witness)):
        raise ValueError('lift witness requires one absolute standalone output path')
    if native_witness and (os.environ.get('PANDA_PASSIVE_JOINT_WINDOW')!='hand-pulse'
                           or not os.path.isabs(native_witness)):
        raise ValueError('native stream witness requires an isolated pulse and absolute private output')
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("gui_config", default_value=default_gui_config),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=os.path.join(panda_moveit_share, "launch", "moveit.rviz"),
            ),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("rgbd_minimum_top_area_ratio", default_value="0.0"),
            DeclareLaunchArgument('finger_contact_profile',default_value='stock',choices=list(FINGER_PROFILES)),
            DeclareLaunchArgument('enable_flat_transfer_duration_screen',default_value='false'),
            DeclareLaunchArgument('enable_flat_transfer_time_stretch',default_value='false'),
            DeclareLaunchArgument('enable_flat_transfer_spline_projection',default_value='false'),
            DeclareLaunchArgument('enable_projection_replan',default_value='false'),
            DeclareLaunchArgument('enable_acceleration_repair',default_value='false'),
            DeclareLaunchArgument('enable_first_pass_reference',default_value='false'),
            DeclareLaunchArgument('select_projection_reference',default_value='false'),
            DeclareLaunchArgument('transfer_geometric_hint_file',default_value=''),
            DeclareLaunchArgument('transfer_geometric_hint_sha256',default_value=''),
            DeclareLaunchArgument('enable_geometric_hint_lift_screen',default_value='false'),
            DeclareLaunchArgument('enable_velocity_limited_descent',default_value='false'),
            DeclareLaunchArgument('enable_continuous_loaded_descent',default_value='false'),
            DeclareLaunchArgument('enable_tilted_grasp_standoff',default_value='false'),
            DeclareLaunchArgument('center_pad_case',default_value='none',choices=['none','original','centered']),
            DeclareLaunchArgument('stopped_prefix_spec_json',default_value=''),
            DeclareLaunchArgument('enable_neutral_pre_place',default_value='false'),
            DeclareLaunchArgument('enable_lazy_pregrasp',default_value='false'),
            DeclareLaunchArgument('enable_calibrated_suffix',default_value='false'),
            DeclareLaunchArgument('calibrated_bridge_fixture_json',default_value=''),
            DeclareLaunchArgument('enable_low_attitude_transfer',default_value='false'),
            DeclareLaunchArgument('enable_reachable_pre_place',default_value='false'),
            DeclareLaunchArgument('enable_release_first_pre_place',default_value='false'),
            DeclareLaunchArgument('enable_transfer_duration_guard',default_value='false'),
            DeclareLaunchArgument("target_x", default_value="0.52"),
            DeclareLaunchArgument("target_y", default_value="0.0"),
            DeclareLaunchArgument("place_x", default_value="0.45"),
            DeclareLaunchArgument("place_y", default_value="-0.16"),
            DeclareLaunchArgument("grasp_candidate_policy", default_value="legacy", choices=["legacy", "shared_palm_v1"]),
            DeclareLaunchArgument('task_geometry_policy', default_value='legacy', choices=['legacy', 'shared_nominal_geometry_v1']),
            DeclareLaunchArgument('controlled_target_snapshot_file',default_value=''),
            DeclareLaunchArgument('physical_trace_path',default_value=''),
            DeclareLaunchArgument('observe_probe_contacts',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('observe_payload_rotation',default_value='false'),
            DeclareLaunchArgument('observe_carry_contacts',default_value='false'),
            DeclareLaunchArgument('grasp_selection_policy',default_value='none',choices=PYTHON_POLICIES),
            DeclareLaunchArgument('arm_timing_policy',default_value='none',choices=['none','shared_arm_timing_v1']),
            DeclareLaunchArgument('computation_budget_policy',default_value='none',choices=['none','shared_task_computation_budget_v1']),
            DeclareLaunchArgument('numeric_limits_policy',default_value='none',choices=['none','shared_planning_numeric_limits_v1']),
            DeclareLaunchArgument('pregrasp_probe_policy',default_value='none',choices=['none','shared_palm_pregrasp_1s_v1']),
            DeclareLaunchArgument('arm_action_deadline_policy',default_value='none',choices=['none','owned_arm_action_deadlines_v1']),
            DeclareLaunchArgument('loaded_transfer_watch_policy',default_value='none',choices=['none','owned_loaded_transfer_watch_v1']),
            DeclareLaunchArgument('loaded_start_alignment_policy',default_value='none',choices=['none','watched_loaded_start_alignment_v1']),
            DeclareLaunchArgument('loaded_hold_probe_policy',default_value='none',choices=['none','stationary_loaded_hold_v1']),
            DeclareLaunchArgument('carry_prefix_fixture_file',default_value=''),
            DeclareLaunchArgument('carry_prefix_fixture_sha256',default_value=''),
            DeclareLaunchArgument('enable_carry_prefix_join',default_value='false'),
            DeclareLaunchArgument('carry_prefix_execution_role',default_value='none'),
            DeclareLaunchArgument('loaded_transfer_pose_clock',default_value='receipt',choices=['receipt','acquisition']),
            DeclareLaunchArgument('diagnose_late_held_state',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('enable_held_dispatch',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('compact_held_read',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('batched_held_tail',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('slow_checked_carry',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('fixed_lift_time_profile',default_value='off',choices=['off','reference','stretch_6_5']),
            DeclareLaunchArgument('fixed_pad_diagnostic',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('fixed_pad_scene',default_value=''),
            DeclareLaunchArgument('stop_pad_urdf_sha256',default_value=''),
            DeclareLaunchArgument('held_gc_boundary',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('hand_executor_witness',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('held_executor_witness',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('defer_close_hold_gc',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('separate_rgbd_bridge',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('sdk_render_worker_profile',default_value='stock',
                                  choices=['stock','llvmpipe_workers_8']),
            Node(package='panda_manipulation_cpp',executable='held_state_reader',name='held_contact_tail_witness',output='screen',
                 condition=IfCondition(LaunchConfiguration('batched_held_tail')),
                 parameters=[dict(use_sim_time=True,tail_only=True,flat_pad_only=ParameterValue(
                     LaunchConfiguration('fixed_pad_diagnostic'),value_type=bool))]),
            Node(package='ros_gz_bridge',executable='parameter_bridge',name='gazebo_acquisition_pose_bridge',output='screen',
                 condition=IfCondition(PythonExpression(["'",LaunchConfiguration('loaded_transfer_pose_clock'),
                     "' == 'acquisition' or '",LaunchConfiguration('diagnose_late_held_state'),
                     "' == 'true' or '",LaunchConfiguration('enable_held_dispatch'),"' == 'true'"])),
                 parameters=[{'config_file':os.path.join(get_package_share_directory('panda_manipulation'),
                             'config','gazebo_acquisition_pose_bridge.yaml'),'override_timestamps_with_wall_time':False}]),
            Node(package='panda_manipulation_cpp',executable='held_state_reader',name='held_state_reader',output='screen',
                 condition=IfCondition(PythonExpression(["'",LaunchConfiguration('diagnose_late_held_state'),
                     "' == 'true' or '",LaunchConfiguration('enable_held_dispatch'),"' == 'true'"])),
                 parameters=[{'use_sim_time':True}]),
            DeclareLaunchArgument('command_clearance_policy',default_value='none',choices=['none','phase_world_clearance_v1']),
            DeclareLaunchArgument('arm_motion_cancel_probe',default_value='false'),
            DeclareLaunchArgument('owned_execute_trajectory',default_value='false'),
            DeclareLaunchArgument('computation_budget_fault_profile',default_value='none',choices=['none','pre_command_delay_41s_v1']),
            Node(package='panda_manipulation',executable='computation_budget_fault_observer',output='screen',
                parameters=[{'use_sim_time':True}],condition=IfCondition(PythonExpression([
                    "'",LaunchConfiguration('computation_budget_fault_profile'),"' != 'none'"]))),
            DeclareLaunchArgument('verify_workcell_fk',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('outside_branch_proposals',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('center_stock_pinch',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('model_palm_clearance',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('online_outside_connection',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('outside_shape_timing',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('outside_release_midpoints',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('stock_pitch_compensation',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('settled_transfer_handoff',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('require_scene_handoff',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('bound_transfer_derivatives',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('use_scene_origin',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('fresh_handoff_entry',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('outside_timing_directory',default_value=''),
            DeclareLaunchArgument('start_scene_admission_policy', default_value='none',
                                 choices=['none', 'shared_start_scene_admission_v1']),
            DeclareLaunchArgument("gripper_command_policy", default_value="legacy", choices=["legacy", "shared_hand_goals_v1"]),
            DeclareLaunchArgument("gripper_execution_policy", default_value="legacy", choices=["legacy", "shared_hand_execution_v1", "shared_hand_effort_execution_v2"]),
            DeclareLaunchArgument("hand_release_waveform", default_value="linear", choices=["linear", "quintic_release_v1"]),
            DeclareLaunchArgument("payload_contact_policy", default_value="legacy", choices=["legacy", "shared_payload_contacts_v1"]),
            DeclareLaunchArgument('owned_attachment_calibration_policy', default_value='auto',
                                 choices=['auto','python_owned_attachment_pose_calibration_v2']),
            DeclareLaunchArgument('payload_settling_policy',default_value='none',choices=['none','shared_payload_settling_v1','shared_payload_settling_reset_v2']),
            DeclareLaunchArgument('settling_disturbance_profile',default_value='none',choices=['none']+list(SETTLING_FAULT_PROFILES)),
            DeclareLaunchArgument('loaded_placement_margin_policy',default_value='none',choices=['none','hand_payload_goal_margin_5mm_v1']),
            DeclareLaunchArgument('open_reverse_branch_policy',default_value='none',choices=['none','planned_open_reverse_seed_v1']),
            DeclareLaunchArgument('loaded_reverse_branch_policy',default_value='none',choices=['none','private_loaded_reverse_seed_v1']),
            DeclareLaunchArgument('use_nominal_placement_ik_seed',default_value='false'),
            DeclareLaunchArgument('use_pre_place_first_ik_seed',default_value='false'),
            DeclareLaunchArgument('constrain_loaded_transfer_orientation',default_value='false'),
            DeclareLaunchArgument('loaded_transfer_tilt_profile',default_value='nominal',choices=LOADED_TILT_PROFILES),
            DeclareLaunchArgument('private_sparse_transfer_response',default_value='false'),
            DeclareLaunchArgument('private_corridor_sampling',default_value='false'),
            DeclareLaunchArgument('private_bounded_joint_search',default_value='false'),
            DeclareLaunchArgument('private_bounded_joint_clearance_screen',default_value='false'),
            DeclareLaunchArgument('private_nominal_timing_retry',default_value='false'),
            DeclareLaunchArgument('post_lift_refresh_policy',default_value='none',choices=['none','python_post_lift_owned_refresh_v1']),
            DeclareLaunchArgument('upright_grasp_policy',default_value='none',choices=['none','gravity_box_face_grasp_v1','gravity_box_face_seed_first_v2','gravity_box_face_seed_first_yaw90_v3']),
            DeclareLaunchArgument('upright_ik_prior_json',default_value=''),
            DeclareLaunchArgument('grip_compare_ik_prior_json',default_value=''),
            DeclareLaunchArgument('grip_compare_seed_only',default_value='false'),
            DeclareLaunchArgument('enable_scene_ranked_pregrasp',default_value='false'),
            DeclareLaunchArgument('grip_compare_prefix_json',default_value=''),
            DeclareLaunchArgument('endpoint_survey_policy',default_value='none',choices=['none','original_face_endpoint_survey_v1','goal_conditioned_wrist_endpoint_survey_v2','consistent_wrist_endpoint_survey_v3','original_contact_face_endpoint_survey_v4']),
            DeclareLaunchArgument('payload_recovery_policy', default_value='none', choices=['none', 'shared_failed_lift_recovery_v1']),
            DeclareLaunchArgument('recovery_disturbance_profile', default_value=DEFAULT_DISTURBANCE_PROFILE,
                                 choices=list(DISTURBANCE_PROFILES)),
            DeclareLaunchArgument('recovery_probe_disturbance', default_value='false'),
            DeclareLaunchArgument("shared_hand_cancel_probe", default_value="false"),
            DeclareLaunchArgument("shared_place_center_z", default_value="0.041"),
            DeclareLaunchArgument("obstacle_x", default_value="0.42"),
            DeclareLaunchArgument("obstacle_y", default_value="0.30"),
            DeclareLaunchArgument("obstacle_z", default_value="0.09"),
            DeclareLaunchArgument("obstacle_size_x", default_value="0.12"),
            DeclareLaunchArgument("obstacle_size_y", default_value="0.12"),
            DeclareLaunchArgument("obstacle_size_z", default_value="0.18"),
            DeclareLaunchArgument("static_environment_world", default_value=""),
            DeclareLaunchArgument(
                "scene_profile", default_value="simplified",
                choices=["simplified", "gazebo_world"],
            ),
            DeclareLaunchArgument("pre_place_candidate_height_step_m", default_value="0.0"),
            DeclareLaunchArgument("cube_symmetric_placement", default_value="false"),
            DeclareLaunchArgument("diagnose_rejected_descent", default_value="false"),
            DeclareLaunchArgument("diagnose_execution_descent", default_value="false"),
            DeclareLaunchArgument("observe_attachment_readback", default_value="false"),
            DeclareLaunchArgument("observe_home_feedback", default_value="false"),
            DeclareLaunchArgument("gazebo_server_backend", default_value="cli", choices=["cli", "native"]),
            DeclareLaunchArgument("move_group_lifecycle_fix", default_value="false"),
            DeclareLaunchArgument("enable_place_endpoint_precheck", default_value="false"),
            DeclareLaunchArgument("enable_loaded_path_precheck", default_value="false"),
            DeclareLaunchArgument("grasp_pitch_offset_deg", default_value="0.0"),
            DeclareLaunchArgument("diagnose_direct_path", default_value="false"),
            DeclareLaunchArgument("require_direct_path_blocked", default_value="false"),
            DeclareLaunchArgument("use_ompl_for_place", default_value="false"),
            DeclareLaunchArgument("direct_place_diagnostic", default_value="false"),
            DeclareLaunchArgument(
                "use_cartesian_pre_place_transfer",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "use_camera_perception",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "use_rgbd_target_perception",
                default_value="false",
            ),
            # Calibrated effective edge for the rendered 45 mm marker.
            DeclareLaunchArgument("marker_size_m", default_value="0.044"),
            DeclareLaunchArgument(
                "object_center_offset_z_m",
                default_value="-0.04",
            ),
            DeclareLaunchArgument(
                "grasp_preclose_max_target_drift_m",
                default_value="0.012",
            ),
            DeclareLaunchArgument(
                "grasp_height_offset",
                default_value="0.10",
            ),
            DeclareLaunchArgument(
                "gripper_closed_position",
                default_value=PythonExpression(["'0.024' if '", LaunchConfiguration("gripper_command_policy"),
                                                "' == 'shared_hand_goals_v1' else '0.022'"]),
            ),
            DeclareLaunchArgument("validate_plan_only_gripper", default_value="false"),
            DeclareLaunchArgument("plan_only_initial_finger_position", default_value="0.04"),
            DeclareLaunchArgument("gripper_open_position", default_value=PythonExpression([
                "'0.035' if '", LaunchConfiguration("gripper_command_policy"),
                "' == 'shared_hand_goals_v1' else '0.04'"])),
            DeclareLaunchArgument(
                "enable_tactile_grasp_supervision",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "enable_physical_grasp_verification",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "release_clearance_height",
                default_value="0.12",
            ),
            DeclareLaunchArgument(
                "pre_grasp_orientation_tolerance",
                default_value="0.35",
            ),
            DeclareLaunchArgument("ompl_execution_backend", default_value="move_group"),
            DeclareLaunchArgument("enable_dynamic_replanning", default_value="false"),
            DeclareLaunchArgument("maximum_dynamic_replans", default_value="2"),
            DeclareLaunchArgument(
                "ompl_velocity_scaling_factor",
                default_value="0.10",
            ),
            DeclareLaunchArgument(
                "payload_transfer_velocity_scaling_factor",
                default_value="0.03",
            ),
            DeclareLaunchArgument(
                "place_descent_velocity_scaling_factor",
                default_value="0.01",
            ),
            DeclareLaunchArgument(
                "place_descent_recovery_velocity_scaling_factor",
                default_value="0.02",
            ),
            DeclareLaunchArgument(
                "place_descent_stage_count",
                default_value="6",
            ),
            DeclareLaunchArgument(
                "place_descent_backend",
                default_value="cartesian",
                choices=["cartesian", "servo"],
            ),
            DeclareLaunchArgument(
                "servo_fault_injection_type",
                default_value="none",
                choices=["none", "contact_loss", "payload_drift"],
            ),
            DeclareLaunchArgument(
                "servo_fault_injection_stage",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "servo_fault_injection_delay_s",
                default_value="0.5",
            ),
            DeclareLaunchArgument(
                "enable_physical_disturbance",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_stage",
                default_value="3",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_delay_s",
                default_value="0.5",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_duration_s",
                default_value="0.10",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_force_x_n",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_force_y_n",
                default_value="2.0",
            ),
            DeclareLaunchArgument(
                "physical_disturbance_force_z_n",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "pre_place_joint_replay_positions_csv",
                default_value="",
            ),
            DeclareLaunchArgument(
                "enable_grasp_candidate_prevalidation",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "stop_after_grasp_candidate_prevalidation",
                default_value="false",
            ),
            DeclareLaunchArgument("execute_trajectories", default_value="true"),
            DeclareLaunchArgument(
                "visualize_only_execution",
                default_value="false",
            ),
            DeclareLaunchArgument("execute_gripper", default_value="true"),
            DeclareLaunchArgument("use_fixed_home_start", default_value="false"),
            DeclareLaunchArgument(
                "pre_place_candidate_attempts",
                default_value="4",
            ),
            DeclareLaunchArgument(
                "direct_place_candidate_attempts",
                default_value="4",
            ),
            DeclareLaunchArgument("run_pick_validator", default_value="true"),
            DeclareLaunchArgument(
                "grasp_candidate_prevalidation_max_rounds",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "grasp_candidate_prevalidation_samples_per_yaw",
                default_value="1",
            ),
            DeclareLaunchArgument(
                "grasp_candidate_min_obstacle_clearance_m",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "restrict_grasp_yaw_to_nominal",
                default_value="false",
            ),
            DeclareLaunchArgument("force_grasp_yaw_offset", default_value="false"),
            DeclareLaunchArgument(
                "forced_grasp_yaw_offset_deg",
                default_value="0.0",
            ),
            DeclareLaunchArgument(
                "rotate_equivalent_grasp_approach",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "defer_grasp_candidate_prevalidation_until_dynamic_replan",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "enable_transfer_diagnostics",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "transfer_diagnostics_csv_path",
                default_value="/tmp/panda_transfer_diagnostics.csv",
            ),
            DeclareLaunchArgument(
                "transfer_diagnostics_summary_path",
                default_value="/tmp/panda_transfer_diagnostics.json",
            ),
            DeclareLaunchArgument(
                "transfer_diagnostics_label",
                default_value="loaded",
            ),
            DeclareLaunchArgument(
                "planning_pipeline_id",
                default_value="ompl",
                choices=["ompl", "pilz_industrial_motion_planner", "stomp"],
            ),
            DeclareLaunchArgument(
                "planner_ids_csv",
                default_value=(
                    "RRTConnectkConfigDefault,"
                    "PRMkConfigDefault,"
                    "RRTstarkConfigDefault"
                ),
            ),
            OpaqueFunction(function=python_launch_binding),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(moveit_gazebo_launch),
                launch_arguments={
                    "gui": gui,
                    "gui_config": gui_config,
                    "rviz": rviz,
                    "rviz_config": rviz_config,
                    "world": world,
                    'finger_contact_profile':LaunchConfiguration('finger_contact_profile'),
                    'verify_workcell_fk':LaunchConfiguration('verify_workcell_fk'),
                    "gazebo_server_backend": LaunchConfiguration("gazebo_server_backend"),
                    'serial_controller_start':LaunchConfiguration('stock_pitch_compensation'),
                    'separate_rgbd_bridge':LaunchConfiguration('separate_rgbd_bridge'),
                    'sdk_render_worker_profile':LaunchConfiguration('sdk_render_worker_profile'),
                    'use_scene_origin':LaunchConfiguration('use_scene_origin'),
                    "move_group_lifecycle_fix": LaunchConfiguration("move_group_lifecycle_fix"),
                    'owned_execute_trajectory':LaunchConfiguration('owned_execute_trajectory'),
                    "run_smoke_test": "false",
                    "enable_start_scene_admission": PythonExpression([
                        "'", LaunchConfiguration('start_scene_admission_policy'), "' != 'none'"]),
                    "gate_start_scene_admission_discovery": LaunchConfiguration('fixed_pad_diagnostic'),
                    "guarded_scene_monitor_cadence": LaunchConfiguration('fixed_pad_diagnostic'),
                    "static_environment_world": LaunchConfiguration("static_environment_world"),
                    "scene_profile": LaunchConfiguration("scene_profile"),
                    "private_sparse_transfer_response": LaunchConfiguration("private_sparse_transfer_response"),
                    "private_corridor_sampling": LaunchConfiguration("private_corridor_sampling"),
                    "private_bounded_joint_search": LaunchConfiguration("private_bounded_joint_search"),
                    "private_bounded_joint_clearance_screen": LaunchConfiguration("private_bounded_joint_clearance_screen"),
                    "private_nominal_timing_retry": LaunchConfiguration("private_nominal_timing_retry"),
                    "enable_payload_prediction": PythonExpression([
                        "'", LaunchConfiguration('payload_contact_policy'), "' == 'shared_payload_contacts_v1'",
                    ]),
                    "enable_servo": PythonExpression(
                        ["'", place_descent_backend, "' == 'servo'"]
                    ),
                    "obstacle_x": obstacle_x,
                    "obstacle_y": obstacle_y,
                    "obstacle_z": obstacle_z,
                    "obstacle_size_x": obstacle_size_x,
                    "obstacle_size_y": obstacle_size_y,
                    "obstacle_size_z": obstacle_size_z,
                }.items(),
            ),
            Node(
                package="panda_manipulation",
                executable="aruco_pose_estimator",
                name="gazebo_target_pose",
                output="screen",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            use_camera_perception,
                            "'.lower() != 'true' and '",
                            use_rgbd_target_perception,
                            "'.lower() != 'true'",
                        ]
                    )
                ),
                parameters=[
                    {
                        "use_synthetic_pose": True,
                        "base_frame": "panda_link0",
                        "target_x_m": target_x,
                        "target_y_m": target_y,
                        "target_z_m": 0.04,
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="aruco_perception_validator",
                name="gazebo_aruco_perception_validator",
                output="screen",
                condition=IfCondition(use_camera_perception),
                parameters=[
                    {
                        "use_sim_time": True,
                        "required_samples": 10,
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="aruco_pose_estimator",
                name="gazebo_aruco_pose_estimator",
                output="screen",
                condition=IfCondition(use_camera_perception),
                parameters=[
                    {
                        "use_synthetic_pose": False,
                        "use_sim_time": True,
                        "base_frame": "panda_link0",
                        "camera_frame": "overhead_camera_optical_frame",
                        "marker_dictionary": "DICT_4X4_50",
                        "marker_id": 0,
                        "marker_size_m": marker_size_m,
                        "object_center_offset_z_m": object_center_offset_z_m,
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="rgbd_target_pose_estimator",
                name="gazebo_rgbd_target_pose_estimator",
                output="screen",
                condition=IfCondition(use_rgbd_target_perception),
                parameters=[
                    {
                        "use_sim_time": True,
                        "base_frame": "panda_link0",
                        "object_height_m": 0.08,
                        "minimum_red_area_px": 80.0,
                        "minimum_top_area_ratio": ParameterValue(
                            LaunchConfiguration("rgbd_minimum_top_area_ratio"), value_type=float
                        ),
                        "minimum_depth_points": 3,
                        # Fixed overhead-camera calibration from Gazebo truth.
                        # Keep estimator defaults at zero for real-camera use.
                        "rgb_x_bias_m": -0.00465,
                        "rgb_y_bias_m": -0.00050,
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="aruco_perception_validator",
                name="gazebo_rgbd_perception_validator",
                output="screen",
                condition=IfCondition(use_rgbd_target_perception),
                parameters=[
                    {
                        "use_sim_time": True,
                        "required_samples": 10,
                        "status_topic": "/rgbd_target_detection",
                        "result_topic": "/rgbd_target_perception_validation",
                        "source_name": "RGB-D markerless",
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="grasp_pose_generator",
                name="gazebo_grasp_pose_generator",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(PythonExpression([
                            "'", LaunchConfiguration('controlled_target_snapshot_file'), "' != ''"
                        ]), value_type=bool),
                        "grasp_candidate_policy": LaunchConfiguration("grasp_candidate_policy"),
                        "shared_place_center_z": ParameterValue(LaunchConfiguration("shared_place_center_z"), value_type=float),
                        'task_geometry_policy': LaunchConfiguration('task_geometry_policy'),
                        'controlled_target_snapshot_file': LaunchConfiguration('controlled_target_snapshot_file'),
                        "place_x": place_x,
                        "place_y": place_y,
                        # Keep an 8 mm table clearance before the staged
                        # release. This avoids both closed-gripper table drag
                        # and the unstable 15 mm free drop used previously.
                        "place_z": 0.153,
                        # Top-down grasp: stay centered in X/Y and descend from
                        # above so the open fingers surround rather than push the cube.
                        "approach_distance": 0.0,
                        # panda_hand is the palm frame. At 0.10 m above the cube
                        # center, the finger collision meshes overlap its side faces
                        # instead of touching only the upper edge.
                        "grasp_height_offset": grasp_height_offset,
                        "lift_distance": 0.10,
                        "pre_grasp_height_offset": 0.08,
                        # Lift vertically after release. A horizontal retreat can
                        # sweep the open fingers through the newly placed cube.
                        "retreat_height_offset": 0.08,
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="manipulation_marker_publisher",
                name="gazebo_manipulation_markers",
                output="screen",
            ),
            Node(package='panda_manipulation', executable='physical_disturbance_injector',
                 name='failed_lift_disturbance_injector', output='screen',
                 condition=IfCondition(PythonExpression([
                     "'", LaunchConfiguration('recovery_probe_disturbance'), "'.lower() == 'true' and '",
                     LaunchConfiguration('payload_recovery_policy'), "' == 'shared_failed_lift_recovery_v1'",
                 ])),
                 parameters=[dict(use_sim_time=True, trigger_step='cartesian_grasp_probe',
                                  recovery_disturbance_profile=recovery_profile,
                                  trigger_delay_s=fault_value('delay_s'), duration_s=fault_value('duration_s'),
                                  force_x_n=fault_value('force_n', 0), force_y_n=fault_value('force_n', 1),
                                  force_z_n=fault_value('force_n', 2))]),
            OpaqueFunction(function=settling_fixture),
            Node(
                package="panda_manipulation",
                executable="target_object_manager",
                name="gazebo_target_object_manager",
                condition=UnlessCondition(PythonExpression([
                    "'", LaunchConfiguration('payload_contact_policy'), "' == 'shared_payload_contacts_v1'",
                ])),
                output="screen",
                parameters=[
                    {
                        "manage_collision_object": True,
                        "publish_period_s": 0.2,
                        "use_live_release_pose": ParameterValue(
                            PythonExpression(
                                [
                                    "'",
                                    use_camera_perception,
                                    "'.lower() == 'true' or '",
                                    use_rgbd_target_perception,
                                    "'.lower() == 'true'",
                                ]
                            ),
                            value_type=bool,
                        ),
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="pick_plan_pipeline",
                name="gazebo_pick_pipeline",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(PythonExpression([
                            "'", LaunchConfiguration("gripper_execution_policy"),
                            "' in ('shared_hand_execution_v1', 'shared_hand_effort_execution_v2')",
                            " or '", enable_dynamic_replanning, "'.lower() in ('true', '1')",
                        ]), value_type=bool),
                        "plan_once": True,
                        "payload_contact_policy": LaunchConfiguration('payload_contact_policy'),
                        'payload_recovery_policy': LaunchConfiguration('payload_recovery_policy'),
                        "shared_hand_cancel_probe": ParameterValue(LaunchConfiguration("shared_hand_cancel_probe"), value_type=bool),
                        "execute_trajectories": ParameterValue(
                            execute_trajectories,
                            value_type=bool,
                        ),
                        "visualize_only_execution": ParameterValue(
                            visualize_only_execution,
                            value_type=bool,
                        ),
                        "ompl_execution_backend": ompl_execution_backend,
                        "enable_dynamic_replanning": enable_dynamic_replanning,
                        "maximum_dynamic_replans": maximum_dynamic_replans,
                        "enable_grasp_candidate_prevalidation": (
                            enable_grasp_candidate_prevalidation
                        ),
                        "stop_after_grasp_candidate_prevalidation": (
                            stop_after_grasp_candidate_prevalidation
                        ),
                        "restrict_grasp_yaw_to_nominal": ParameterValue(
                            restrict_grasp_yaw_to_nominal,
                            value_type=bool,
                        ),
                        "force_grasp_yaw_offset": ParameterValue(
                            force_grasp_yaw_offset,
                            value_type=bool,
                        ),
                        "forced_grasp_yaw_offset_deg": ParameterValue(
                            forced_grasp_yaw_offset_deg,
                            value_type=float,
                        ),
                        "rotate_equivalent_grasp_approach": ParameterValue(
                            rotate_equivalent_grasp_approach,
                            value_type=bool,
                        ),
                        "grasp_candidate_prevalidation_min_fraction": 0.98,
                        "grasp_candidate_min_obstacle_clearance_m": ParameterValue(
                            grasp_candidate_min_obstacle_clearance_m,
                            value_type=float,
                        ),
                        "grasp_candidate_prevalidation_max_rounds": ParameterValue(
                            grasp_candidate_prevalidation_max_rounds,
                            value_type=int,
                        ),
                        "grasp_candidate_prevalidation_samples_per_yaw": ParameterValue(
                            grasp_candidate_prevalidation_samples_per_yaw,
                            value_type=int,
                        ),
                        "grasp_candidate_prevalidation_scene_settle_s": 0.5,
                        "defer_grasp_candidate_prevalidation_until_dynamic_replan": (
                            defer_grasp_candidate_prevalidation_until_dynamic_replan
                        ),
                        "execute_gripper": ParameterValue(
                            execute_gripper,
                            value_type=bool,
                        ),
                        "gripper_execution_backend": "follow_joint_trajectory",
                        "gripper_action_name": (
                            "/panda_hand_controller/follow_joint_trajectory"
                        ),
                        "gripper_open_position": ParameterValue(
                            LaunchConfiguration("gripper_open_position"), value_type=float,
                        ),
                        "gripper_command_policy": LaunchConfiguration("gripper_command_policy"),
                        "gripper_execution_policy": LaunchConfiguration("gripper_execution_policy"),
                        "hand_release_waveform": LaunchConfiguration("hand_release_waveform"),
                        'owned_attachment_calibration_policy': LaunchConfiguration('owned_attachment_calibration_policy'),
                        'payload_settling_policy':LaunchConfiguration('payload_settling_policy'),
                        'loaded_placement_margin_policy':LaunchConfiguration('loaded_placement_margin_policy'),
                        'open_reverse_branch_policy':LaunchConfiguration('open_reverse_branch_policy'),
                        'loaded_reverse_branch_policy':LaunchConfiguration('loaded_reverse_branch_policy'),
                        'use_nominal_placement_ik_seed':ParameterValue(LaunchConfiguration('use_nominal_placement_ik_seed'),value_type=bool),
                        'use_pre_place_first_ik_seed':ParameterValue(LaunchConfiguration('use_pre_place_first_ik_seed'),value_type=bool),
                        'constrain_loaded_transfer_orientation':ParameterValue(LaunchConfiguration('constrain_loaded_transfer_orientation'),value_type=bool),
                        'loaded_transfer_tilt_profile':LaunchConfiguration('loaded_transfer_tilt_profile'),
                        'post_lift_refresh_policy':LaunchConfiguration('post_lift_refresh_policy'),
                        'upright_grasp_policy':LaunchConfiguration('upright_grasp_policy'),
                        'upright_ik_prior_json':ParameterValue(LaunchConfiguration('upright_ik_prior_json'),value_type=str),
                        'grip_compare_ik_prior_json':ParameterValue(LaunchConfiguration('grip_compare_ik_prior_json'),value_type=str),
                        'grip_compare_seed_only':ParameterValue(LaunchConfiguration('grip_compare_seed_only'),value_type=bool),
                        'enable_scene_ranked_pregrasp':ParameterValue(LaunchConfiguration('enable_scene_ranked_pregrasp'),value_type=bool),
                        'grip_compare_prefix_json':ParameterValue(LaunchConfiguration('grip_compare_prefix_json'),value_type=str),
                        'endpoint_survey_policy':LaunchConfiguration('endpoint_survey_policy'),
                        "validate_plan_only_gripper": ParameterValue(
                            LaunchConfiguration("validate_plan_only_gripper"), value_type=bool,
                        ),
                        "plan_only_initial_finger_position": ParameterValue(
                            LaunchConfiguration("plan_only_initial_finger_position"), value_type=float,
                        ),
                        # The 50 mm cube contacts near 0.025 m per finger. A 0.022 m
                        # target provides mild preload without a high-force overclose.
                        "gripper_closed_position": gripper_closed_position,
                        "enable_tactile_grasp_supervision": ParameterValue(
                            enable_tactile_grasp_supervision,
                            value_type=bool,
                        ),
                        "target_contact_topic": "/gazebo/target_cube/contacts",
                        "tactile_left_finger_token": "panda_leftfinger",
                        "tactile_right_finger_token": "panda_rightfinger",
                        "tactile_contact_settle_s": 0.2,
                        "tactile_contact_max_age_s": 0.75,
                        "tactile_release_max_retries": 1,
                        "release_object_max_horizontal_motion_m": 0.05,
                        "release_object_max_vertical_motion_m": 0.06,
                        "gripper_release_position": 0.028,
                        "gripper_release_settle_s": 0.5,
                        "gripper_motion_duration_s": 2.0,
                        "gripper_free_motion_max_retries": 1,
                        # A close command that times out without moving the
                        # fingers is retried in place before moving the arm.
                        "gripper_close_in_place_max_retries": 1,
                        "gripper_close_min_movement_m": 0.002,
                        "enable_physical_grasp_verification": ParameterValue(
                            enable_physical_grasp_verification,
                            value_type=bool,
                        ),
                        "physical_target_pose_topic": "/gazebo/target_pose",
                        "grasp_probe_lift_m": 0.03,
                        "grasp_probe_min_object_lift_m": 0.015,
                        "grasp_probe_settle_s": 0.5,
                        "release_settle_s": 2.0,
                        # Leave the released cube using a straight, orientation-
                        # preserving lift before any global return motion.
                        "release_clearance_height": release_clearance_height,
                        "pre_place_height_offset": 0.12,
                        "pre_place_candidate_attempts": ParameterValue(
                            pre_place_candidate_attempts,
                            value_type=int,
                        ),
                        "diagnose_rejected_descent": ParameterValue(
                            LaunchConfiguration("diagnose_rejected_descent"), value_type=bool
                        ),
                        "diagnose_execution_descent": ParameterValue(
                            LaunchConfiguration("diagnose_execution_descent"), value_type=bool
                        ),
                        "enable_place_endpoint_precheck": ParameterValue(
                            LaunchConfiguration("enable_place_endpoint_precheck"), value_type=bool
                        ),
                        "enable_loaded_path_precheck": ParameterValue(
                            LaunchConfiguration("enable_loaded_path_precheck"), value_type=bool
                        ),
                        "grasp_pitch_offset_deg": ParameterValue(
                            LaunchConfiguration("grasp_pitch_offset_deg"), value_type=float
                        ),
                        "grasp_candidate_policy": LaunchConfiguration("grasp_candidate_policy"),
                        "cube_symmetric_placement": ParameterValue(
                            LaunchConfiguration("cube_symmetric_placement"), value_type=bool
                        ),
                        "pre_place_candidate_height_step_m": ParameterValue(
                            LaunchConfiguration("pre_place_candidate_height_step_m"), value_type=float
                        ),
                        "pre_place_joint_replay_positions_csv": (
                            pre_place_joint_replay_positions_csv
                        ),
                        "pre_place_joint_replay_tolerance_rad": 0.005,
                        "direct_place_candidate_attempts": ParameterValue(
                            direct_place_candidate_attempts,
                            value_type=int,
                        ),
                        "place_transfer_max_joint_path_length": 4.5,
                        "payload_transfer_tolerance_m": 0.06,
                        "place_object_clearance_m": 0.008,
                        "place_feedback_tolerance_m": 0.05,
                        "place_feedback_max_correction_m": 0.12,
                        "place_feedback_max_retries": 1,
                        "place_feedback_settle_s": 0.5,
                        # Never drag a misplaced object across the table. Lift
                        # it clear, translate while suspended, then descend.
                        "place_feedback_recovery_height_m": 0.05,
                        "place_feedback_min_improvement_m": 0.005,
                        # Short measured-state segments limit lateral drift and
                        # stop at the first sign of payload slip before release.
                        "place_descent_stage_count": ParameterValue(
                            place_descent_stage_count,
                            value_type=int,
                        ),
                        "place_descent_backend": place_descent_backend,
                        "servo_descent_speed_mps": 0.01,
                        "servo_command_period_s": 0.02,
                        "servo_stage_position_tolerance_m": 0.002,
                        "servo_stage_timeout_margin_s": 2.0,
                        "servo_collision_limited_acceptance_m": 0.012,
                        "enable_servo_cartesian_fallback": True,
                        "servo_fault_injection_type": (
                            servo_fault_injection_type
                        ),
                        "servo_fault_injection_stage": ParameterValue(
                            servo_fault_injection_stage,
                            value_type=int,
                        ),
                        "servo_fault_injection_delay_s": ParameterValue(
                            servo_fault_injection_delay_s,
                            value_type=float,
                        ),
                        "place_descent_stage_max_horizontal_motion_m": 0.01,
                        "place_descent_stage_payload_tolerance_m": 0.015,
                        "place_descent_endpoint_orientation_tolerance_rad": 0.10,
                        # Wait for Gazebo joint/TF state to converge to the
                        # OMPL endpoint before beginning contact descent.
                        "place_descent_start_tolerance_m": 0.01,
                        "place_descent_start_poll_s": 0.2,
                        "place_descent_start_timeout_s": 3.0,
                        "place_descent_start_max_alignment_retries": 2,
                        "payload_transfer_velocity_scaling_factor": ParameterValue(
                            payload_transfer_velocity_scaling_factor,
                            value_type=float,
                        ),
                        "place_descent_velocity_scaling_factor": ParameterValue(
                            place_descent_velocity_scaling_factor,
                            value_type=float,
                        ),
                        "place_descent_recovery_velocity_scaling_factor": ParameterValue(
                            place_descent_recovery_velocity_scaling_factor,
                            value_type=float,
                        ),
                        "allow_ompl_release_retreat_fallback": True,
                        "release_retreat_max_joint_path_length": 1.5,
                        "return_home_after_success": True,
                        "return_home_scene_settle_s": 1.0,
                        # A rejected plan-only return path leaves the robot
                        # unchanged, so retry stochastic OMPL sampling without
                        # weakening collision validation.
                        "return_home_max_retries": 3,
                        # Allow the target collision-object removal to reach
                        # move_group before contact approach planning starts.
                        "approach_scene_settle_s": 0.5,
                        "object_attach_scene_settle_s": 0.5,
                        "require_planning_scene_ready": True,
                        "required_planning_scene_object_ids": [
                            "table",
                            "obstacle_block",
                        ],
                        "planning_scene_ready_timeout_s": 5.0,
                        "planning_scene_ready_poll_s": 0.2,
                        "grasp_probe_max_retries": ParameterValue(PythonExpression([
                            "1 if '",LaunchConfiguration('numeric_limits_policy'),"' != 'none' else 2"]),value_type=int),
                        "preclose_recenter_max_retries": 2,
                        "grasp_preclose_max_target_drift_m": (
                            grasp_preclose_max_target_drift_m
                        ),
                        "grasp_recovery_max_translation_m": 0.10,
                        # Unequal dual-finger contact estimates lateral object
                        # offset and recenters the next grasp in the hand frame.
                        "grasp_finger_asymmetry_correction_gain": 1.0,
                        "grasp_finger_asymmetry_min_m": 0.001,
                        "grasp_finger_max_correction_m": 0.004,
                        "use_fixed_home_start": ParameterValue(
                            use_fixed_home_start,
                            value_type=bool,
                        ),
                        "reset_to_home_before_execute": False,
                        "fail_on_start_state_mismatch": True,
                        "execution_start_tolerance": 0.05,
                        "joint_state_wait_timeout_s": 10.0,
                        # OMPL can occasionally sample a path that MoveIt's final
                        # dense collision validation rejects. Replan from the same
                        # unchanged state; never execute the rejected trajectory.
                        "ompl_invalid_plan_retries": 2,
                        # OMPL must finish close enough that the final alignment
                        # remains a short, safe motion above the target.
                        "position_tolerance": 0.01,
                        'task_geometry_policy': LaunchConfiguration('task_geometry_policy'),
                        'controlled_target_snapshot_file': LaunchConfiguration('controlled_target_snapshot_file'),
                        'prefer_local_controlled_candidates': True,
                        'local_candidate_place_x': ParameterValue(place_x, value_type=float),
                        'local_candidate_place_y': ParameterValue(place_y, value_type=float),
                        'local_candidate_place_z': ParameterValue(
                            LaunchConfiguration('shared_place_center_z'), value_type=float),
                        'cartesian_max_step': ParameterValue(PythonExpression([
                            "0.005 if '", LaunchConfiguration('task_geometry_policy'), "' != 'legacy' else 0.01"]), value_type=float),
                        "cartesian_min_fraction": ParameterValue(PythonExpression([
                            "1.0 if '", LaunchConfiguration('task_geometry_policy'), "' != 'legacy' else 0.7"]), value_type=float),
                        'start_scene_admission_policy': LaunchConfiguration('start_scene_admission_policy'),
                        'verify_workcell_fk':ParameterValue(LaunchConfiguration('verify_workcell_fk'),value_type=bool),
                        'outside_branch_proposals':ParameterValue(LaunchConfiguration('outside_branch_proposals'),value_type=bool),
                        'center_stock_pinch':ParameterValue(LaunchConfiguration('center_stock_pinch'),value_type=bool),
                        'model_palm_clearance':ParameterValue(LaunchConfiguration('model_palm_clearance'),value_type=bool),
                        'online_outside_connection':ParameterValue(LaunchConfiguration('online_outside_connection'),value_type=bool),
                        'outside_shape_timing':ParameterValue(LaunchConfiguration('outside_shape_timing'),value_type=bool),
                        'outside_release_midpoints':ParameterValue(LaunchConfiguration('outside_release_midpoints'),value_type=bool),
                        'stock_pitch_compensation':ParameterValue(LaunchConfiguration('stock_pitch_compensation'),value_type=bool),
                        'settled_transfer_handoff':ParameterValue(LaunchConfiguration('settled_transfer_handoff'),value_type=bool),
                        'require_scene_handoff':ParameterValue(LaunchConfiguration('require_scene_handoff'),value_type=bool),
                        'bound_transfer_derivatives':ParameterValue(LaunchConfiguration('bound_transfer_derivatives'),value_type=bool),
                        'use_scene_origin':ParameterValue(LaunchConfiguration('use_scene_origin'),value_type=bool),
                        'diagnose_late_held_state':ParameterValue(LaunchConfiguration('diagnose_late_held_state'),value_type=bool),
                        'enable_held_dispatch':ParameterValue(LaunchConfiguration('enable_held_dispatch'),value_type=bool),
                        'compact_held_read':ParameterValue(LaunchConfiguration('compact_held_read'),value_type=bool),
                        'batched_held_tail':ParameterValue(LaunchConfiguration('batched_held_tail'),value_type=bool),
                        'slow_checked_carry':ParameterValue(LaunchConfiguration('slow_checked_carry'),value_type=bool),
                        'fixed_lift_time_profile':ParameterValue(
                            LaunchConfiguration('fixed_lift_time_profile'), value_type=str),
                        'fixed_pad_diagnostic':ParameterValue(LaunchConfiguration('fixed_pad_diagnostic'),value_type=bool),
                        'fixed_pad_scene':ParameterValue(LaunchConfiguration('fixed_pad_scene'),value_type=str),
                        'stop_pad_urdf_sha256':ParameterValue(LaunchConfiguration('stop_pad_urdf_sha256'),value_type=str),
                        'held_gc_boundary':ParameterValue(LaunchConfiguration('held_gc_boundary'),value_type=bool),
                        'hand_executor_witness':ParameterValue(LaunchConfiguration('hand_executor_witness'),value_type=bool),
                        'held_executor_witness':ParameterValue(LaunchConfiguration('held_executor_witness'),value_type=bool),
                        'defer_close_hold_gc':ParameterValue(LaunchConfiguration('defer_close_hold_gc'),value_type=bool),
                        'fresh_handoff_entry':ParameterValue(LaunchConfiguration('fresh_handoff_entry'),value_type=bool),
                        'outside_timing_directory':ParameterValue(LaunchConfiguration('outside_timing_directory'),value_type=str),
                        'admission_description_sha256':ParameterValue(LaunchConfiguration('python_expected_robot_description_sha256'),value_type=str),
                        'admission_semantic_sha256':ParameterValue(LaunchConfiguration('python_expected_robot_description_semantic_sha256'),value_type=str),
                        'admission_world_sha256':ParameterValue(LaunchConfiguration('python_expected_world_sha256'),value_type=str),
                        'admission_fk_xml':ParameterValue(LaunchConfiguration('python_fk_xml'),value_type=str),
                        'grasp_selection_policy': LaunchConfiguration('grasp_selection_policy'),
                        'arm_timing_policy': LaunchConfiguration('arm_timing_policy'),
                        'computation_budget_policy': LaunchConfiguration('computation_budget_policy'),
                        'numeric_limits_policy': LaunchConfiguration('numeric_limits_policy'),
                        'pregrasp_probe_policy': LaunchConfiguration('pregrasp_probe_policy'),
                        'arm_action_deadline_policy': LaunchConfiguration('arm_action_deadline_policy'),
                        'loaded_transfer_watch_policy': LaunchConfiguration('loaded_transfer_watch_policy'),
                        'loaded_start_alignment_policy': LaunchConfiguration('loaded_start_alignment_policy'),
                        'loaded_hold_probe_policy': LaunchConfiguration('loaded_hold_probe_policy'),
                        'carry_prefix_fixture_file': ParameterValue(LaunchConfiguration('carry_prefix_fixture_file'),value_type=str),
                        'carry_prefix_fixture_sha256': ParameterValue(LaunchConfiguration('carry_prefix_fixture_sha256'),value_type=str),
                        'enable_carry_prefix_join': ParameterValue(LaunchConfiguration('enable_carry_prefix_join'),value_type=bool),
                        'carry_prefix_execution_role': ParameterValue(LaunchConfiguration('carry_prefix_execution_role'),value_type=str),
                        'loaded_transfer_pose_clock': ParameterValue(LaunchConfiguration('loaded_transfer_pose_clock'),value_type=str),
                        'loaded_transfer_pose_world_file': ParameterValue(world,value_type=str),
                        'finger_contact_profile': ParameterValue(LaunchConfiguration('finger_contact_profile'),value_type=str),
                        'enable_flat_transfer_duration_screen': ParameterValue(LaunchConfiguration('enable_flat_transfer_duration_screen'),value_type=bool),
                        'enable_flat_transfer_time_stretch': ParameterValue(LaunchConfiguration('enable_flat_transfer_time_stretch'),value_type=bool),
                        'enable_flat_transfer_spline_projection': ParameterValue(LaunchConfiguration('enable_flat_transfer_spline_projection'),value_type=bool),
                        'enable_projection_replan': ParameterValue(LaunchConfiguration('enable_projection_replan'),value_type=bool),
                        'enable_acceleration_repair': ParameterValue(LaunchConfiguration('enable_acceleration_repair'),value_type=bool),
                        'enable_first_pass_reference': ParameterValue(LaunchConfiguration('enable_first_pass_reference'),value_type=bool),
                        'select_projection_reference': ParameterValue(LaunchConfiguration('select_projection_reference'),value_type=bool),
                        'transfer_geometric_hint_file': ParameterValue(LaunchConfiguration('transfer_geometric_hint_file'),value_type=str),
                        'transfer_geometric_hint_sha256': ParameterValue(LaunchConfiguration('transfer_geometric_hint_sha256'),value_type=str),
                        'enable_geometric_hint_lift_screen': ParameterValue(LaunchConfiguration('enable_geometric_hint_lift_screen'),value_type=bool),
                        'enable_velocity_limited_descent': ParameterValue(LaunchConfiguration('enable_velocity_limited_descent'),value_type=bool),
                        'enable_continuous_loaded_descent': ParameterValue(
                            LaunchConfiguration('enable_continuous_loaded_descent'),value_type=bool),
                        'enable_transfer_duration_guard': ParameterValue(
                            LaunchConfiguration('enable_transfer_duration_guard'),value_type=bool),
                        'enable_tilted_grasp_standoff': ParameterValue(
                            LaunchConfiguration('enable_tilted_grasp_standoff'),value_type=bool),
                        'center_pad_case':ParameterValue(LaunchConfiguration('center_pad_case'),value_type=str),
                        'stopped_prefix_spec_json':ParameterValue(LaunchConfiguration('stopped_prefix_spec_json'),value_type=str),
                        'enable_neutral_pre_place': ParameterValue(
                            LaunchConfiguration('enable_neutral_pre_place'),value_type=bool),
                        'enable_lazy_pregrasp': ParameterValue(
                            LaunchConfiguration('enable_lazy_pregrasp'),value_type=bool),
                        'enable_calibrated_suffix': ParameterValue(
                            LaunchConfiguration('enable_calibrated_suffix'),value_type=bool),
                        'calibrated_bridge_fixture_json': ParameterValue(
                            LaunchConfiguration('calibrated_bridge_fixture_json'),value_type=str),
                        'enable_low_attitude_transfer': ParameterValue(
                            LaunchConfiguration('enable_low_attitude_transfer'),value_type=bool),
                        'enable_reachable_pre_place': ParameterValue(
                            LaunchConfiguration('enable_reachable_pre_place'),value_type=bool),
                        'enable_release_first_pre_place': ParameterValue(
                            LaunchConfiguration('enable_release_first_pre_place'),value_type=bool),
                        'command_clearance_policy':LaunchConfiguration('command_clearance_policy'),
                        'arm_motion_cancel_probe':ParameterValue(LaunchConfiguration('arm_motion_cancel_probe'),value_type=bool),
                        'planning_attempts':ParameterValue(PythonExpression([
                            "1 if '",LaunchConfiguration('numeric_limits_policy'),"' != 'none' else 20"]),value_type=int),
                        'allowed_planning_time':ParameterValue(PythonExpression([
                            "5.0 if '",LaunchConfiguration('numeric_limits_policy'),"' != 'none' else 8.0"]),value_type=float),
                        'computation_budget_fault_profile': LaunchConfiguration('computation_budget_fault_profile'),
                        "cartesian_avoid_collisions": True,
                        "diagnose_direct_path_to_pre_grasp": diagnose_direct_path,
                        "require_direct_path_blocked": require_direct_path_blocked,
                        "use_ompl_for_place": use_ompl_for_place,
                        "direct_place_diagnostic": ParameterValue(LaunchConfiguration('direct_place_diagnostic'), value_type=bool),
                        "use_cartesian_pre_place_transfer": (
                            use_cartesian_pre_place_transfer
                        ),
                        "cartesian_velocity_scaling_factor": 0.12,
                        "cartesian_acceleration_scaling_factor": 0.12,
                        # Final contact approach is slower than lift and transfer
                        # motion so the open fingers do not strike a free object.
                        "contact_approach_velocity_scaling_factor": 0.05,
                        "contact_approach_acceleration_scaling_factor": 0.05,
                        "enable_cartesian_approach_recovery": True,
                        "approach_recovery_ratio": 0.5,
                        "pre_grasp_orientation_tolerance": (
                            pre_grasp_orientation_tolerance
                        ),
                        "planning_pipeline_id": planning_pipeline_id,
                        "planner_ids_csv": planner_ids_csv,
                        "ompl_velocity_scaling_factor": ParameterValue(
                            PythonExpression(["0.15 if '",LaunchConfiguration('numeric_limits_policy'),
                                "' != 'none' else float('",ompl_velocity_scaling_factor,"')"]),
                            value_type=float,
                        ),
                    }
                ],
            ),
            Node(package="panda_manipulation", executable="hand_stop_feedback_observer",
                 name="hand_stop_feedback_observer", output="screen",
                 condition=IfCondition(LaunchConfiguration("shared_hand_cancel_probe")),
                 parameters=[{"use_sim_time": True}]),
            Node(package='panda_manipulation',executable='arm_stop_feedback_observer',
                 name='arm_stop_feedback_observer',output='screen',
                 condition=IfCondition(LaunchConfiguration('arm_motion_cancel_probe')),
                 parameters=[{'use_sim_time':True}]),
            Node(
                package="panda_manipulation",
                executable="physical_disturbance_injector",
                name="physical_disturbance_injector",
                output="screen",
                condition=IfCondition(enable_physical_disturbance),
                parameters=[
                    {
                        "use_sim_time": True,
                        "trigger_stage": ParameterValue(
                            physical_disturbance_stage,
                            value_type=int,
                        ),
                        "trigger_delay_s": ParameterValue(
                            physical_disturbance_delay_s,
                            value_type=float,
                        ),
                        "duration_s": ParameterValue(
                            physical_disturbance_duration_s,
                            value_type=float,
                        ),
                        "force_x_n": ParameterValue(
                            physical_disturbance_force_x_n,
                            value_type=float,
                        ),
                        "force_y_n": ParameterValue(
                            physical_disturbance_force_y_n,
                            value_type=float,
                        ),
                        "force_z_n": ParameterValue(
                            physical_disturbance_force_z_n,
                            value_type=float,
                        ),
                    }
                ],
            ),
            Node(
                package="panda_manipulation",
                executable="gazebo_pick_validator",
                name="gazebo_pick_validator",
                output="screen",
                condition=IfCondition(run_pick_validator),
                parameters=[{"place_x": place_x, "place_y": place_y,
                             'observe_probe_contacts':ParameterValue(LaunchConfiguration('observe_probe_contacts'),value_type=bool),
                             "physical_trace_path": ParameterValue(LaunchConfiguration('physical_trace_path'),value_type=str)}],
            ),
            Node(
                package="panda_manipulation",
                executable="attachment_readback_observer",
                output="screen",
                condition=IfCondition(LaunchConfiguration("observe_attachment_readback")),
            ),
            Node(
                package="panda_manipulation",
                executable="home_feedback_observer",
                output="screen",
                condition=IfCondition(LaunchConfiguration("observe_home_feedback")),
            ),
            Node(
                package="panda_manipulation",
                executable="transfer_diagnostics_recorder",
                name="transfer_diagnostics_recorder",
                output="screen",
                condition=IfCondition(enable_transfer_diagnostics),
                parameters=[
                    {
                        "use_sim_time": True,
                        "csv_path": transfer_diagnostics_csv_path,
                        "summary_path": transfer_diagnostics_summary_path,
                        "label": transfer_diagnostics_label,
                        "payload_drift_threshold_m": 0.015,
                        "observe_payload_rotation": ParameterValue(LaunchConfiguration('observe_payload_rotation'),value_type=bool),
                        "observe_carry_contacts": ParameterValue(LaunchConfiguration('observe_carry_contacts'),value_type=bool),
                    }
                ],
            ),
            *([Node(package='panda_manipulation_cpp',executable='pulse_stream_witness',output='screen',
                    parameters=[dict(use_sim_time=True,output=native_witness)])] if native_witness else []),
            *([Node(package='panda_manipulation_cpp',executable='pulse_stream_witness',name='lift_stream_witness',output='screen',
                    parameters=[dict(use_sim_time=True,output=lift_witness,capture_mode='lift')])] if lift_witness else []),
            *([Node(package='panda_manipulation_cpp',executable='pulse_stream_witness',name='finger_stream_witness',output='screen',
                    parameters=[dict(use_sim_time=True,output=finger_witness,capture_mode='finger_hold')])] if finger_witness else []),
            *([Node(package='panda_manipulation_cpp',executable='pulse_stream_witness',name='carry_stream_witness',output='screen',
                    parameters=[dict(use_sim_time=True,output=carry_witness,capture_mode='carry')])] if carry_witness else []),
        ]
    )
