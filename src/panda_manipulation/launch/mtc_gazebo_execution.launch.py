"""Run the opt-in, simulation-only MTC controller adapter with RGB-D input."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotEqualsSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from panda_manipulation.settling_disturbance import PROFILES as SETTLING_FAULT_PROFILES, launch_fixture as settling_fixture
from panda_manipulation.calibration_refresh_stress import PROFILES as REFRESH_STRESS_PROFILES,launch_fixture as refresh_stress_fixture


def native_probe_disturbance(context):
    profile = LaunchConfiguration('native_probe_force_profile').perform(context)
    if profile == 'none':
        return []
    if LaunchConfiguration('native_lift_probe_policy').perform(context) != 'native_measured_lift_probe_v1':
        raise ValueError('native physical disturbance requires the measured lift probe')
    from panda_manipulation.shared_recovery import disturbance_spec
    spec = disturbance_spec(profile)
    return [Node(package='panda_manipulation', executable='physical_disturbance_injector',
                 name='failed_lift_disturbance_injector', output='screen', parameters=[{
                     'use_sim_time': True, 'trigger_step': spec['trigger_step'],
                     'recovery_disturbance_profile': profile, 'trigger_delay_s': spec['delay_s'],
                     'duration_s': spec['duration_s'], 'target_model_name': spec['target'],
                     'force_x_n': spec['force_n'][0], 'force_y_n': spec['force_n'][1],
                     'force_z_n': spec['force_n'][2]}])]


def native_peer_model(context):
    import re
    from panda_manipulation.finger_contact_geometry import native_fixed_pad_scope,pad_source_binding,require_pad_stop
    value=LaunchConfiguration('peer_flat_pad_urdf_sha256').perform(context)
    if value and not re.fullmatch('[0-9a-f]{64}',value):raise ValueError('invalid peer URDF hash')
    get=lambda name:LaunchConfiguration(name).perform(context)
    scene=get('fixed_pad_scene')
    if value and get('native_arm_cancel_probe')=='true':
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        require_pad_stop(load_snapshot(get('controlled_target_snapshot_file')),value,
            guarded=(not scene and all(get(k)=='true' for k in ('verify_workcell_fk','owned_execute_trajectory',
                'verify_execution_scene','separate_rgbd_bridge')) and get('native_hand_cancel_probe')=='false'
                and get('sdk_render_worker_profile')=='llvmpipe_workers_8'
                and get('gripper_execution_policy')=='shared_hand_effort_execution_v2'
                and get('hand_release_waveform')=='quintic_release_v1'))
    if scene:
        from panda_manipulation.controlled_target_snapshot import load_snapshot
        snapshot=load_snapshot(get('controlled_target_snapshot_file'))
    else:snapshot=None
    native_fixed_pad_scope(scene,value,
        guarded=(all(get(key)=='true' for key in ('native_center_stock_pinch','native_postplan_hold',
            'stock_pitch_compensation','native_release_midpoints','verify_execution_scene','owned_execute_trajectory'))
            and get('sdk_render_worker_profile')=='llvmpipe_workers_8'),
        hand=get('gripper_execution_policy'),release=get('hand_release_waveform'),binding=pad_source_binding(snapshot))
    return [SetLaunchConfiguration('native_finger_contact_profile','flat_pad_v1' if value else 'stock')]


def native_source_fault(context):
    profile = LaunchConfiguration('native_source_fault_profile').perform(context)
    if profile == 'none':
        return []
    if LaunchConfiguration('native_recovery_policy').perform(context) != 'native_failed_lift_recovery_v1':
        raise ValueError('source fault fixture requires bounded native recovery')
    return [Node(package='panda_manipulation_cpp', executable='native_source_fault_fixture',
                 output='screen', parameters=[{'profile': profile, 'use_sim_time': True}])]


def generate_launch_description():
    share = get_package_share_directory('panda_manipulation')
    world = LaunchConfiguration('world')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'panda_table.sdf')),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('place_x', default_value='0.45'),
        DeclareLaunchArgument('place_y', default_value='-0.08'),
        DeclareLaunchArgument('grasp_candidate_policy', default_value='legacy', choices=['legacy', 'shared_palm_v1']),
        DeclareLaunchArgument('gripper_command_policy', default_value='legacy', choices=['legacy', 'shared_hand_goals_v1']),
        DeclareLaunchArgument('gripper_execution_policy', default_value='legacy',
                              choices=['legacy', 'shared_hand_execution_v1', 'shared_hand_effort_execution_v2']),
        DeclareLaunchArgument('hand_release_waveform', default_value='linear', choices=['linear', 'quintic_release_v1']),
        DeclareLaunchArgument('separate_rgbd_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sdk_render_worker_profile',default_value='stock',
                              choices=['stock','llvmpipe_workers_8']),
        DeclareLaunchArgument('native_hand_cancel_probe', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('native_arm_cancel_probe',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('command_clearance_policy',default_value='none',choices=['none','phase_world_clearance_v1']),
        DeclareLaunchArgument('owned_execute_trajectory',default_value='false'),
        DeclareLaunchArgument('verify_execution_scene', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('payload_contact_policy', default_value='legacy', choices=['legacy', 'shared_payload_contacts_v1']),
        DeclareLaunchArgument('native_lift_probe_policy', default_value='none', choices=['none', 'native_measured_lift_probe_v1']),
        DeclareLaunchArgument('native_recovery_policy', default_value='none', choices=['none', 'native_failed_lift_recovery_v1']),
        DeclareLaunchArgument('task_geometry_policy', default_value='legacy', choices=['legacy', 'shared_nominal_geometry_v1']),
        DeclareLaunchArgument('controlled_target_snapshot_file',default_value=''),
        DeclareLaunchArgument('physical_trace_path',default_value=''),
        DeclareLaunchArgument('observe_payload_rotation',default_value='false'),
        DeclareLaunchArgument('grasp_selection_policy',default_value='none',choices=['none','upright_cost_bias_v1']),
        DeclareLaunchArgument('arm_timing_policy',default_value='none',choices=['none','shared_arm_timing_v1']),
        DeclareLaunchArgument('computation_budget_policy',default_value='none',choices=['none','shared_task_computation_budget_v1']),
        DeclareLaunchArgument('numeric_limits_policy',default_value='none',choices=['none','shared_planning_numeric_limits_v1']),
        DeclareLaunchArgument('native_transfer_wall_fit_profile',default_value='none',choices=['none','gazebo_rtf_055_v1']),
        DeclareLaunchArgument('computation_budget_fault_profile',default_value='none',choices=['none','pre_command_delay_41s_v1']),
        Node(package='panda_manipulation',executable='computation_budget_fault_observer',output='screen',
            remappings=[('/pick_plan_result','/mtc_plan_result')],parameters=[{'use_sim_time':True}],
            condition=IfCondition(PythonExpression(["'",LaunchConfiguration('computation_budget_fault_profile'),"' != 'none'"]))),
        DeclareLaunchArgument('native_calibration_refresh_policy',default_value='none',choices=['none','native_unapplied_suffix_refresh_v1']),
        DeclareLaunchArgument('native_payload_calibration_policy', default_value='none',
            choices=['none', 'native_measured_attachment_suffix_v1', 'native_measured_attachment_pose_suffix_v2']),
        DeclareLaunchArgument('payload_settling_policy',default_value='none',choices=['none','shared_payload_settling_v1','shared_payload_settling_reset_v2']),
        DeclareLaunchArgument('settling_disturbance_profile',default_value='none',choices=['none']+list(SETTLING_FAULT_PROFILES)),
        DeclareLaunchArgument('calibration_refresh_stress_profile',default_value='none',choices=['none']+list(REFRESH_STRESS_PROFILES)),
        DeclareLaunchArgument('transfer_diagnostics_csv_path',default_value='/tmp/native_transfer_diagnostics.csv'),
        DeclareLaunchArgument('transfer_diagnostics_summary_path',default_value='/tmp/native_transfer_diagnostics.json'),
        DeclareLaunchArgument('verify_workcell_fk',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('native_center_stock_pinch',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('native_model_palm_clearance',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('native_release_midpoints',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('stock_pitch_compensation',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('native_postplan_hold',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('start_scene_admission_policy',default_value='none',
                              choices=['none','shared_start_scene_admission_v1']),
        DeclareLaunchArgument('native_source_fault_profile', default_value='none',
            choices=['none', 'source_absent_v1', 'source_timeout_v1', 'source_diff_v1', 'source_acm_v1']),
        DeclareLaunchArgument('native_probe_force_profile', default_value='none', choices=['none', 'probe_down_8n_v1', 'probe_down_16n_v1','probe_down_8n_full_probe_v1']),
        DeclareLaunchArgument('model_evidence_file', default_value=''),
        DeclareLaunchArgument('peer_flat_pad_urdf_sha256',default_value=''),
        DeclareLaunchArgument('fixed_pad_scene',default_value=''),
        DeclareLaunchArgument('gazebo_server_backend', default_value='cli', choices=['cli', 'native']),
        DeclareLaunchArgument('move_group_lifecycle_fix', default_value='false'),
        OpaqueFunction(function=native_probe_disturbance),
        OpaqueFunction(function=native_source_fault),
        OpaqueFunction(function=native_peer_model),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'moveit_gazebo.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                'world': world, 'run_smoke_test': 'false', 'scene_profile': 'gazebo_world',
                'include_target_collision': 'false',
                'finger_contact_profile':LaunchConfiguration('native_finger_contact_profile'),
                'verify_workcell_fk':LaunchConfiguration('verify_workcell_fk'),
                'enable_start_scene_admission': PythonExpression([
                    "'", LaunchConfiguration('start_scene_admission_policy'), "' != 'none'"]),
                'gate_start_scene_admission_discovery': NotEqualsSubstitution(
                    LaunchConfiguration('fixed_pad_scene'), ''),
                'guarded_scene_monitor_cadence': NotEqualsSubstitution(
                    LaunchConfiguration('fixed_pad_scene'), ''),
                'trace_admission_timing': 'true',
                'gazebo_server_backend': LaunchConfiguration('gazebo_server_backend'),
                'serial_controller_start':LaunchConfiguration('stock_pitch_compensation'),
                'move_group_lifecycle_fix': LaunchConfiguration('move_group_lifecycle_fix'),
                'owned_execute_trajectory':LaunchConfiguration('owned_execute_trajectory'),
                'separate_rgbd_bridge':LaunchConfiguration('separate_rgbd_bridge'),
                'sdk_render_worker_profile':LaunchConfiguration('sdk_render_worker_profile'),
            }.items(),
        ),
        Node(package='panda_manipulation', executable='rgbd_target_pose_estimator', output='screen',
             parameters=[{'use_sim_time': True, 'base_frame': 'panda_link0', 'object_height_m': 0.08,
                          'minimum_depth_points': 3, 'rgb_x_bias_m': -0.00465, 'rgb_y_bias_m': -0.00050}]),
        Node(package='panda_manipulation', executable='transfer_diagnostics_recorder',output='screen',
             condition=IfCondition(LaunchConfiguration('observe_payload_rotation')),
             remappings=[('/pick_plan_result','/mtc_plan_result')],
             parameters=[{'use_sim_time':True,'observe_payload_rotation':True,'label':'native_rotation_control',
                          'csv_path':ParameterValue(LaunchConfiguration('transfer_diagnostics_csv_path'),value_type=str),
                          'summary_path':ParameterValue(LaunchConfiguration('transfer_diagnostics_summary_path'),value_type=str)}]),
        Node(package='panda_manipulation', executable='gazebo_pick_validator', output='screen',
             remappings=[('/pick_plan_result', '/mtc_plan_result')],
             parameters=[{'use_sim_time': True, 'place_x': ParameterValue(LaunchConfiguration('place_x'), value_type=float),
                          'place_y': ParameterValue(LaunchConfiguration('place_y'), value_type=float),
                          'minimum_lift_m': 0.05, 'place_tolerance_m': 0.05, 'maximum_tilt_deg': 15.0,
                          'physical_trace_path': ParameterValue(LaunchConfiguration('physical_trace_path'),value_type=str)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mtc_plan_smoke.launch.py')),
            launch_arguments={
                'world': world, 'task_profile': 'manipulation', 'scene_profile': 'gazebo_world',
                'start_state_source': 'joint_states', 'target_pose_source': 'detected_object_pose',
                'use_sim_time': 'true', 'execute_task': 'true', 'shutdown_after_result': 'false',
                'hold_after_result_s': '5.0', 'place_x': LaunchConfiguration('place_x'),
                'place_y': LaunchConfiguration('place_y'), 'model_evidence_file': LaunchConfiguration('model_evidence_file'),
                'peer_flat_pad_urdf_sha256':LaunchConfiguration('peer_flat_pad_urdf_sha256'),
                'fixed_pad_scene':LaunchConfiguration('fixed_pad_scene'),
                'grasp_candidate_policy': LaunchConfiguration('grasp_candidate_policy'),
                'gripper_command_policy': LaunchConfiguration('gripper_command_policy'),
                'gripper_execution_policy': LaunchConfiguration('gripper_execution_policy'),
                'hand_release_waveform': LaunchConfiguration('hand_release_waveform'),
                'native_hand_cancel_probe': LaunchConfiguration('native_hand_cancel_probe'),
                'native_arm_cancel_probe':LaunchConfiguration('native_arm_cancel_probe'),
                'command_clearance_policy':LaunchConfiguration('command_clearance_policy'),
                'verify_execution_scene': LaunchConfiguration('verify_execution_scene'),
                'payload_contact_policy': LaunchConfiguration('payload_contact_policy'),
                'native_lift_probe_policy': LaunchConfiguration('native_lift_probe_policy'),
                'native_recovery_policy': LaunchConfiguration('native_recovery_policy'),
                'task_geometry_policy': LaunchConfiguration('task_geometry_policy'),
                'controlled_target_snapshot_file': LaunchConfiguration('controlled_target_snapshot_file'),
                'start_scene_admission_policy': LaunchConfiguration('start_scene_admission_policy'),
                'verify_workcell_fk':LaunchConfiguration('verify_workcell_fk'),
                'grasp_selection_policy': LaunchConfiguration('grasp_selection_policy'),
                'native_center_stock_pinch':LaunchConfiguration('native_center_stock_pinch'),
                'native_model_palm_clearance':LaunchConfiguration('native_model_palm_clearance'),
                'native_release_midpoints':LaunchConfiguration('native_release_midpoints'),
                'stock_pitch_compensation':LaunchConfiguration('stock_pitch_compensation'),
                'native_postplan_hold':LaunchConfiguration('native_postplan_hold'),
                'arm_timing_policy': LaunchConfiguration('arm_timing_policy'),
                'computation_budget_policy': LaunchConfiguration('computation_budget_policy'),
                'numeric_limits_policy': LaunchConfiguration('numeric_limits_policy'),
                'native_transfer_wall_fit_profile': LaunchConfiguration('native_transfer_wall_fit_profile'),
                'computation_budget_fault_profile': LaunchConfiguration('computation_budget_fault_profile'),
                'native_payload_calibration_policy': LaunchConfiguration('native_payload_calibration_policy'),
                'native_calibration_refresh_policy': LaunchConfiguration('native_calibration_refresh_policy'),
                'payload_settling_policy':LaunchConfiguration('payload_settling_policy'),
                'native_source_fault_profile': LaunchConfiguration('native_source_fault_profile'),
            }.items(),
        ),
        OpaqueFunction(function=settling_fixture),
        OpaqueFunction(function=refresh_stress_fixture),
    ])
