"""Launch the deterministic planning-only MTC smoke."""

import json
import hashlib
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from moveit_configs_utils import MoveItConfigsBuilder

from panda_manipulation.planning_world import (
    collision_world_scene,
    planning_model_manifest,
)
from panda_manipulation.scene_manager import DEFAULT_SCENE
from panda_manipulation.conditioning_fixtures import JOINT_FIXTURES, joint_fixture
from panda_manipulation.shared_grasp_candidates import POLICY, native_parameters
from panda_manipulation.shared_hand_policy import POLICY as HAND_POLICY, native_parameters as hand_parameters
from panda_manipulation.shared_nominal_geometry import POLICY as GEOMETRY_POLICY, native_parameters as geometry_parameters
from panda_manipulation.controlled_target_snapshot import load_snapshot,native_parameters as snapshot_parameters
from panda_manipulation.regression_scene import PACED_055


PANDA_HOME = {
    'panda_joint1': 0.0,
    'panda_joint2': -0.785,
    'panda_joint3': 0.0,
    'panda_joint4': -2.356,
    'panda_joint5': 0.0,
    'panda_joint6': 1.571,
    'panda_joint7': 0.785,
    'panda_finger_joint1': 0.04,
}


def planning_model_config(description_path, admission_policy='none'):
    if admission_policy == 'shared_start_scene_admission_v1':
        builder = MoveItConfigsBuilder('panda', package_name='moveit_resources_panda_moveit_config')
    elif admission_policy == 'none':
        builder = MoveItConfigsBuilder('moveit_resources_panda')
    else:
        raise ValueError('unsupported initial admission policy')
    builder.robot_description(file_path=description_path)
    if admission_policy == 'none':
        builder.robot_description_semantic(file_path='config/panda.srdf')
    return builder.planning_pipelines(pipelines=['ompl']).to_moveit_configs()


def native_transfer_parameters(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    profile = get('native_transfer_wall_fit_profile')
    full_pad_task = (
        get('task_profile') == 'manipulation' and get('scene_profile') == 'gazebo_world'
        and bool(get('fixed_pad_scene')) and get('execute_task') == 'true'
        and get('use_sim_time') == 'true' and get('native_arm_cancel_probe') == 'false'
    )
    if not full_pad_task:
        if profile != 'none':
            raise ValueError('transfer wall fit requires a paced native flat-pad task')
        return {}
    factors = [part.text.strip() if part.text else '' for part in
               ET.parse(get('world')).findall('./world/physics/real_time_factor')]
    paced = '0.55' in factors
    if paced and factors != ['0.55']:
        raise ValueError('ambiguous registered transfer simulation pace')
    expected = PACED_055 if paced else 'none'
    if profile != expected:
        raise ValueError('transfer wall fit profile disagrees with the configured simulation pace')
    return {'native_transfer_wall_fit_profile': profile} if paced else {}


def launch_nodes(context):
    """Build planning nodes after resolving the selected collision world."""
    transfer_parameters = native_transfer_parameters(context)
    use_rviz = LaunchConfiguration('use_rviz')
    planner_id = LaunchConfiguration('planner_id')
    task_profile = LaunchConfiguration('task_profile')
    scene_profile = LaunchConfiguration('scene_profile')
    hold_after_result_s = LaunchConfiguration('hold_after_result_s')

    physical_world = scene_profile.perform(context) == 'gazebo_world'
    candidate_policy = LaunchConfiguration('grasp_candidate_policy').perform(context)
    hand_policy = LaunchConfiguration('gripper_command_policy').perform(context)
    if hand_policy == HAND_POLICY and candidate_policy != POLICY:
        raise ValueError('shared hand goals require shared palm candidates')
    if candidate_policy == POLICY and (not physical_world or task_profile.perform(context) != 'manipulation'):
        raise ValueError('shared palm candidates require Gazebo-world manipulation')
    fixture_name = LaunchConfiguration('joint_fixture').perform(context)
    if task_profile.perform(context) == 'manipulation' and fixture_name != 'baseline':
        raise ValueError('named joint fixtures apply only to joint-space tasks')
    fixture_parameters = (
        joint_fixture(fixture_name) if task_profile.perform(context) != 'manipulation' else {}
    )
    ompl_seed = int(LaunchConfiguration('ompl_seed').perform(context))
    if ompl_seed != -1 and task_profile.perform(context) == 'manipulation':
        raise ValueError('Explicit OMPL seed currently applies only to joint-space smoke')
    measured_start = LaunchConfiguration('start_state_source').perform(context) == 'joint_states'
    if measured_start and task_profile.perform(context) != 'manipulation':
        raise ValueError('joint_states start requires the manipulation task profile')
    if measured_start and use_rviz.perform(context) == 'true':
        raise ValueError('measured-state smoke uses the existing robot visualization')
    package_share = get_package_share_directory('panda_manipulation')
    xacro_path = os.path.join(package_share, 'urdf', 'panda_gz.urdf.xacro')
    scene = (
        collision_world_scene(
            LaunchConfiguration('world').perform(context), xacro_path,
        )
        if physical_world else {
            'frame_id': DEFAULT_SCENE['frame_id'],
            'boxes': DEFAULT_SCENE['objects'],
        }
    )
    description_path = (
        xacro_path if physical_world else 'config/panda.urdf.xacro'
    )
    moveit_config = planning_model_config(description_path,
        LaunchConfiguration('start_scene_admission_policy', default='none').perform(context))
    from panda_manipulation.shared_arm_timing import strict_ompl_response_parameters
    moveit_parameters = strict_ompl_response_parameters(moveit_config.to_dict())
    peer_hash=LaunchConfiguration('peer_flat_pad_urdf_sha256',default='').perform(context)
    pad_scene=LaunchConfiguration('fixed_pad_scene',default='').perform(context)
    centered=LaunchConfiguration('native_center_stock_pinch',default='false').perform(context)=='true'
    from panda_manipulation.finger_contact_geometry import (
        FLAT,native_fixed_pad_scope,matched_peer_xml,pad_source_binding,qualified_pad_scene,require_pad_stop)
    get=lambda name:LaunchConfiguration(name).perform(context)
    pad_binding=pad_source_binding(load_snapshot(get('controlled_target_snapshot_file'))) if pad_scene else None
    pad_profile=native_fixed_pad_scope(pad_scene,peer_hash,
        guarded=(centered and physical_world and measured_start and all(get(key)=='true' for key in (
            'execute_task','verify_execution_scene','verify_workcell_fk','native_postplan_hold',
            'stock_pitch_compensation','native_release_midpoints')) and get('native_arm_cancel_probe')=='false'),
        hand=get('gripper_execution_policy'),release=get('hand_release_waveform'),binding=pad_binding)
    if peer_hash:
        if not (physical_world and measured_start and get('execute_task')=='true' and get('controlled_target_snapshot_file')):
            raise ValueError('matched flat-pad model requires a controlled measured Gazebo task')
        if get('native_arm_cancel_probe')=='true':
            require_pad_stop(load_snapshot(get('controlled_target_snapshot_file')),peer_hash,
                guarded=(not centered and not pad_scene and get('verify_workcell_fk')=='true'
                    and get('native_hand_cancel_probe')=='false' and get('verify_execution_scene')=='true'
                    and get('gripper_execution_policy')=='shared_hand_effort_execution_v2'
                    and get('hand_release_waveform')=='quintic_release_v1'))
        xml=matched_peer_xml(moveit_parameters['robot_description'],peer_hash)
        moveit_parameters['robot_description']=xml
        moveit_config.robot_description['robot_description']=xml
    stock_z=palm_z=0.
    raised=LaunchConfiguration('native_model_palm_clearance',default='false').perform(context)=='true'
    if raised and not centered:raise ValueError('palm clearance requires centered MTC stages')
    if centered:
        from panda_manipulation.stock_pinch_support import verify_mount,support
        if (peer_hash and pad_profile!=FLAT) or not physical_world:
            raise ValueError('native centered grasp requires registered Gazebo geometry')
        verify_mount(moveit_parameters['robot_description'],contact_profile=pad_profile)
        stock_z=support()['first_contact_finger_xyz_m'][2]
        if raised:
            from panda_manipulation.stock_pinch_support import verify_palm,palm_clearance
            verify_palm(moveit_parameters['robot_description']);palm_z=palm_clearance()['palm_axial_support_m']
        snap=load_snapshot(LaunchConfiguration('controlled_target_snapshot_file').perform(context))
        edge=min(snap['body']['selected_pose']['position']['x'],float(LaunchConfiguration('place_x').perform(context)))
        boxes={b['id']:b for b in scene['boxes']}
        if boxes['target_cube']['size']!=[.05,.05,.08] or any(
                boxes[k]['pose_xyz'][0]+boxes[k]['size'][0]/2>=edge for k in ('obstacle_block','static_auxiliary_obstacle')):
            raise ValueError('native outside grasp requires open positive X at both endpoints')
    planner_range = float(LaunchConfiguration('planner_range').perform(context))
    if not math.isfinite(planner_range) or planner_range < 0:
        raise ValueError('planner_range must be finite and nonnegative (0 preserves original configuration)')
    if planner_range > 0:
        configuration = moveit_parameters['ompl']['planner_configs'][planner_id.perform(context)]
        configuration['range'] = planner_range
    goal_bias = float(LaunchConfiguration('planner_goal_bias').perform(context))
    if not math.isfinite(goal_bias) or (goal_bias != -1 and not 0 <= goal_bias <= 1):
        raise ValueError('planner_goal_bias must be -1 (preserve original) or in [0,1]')
    if goal_bias != -1:
        moveit_parameters['ompl']['planner_configs'][planner_id.perform(context)]['goal_bias'] = goal_bias
    if LaunchConfiguration('planner_objective').perform(context) == 'path_length':
        moveit_parameters['ompl']['planner_configs'][planner_id.perform(context)][
            'optimization_objective'
        ] = 'PathLengthOptimizationObjective'

    if LaunchConfiguration('conditioned_ompl').perform(context) == 'true':
        moveit_parameters['ompl']['planning_plugins'] = [
            'panda_manipulation_cpp/ConditionedOMPL',
        ]
        moveit_parameters['ompl']['conditioning'] = {
            'objective_enabled': LaunchConfiguration('conditioning_objective').perform(context) == 'true',
            'hard_constraints': LaunchConfiguration('conditioning_hard_constraints').perform(context) == 'true',
            'max_condition': float(LaunchConfiguration('conditioning_max_condition').perform(context)),
            'min_joint_margin': float(LaunchConfiguration('conditioning_min_joint_margin').perform(context)),
            'metric_cache_capacity': int(LaunchConfiguration('conditioning_cache_capacity').perform(context)),
            'single_copy_evaluation': LaunchConfiguration('conditioning_single_copy').perform(context) == 'true',
            'adaptive_cost_integration': LaunchConfiguration('conditioning_adaptive_cost').perform(context) == 'true',
            'reference_audit': LaunchConfiguration('conditioning_reference_audit').perform(context) == 'true',
        }

    scene_parameters = {
        'scene_frame': scene['frame_id'],
        'scene_object_ids': [obj['id'] for obj in scene['boxes']],
        'scene_dimensions': [
            float(value) for obj in scene['boxes'] for value in obj['size']
        ],
        'scene_positions': [
            float(value) for obj in scene['boxes'] for value in obj['pose_xyz']
        ],
    }
    model_evidence = LaunchConfiguration('model_evidence_file').perform(context)
    if physical_world or model_evidence:
        model_manifest = planning_model_manifest(
            moveit_parameters,
            get_package_share_directory('moveit_resources_panda_description'),
        )
        if model_evidence:
            with Path(model_evidence).open('x', encoding='utf-8') as stream:
                json.dump(model_manifest, stream, indent=2, sort_keys=True)
                stream.write('\n')
    if physical_world:
        scene_parameters.update({
            'collision_model_input_sha256': model_manifest['sha256'],
            'scene_plane_ids': [obj['id'] for obj in scene['planes']],
            'scene_plane_coefficients': [
                float(value) for obj in scene['planes']
                for value in obj['coefficients']
            ],
            'scene_plane_positions': [
                float(value) for obj in scene['planes']
                for value in obj['pose_xyz']
            ],
            'expected_base_translation_world': scene['base_translation_world'],
        })

    mtc_node = Node(
        package='panda_manipulation_cpp',
        executable=PythonExpression([
            "'mtc_manipulation_smoke' if '", task_profile,
            "' == 'manipulation' else 'mtc_plan_smoke'",
        ]),
        name='mtc_plan_smoke',
        output='screen',
        arguments=['--ros-args', '--log-level', LaunchConfiguration('planner_log_level')],
        prefix=(
            'gdb -batch -ex run -ex bt --args'
            if LaunchConfiguration('debug_planner').perform(context) == 'true'
            else None
        ),
        parameters=[
            moveit_parameters,
            scene_parameters,
            fixture_parameters,
            transfer_parameters,
            native_parameters() if candidate_policy == POLICY else {},
            geometry_parameters() if LaunchConfiguration('task_geometry_policy').perform(context) == GEOMETRY_POLICY else {},
            snapshot_parameters(load_snapshot(LaunchConfiguration('controlled_target_snapshot_file').perform(context)))
              if LaunchConfiguration('controlled_target_snapshot_file').perform(context) else {},
            hand_parameters() if hand_policy == HAND_POLICY else {},
            {
                'planning_group': 'panda_arm',
                'planning_pipeline': 'ompl',
                'planner_id': planner_id,
                'grasp_candidate_policy': candidate_policy,
                'gripper_command_policy': hand_policy,
                'gripper_execution_policy': LaunchConfiguration('gripper_execution_policy'),
                'hand_release_waveform': LaunchConfiguration('hand_release_waveform'),
                'native_hand_cancel_probe': ParameterValue(LaunchConfiguration('native_hand_cancel_probe'), value_type=bool),
                'native_arm_cancel_probe':ParameterValue(LaunchConfiguration('native_arm_cancel_probe'),value_type=bool),
                'command_clearance_policy':LaunchConfiguration('command_clearance_policy'),
                'verify_execution_scene': ParameterValue(LaunchConfiguration('verify_execution_scene'), value_type=bool),
                'payload_contact_policy': LaunchConfiguration('payload_contact_policy'),
                'native_lift_probe_policy': LaunchConfiguration('native_lift_probe_policy'),
                'native_recovery_policy': LaunchConfiguration('native_recovery_policy'),
                'task_geometry_policy': LaunchConfiguration('task_geometry_policy'),
                'start_scene_admission_policy': LaunchConfiguration('start_scene_admission_policy'),
                'verify_workcell_fk':ParameterValue(LaunchConfiguration('verify_workcell_fk'),value_type=bool),
                'native_center_stock_pinch':centered,'stock_support_vertex_z':stock_z,'stock_palm_support_z':palm_z,
                'native_release_midpoints':LaunchConfiguration('native_release_midpoints',default='false').perform(context)=='true',
                'stock_pitch_compensation':LaunchConfiguration('stock_pitch_compensation',default='false').perform(context)=='true',
                'native_postplan_hold':LaunchConfiguration('native_postplan_hold',default='false').perform(context)=='true',
                'fixed_pad_scene':ParameterValue(LaunchConfiguration('fixed_pad_scene'),value_type=str),
                'qualified_pad_source':qualified_pad_scene(pad_scene,pad_binding),
                'grasp_selection_policy': LaunchConfiguration('grasp_selection_policy'),
                'arm_timing_policy': LaunchConfiguration('arm_timing_policy'),
                'computation_budget_policy': LaunchConfiguration('computation_budget_policy'),
                'numeric_limits_policy': LaunchConfiguration('numeric_limits_policy'),
                'computation_budget_fault_profile': LaunchConfiguration('computation_budget_fault_profile'),
                'native_payload_calibration_policy': LaunchConfiguration('native_payload_calibration_policy'),
                'native_calibration_refresh_policy': LaunchConfiguration('native_calibration_refresh_policy'),
                'payload_settling_policy':LaunchConfiguration('payload_settling_policy'),
                'admission_description_sha256': hashlib.sha256(moveit_parameters['robot_description'].encode()).hexdigest(),
                'admission_semantic_sha256': hashlib.sha256(moveit_parameters['robot_description_semantic'].encode()).hexdigest(),
                'admission_world_sha256': (hashlib.sha256(Path(LaunchConfiguration('world').perform(context)).read_bytes()).hexdigest()
                                           if physical_world else ''),
                'native_source_fault_profile': LaunchConfiguration('native_source_fault_profile'),
                'ompl_seed': ompl_seed,
                'task_profile': task_profile,
                'scene_profile': scene_profile,
                'start_state_source': LaunchConfiguration('start_state_source'),
                'target_pose_source': LaunchConfiguration('target_pose_source'),
                'execute_task': ParameterValue(LaunchConfiguration('execute_task'), value_type=bool),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'joint_state_wait_timeout_s': ParameterValue(
                    LaunchConfiguration('joint_state_wait_timeout_s'), value_type=float,
                ),
                'joint_state_max_age_s': ParameterValue(
                    LaunchConfiguration('joint_state_max_age_s'), value_type=float,
                ),
                'place_position': [
                    float(
                        LaunchConfiguration(f'place_{axis}').perform(context)
                    )
                    for axis in ('x', 'y', 'z')
                ],
                'max_solutions': 5,
                'task_timeout_s': ParameterValue(LaunchConfiguration('task_timeout_s'), value_type=float),
                'planner_timeout_s': ParameterValue(LaunchConfiguration('planner_timeout_s'), value_type=float),
                'startup_delay_s': 1.0,
                'hold_after_result_s': ParameterValue(
                    hold_after_result_s, value_type=float
                ),
            },
        ],
    )
    stop_after_result = RegisterEventHandler(
        OnProcessExit(
            target_action=mtc_node,
            on_exit=[
                LogInfo(
                    msg=(
                        'MTC smoke finished; shutting down the test '
                        'environment.'
                    )
                ),
                EmitEvent(event=Shutdown(reason='MTC smoke completed')),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('shutdown_after_result')),
    )

    static_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=[
            '--x',
            '0.0',
            '--y',
            '0.0',
            '--z',
            '0.0',
            '--roll',
            '0.0',
            '--pitch',
            '0.0',
            '--yaw',
            '0.0',
            '--frame-id',
            'world',
            '--child-frame-id',
            'panda_link0',
        ],
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        condition=IfCondition(use_rviz),
        parameters=[moveit_config.robot_description],
    )
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        condition=IfCondition(use_rviz),
        parameters=[moveit_config.robot_description, {'zeros': PANDA_HOME}],
    )

    mtc_demo_share = get_package_share_directory(
        'moveit_task_constructor_demo'
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        condition=IfCondition(use_rviz),
        arguments=['-d', os.path.join(mtc_demo_share, 'config', 'mtc.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    return ([static_transform] if not physical_world else []) + [
        stop_after_result, robot_state_publisher, joint_state_publisher, rviz,
        mtc_node,
    ]


def generate_launch_description():
    """Build the headless-by-default MTC smoke launch description."""
    package_share = get_package_share_directory('panda_manipulation')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_rviz',
                default_value='false',
                description='Open RViz with the MTC task-solution panel.',
            ),
            DeclareLaunchArgument(
                'planner_id',
                default_value='RRTConnectkConfigDefault',
                description='OMPL planner configuration used by MTC.',
            ),
            DeclareLaunchArgument(
                'task_profile',
                default_value='single_goal',
                choices=['single_goal', 'multistage', 'manipulation'],
                description='Select a joint-space or full manipulation task.',
            ),
            DeclareLaunchArgument('conditioned_ompl', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('grasp_candidate_policy', default_value='legacy', choices=['legacy', POLICY]),
            DeclareLaunchArgument('gripper_command_policy', default_value='legacy', choices=['legacy', HAND_POLICY]),
            DeclareLaunchArgument('gripper_execution_policy', default_value='legacy',
                                  choices=['legacy', 'shared_hand_execution_v1', 'shared_hand_effort_execution_v2']),
            DeclareLaunchArgument('hand_release_waveform', default_value='linear', choices=['linear', 'quintic_release_v1']),
            DeclareLaunchArgument('native_hand_cancel_probe', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('native_arm_cancel_probe',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('command_clearance_policy',default_value='none',choices=['none','phase_world_clearance_v1']),
            DeclareLaunchArgument('verify_execution_scene', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('payload_contact_policy', default_value='legacy', choices=['legacy', 'shared_payload_contacts_v1']),
            DeclareLaunchArgument('native_lift_probe_policy', default_value='none', choices=['none', 'native_measured_lift_probe_v1']),
            DeclareLaunchArgument('native_recovery_policy', default_value='none', choices=['none', 'native_failed_lift_recovery_v1']),
            DeclareLaunchArgument('task_geometry_policy', default_value='legacy', choices=['legacy', GEOMETRY_POLICY]),
            DeclareLaunchArgument('controlled_target_snapshot_file',default_value=''),
            DeclareLaunchArgument('grasp_selection_policy',default_value='none',choices=['none','upright_cost_bias_v1']),
            DeclareLaunchArgument('arm_timing_policy',default_value='none',choices=['none','shared_arm_timing_v1']),
            DeclareLaunchArgument('computation_budget_policy',default_value='none',choices=['none','shared_task_computation_budget_v1']),
            DeclareLaunchArgument('numeric_limits_policy',default_value='none',choices=['none','shared_planning_numeric_limits_v1']),
            DeclareLaunchArgument('native_transfer_wall_fit_profile',default_value='none',choices=['none',PACED_055]),
            DeclareLaunchArgument('computation_budget_fault_profile',default_value='none',choices=['none','pre_command_delay_41s_v1']),
            DeclareLaunchArgument('native_calibration_refresh_policy',default_value='none',choices=['none','native_unapplied_suffix_refresh_v1']),
            DeclareLaunchArgument('native_payload_calibration_policy', default_value='none',
                choices=['none', 'native_measured_attachment_suffix_v1', 'native_measured_attachment_pose_suffix_v2']),
            DeclareLaunchArgument('payload_settling_policy',default_value='none',choices=['none','shared_payload_settling_v1','shared_payload_settling_reset_v2']),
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
            DeclareLaunchArgument('joint_fixture', default_value='baseline', choices=list(JOINT_FIXTURES)),
            DeclareLaunchArgument('ompl_seed', default_value='-1'),
            DeclareLaunchArgument('planner_range', default_value='0.0'),
            DeclareLaunchArgument('planner_log_level', default_value='info', choices=['info', 'debug']),
            DeclareLaunchArgument('planner_goal_bias', default_value='-1.0'),
            DeclareLaunchArgument('planner_objective', default_value='default', choices=['default', 'path_length']),
            DeclareLaunchArgument('task_timeout_s', default_value=PythonExpression([
                "'40.0' if '", LaunchConfiguration('task_profile'), "' == 'manipulation' else '10.0'",
            ])),
            DeclareLaunchArgument('planner_timeout_s', default_value=LaunchConfiguration('task_timeout_s')),
            DeclareLaunchArgument('debug_planner', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('conditioning_objective', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument('conditioning_hard_constraints', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('conditioning_max_condition', default_value='100.0'),
            DeclareLaunchArgument('conditioning_min_joint_margin', default_value='0.02'),
            DeclareLaunchArgument('conditioning_cache_capacity', default_value='0'),
            DeclareLaunchArgument('conditioning_single_copy', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('conditioning_adaptive_cost', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('conditioning_reference_audit', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'scene_profile',
                default_value='none',
                choices=['none', 'barrier', 'baseline', 'gazebo_world'],
                description='Add a collision challenge to the fixed scene.',
            ),
            DeclareLaunchArgument(
                'world',
                default_value=os.path.join(
                    package_share, 'worlds', 'panda_table.sdf'
                ),
            ),
            DeclareLaunchArgument('place_x', default_value='0.45'),
            DeclareLaunchArgument('place_y', default_value='-0.16'),
            DeclareLaunchArgument('place_z', default_value='0.041'),
            DeclareLaunchArgument('model_evidence_file', default_value=''),
            DeclareLaunchArgument('peer_flat_pad_urdf_sha256',default_value=''),
            DeclareLaunchArgument('fixed_pad_scene',default_value=''),
            DeclareLaunchArgument(
                'start_state_source', default_value='fixed_joint_positions',
                choices=['fixed_joint_positions', 'joint_states'],
            ),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('joint_state_wait_timeout_s', default_value='10.0'),
            DeclareLaunchArgument('joint_state_max_age_s', default_value='0.5'),
            DeclareLaunchArgument('execute_task', default_value='false'),
            DeclareLaunchArgument('shutdown_after_result', default_value='true'),
            DeclareLaunchArgument(
                'target_pose_source', default_value='static_scene',
                choices=['static_scene', 'detected_object_pose'],
            ),
            DeclareLaunchArgument(
                'hold_after_result_s',
                default_value='2.0',
                description='Keep the result visible before shutting down.',
            ),
            OpaqueFunction(function=launch_nodes),
        ]
    )
