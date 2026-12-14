import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from launch_param_builder import ParameterBuilder
from moveit_configs_utils import MoveItConfigsBuilder
from panda_manipulation.finger_contact_geometry import PROFILES as FINGER_PROFILES, launch_description as finger_description


def _move_group(context, moveit_parameters):
    execution_parameters = {
        "use_sim_time": True,
        "capabilities": PythonExpression(["('panda_manipulation_cpp/OwnedExecuteTrajectory' if '",
            LaunchConfiguration('owned_execute_trajectory'), "'.lower() in ('true','1') else '') + ",
            "(' panda_manipulation_cpp/SceneOrigin' if '", LaunchConfiguration('use_scene_origin'), "' == 'true' else '')"]),
        "disable_capabilities": PythonExpression(["'move_group/MoveGroupExecuteTrajectoryAction' if '",
            LaunchConfiguration('owned_execute_trajectory'), "'.lower() in ('true','1') else ''"]),
    }
    guarded = LaunchConfiguration("guarded_scene_monitor_cadence").perform(context) == "true"
    lifecycle = LaunchConfiguration("move_group_lifecycle_fix", default="false").perform(context).lower() in ("true", "1")
    if guarded:
        # Allow an ACM update to be observed within the existing 150 ms handoff.
        execution_parameters["publish_planning_scene_hz"] = 20.0
    parameters = [moveit_parameters, execution_parameters]
    if guarded and lifecycle:
        if context.launch_configurations.get("ros_namespace") not in (None, "", "/"):
            raise ValueError("guarded admission requires the root /move_group authority")
        # A global name remap also renames MoveIt helper nodes. Keep the native name
        # and explicitly scope parameters instead of letting launch_ros emit /**.
        combined = {}
        for config in evaluate_parameters(context, normalize_parameters(parameters)):
            combined.update(config)
        temporary = TemporaryDirectory(prefix="panda_move_group_")
        path = Path(temporary.name) / "parameters.yaml"
        # MoveIt copies parameters to its controller-manager node after construction.
        # Enable simulation time at construction so rclcpp declares /clock QoS
        # before the trajectory execution parameter callback rejects unrelated keys.
        scoped = {
            "/move_group": {"ros__parameters": combined},
            "/moveit_simple_controller_manager": {"ros__parameters": {"use_sim_time": True}},
        }
        try:
            path.write_text(yaml.safe_dump(scoped), encoding="utf-8")
        except Exception:
            temporary.cleanup()
            raise
        return [
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())])),
            Node(package="panda_manipulation_cpp", executable="move_group_lifecycle", name=None,
                 output="screen", parameters=[str(path)]),
        ]
    return [Node(
        package="panda_manipulation_cpp" if lifecycle else "moveit_ros_move_group",
        executable="move_group_lifecycle" if lifecycle else "move_group",
        name="move_group",
        output="screen",
        parameters=parameters,
    )]


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    gui_config = LaunchConfiguration("gui_config")
    rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    world = LaunchConfiguration("world")
    run_smoke_test = LaunchConfiguration("run_smoke_test")
    enable_servo = LaunchConfiguration("enable_servo")
    run_servo_readiness_test = LaunchConfiguration("run_servo_readiness_test")
    obstacle_x = LaunchConfiguration("obstacle_x")
    obstacle_y = LaunchConfiguration("obstacle_y")
    obstacle_z = LaunchConfiguration("obstacle_z")
    obstacle_size_x = LaunchConfiguration("obstacle_size_x")
    obstacle_size_y = LaunchConfiguration("obstacle_size_y")
    obstacle_size_z = LaunchConfiguration("obstacle_size_z")
    enable_trajectory_metrics = LaunchConfiguration("enable_trajectory_metrics")
    enable_trajectory_clearance = LaunchConfiguration("enable_trajectory_clearance")

    package_share = get_package_share_directory("panda_manipulation")
    panda_moveit_share = get_package_share_directory("moveit_resources_panda_moveit_config")

    moveit_config = (
        MoveItConfigsBuilder(
            "panda",
            package_name="moveit_resources_panda_moveit_config",
        )
        .robot_description(
            file_path=os.path.join(package_share, "urdf", "panda_gz.urdf.xacro")
        )
        .trajectory_execution(
            file_path=os.path.join(
                package_share,
                "config",
                "moveit_gazebo_controllers.yaml",
            )
        )
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner", "stomp"],
        )
        .to_moveit_configs()
    )

    from panda_manipulation.shared_arm_timing import strict_ompl_response_parameters
    moveit_parameters=strict_ompl_response_parameters(moveit_config.to_dict())
    base_robot_description=moveit_config.robot_description['robot_description']
    profiled_robot_description=ParameterValue(LaunchConfiguration('finger_contact_moveit_xml'),value_type=str)
    moveit_config.robot_description['robot_description']=profiled_robot_description
    moveit_parameters['robot_description']=profiled_robot_description
    gazebo_launch = os.path.join(package_share, "launch", "gazebo_control.launch.py")
    default_world = os.path.join(package_share, "worlds", "panda_table.sdf")
    default_gui_config = os.path.join(
        package_share,
        "config",
        "gazebo_demo.gui.config",
    )
    default_rviz_config = os.path.join(panda_moveit_share, "launch", "moveit.rviz")
    servo_params = {
        "moveit_servo": ParameterBuilder("panda_manipulation")
        .yaml("config/servo_gazebo.yaml")
        .to_dict()
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("gui_config", default_value=default_gui_config),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_config),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument('finger_contact_profile',default_value='stock',choices=list(FINGER_PROFILES)),
            OpaqueFunction(function=finger_description,kwargs=dict(base_xml=base_robot_description,
                config_name='finger_contact_moveit_xml')),
            DeclareLaunchArgument("run_smoke_test", default_value="true"),
            DeclareLaunchArgument("enable_servo", default_value="false"),
            DeclareLaunchArgument("enable_start_scene_admission", default_value="false"),
            DeclareLaunchArgument("guarded_scene_monitor_cadence", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("gate_start_scene_admission_discovery", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("trace_admission_timing", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("verify_workcell_fk",default_value="false",choices=["true","false"]),
            DeclareLaunchArgument("private_sparse_transfer_response", default_value="false"),
            DeclareLaunchArgument("private_corridor_sampling", default_value="false"),
            DeclareLaunchArgument("private_bounded_joint_search", default_value="false"),
            DeclareLaunchArgument("private_bounded_joint_clearance_screen", default_value="false"),
            DeclareLaunchArgument("private_nominal_timing_retry", default_value="false"),
            DeclareLaunchArgument(
                "run_servo_readiness_test",
                default_value="false",
            ),
            DeclareLaunchArgument("obstacle_x", default_value="0.42"),
            DeclareLaunchArgument("obstacle_y", default_value="0.30"),
            DeclareLaunchArgument("obstacle_z", default_value="0.09"),
            DeclareLaunchArgument("obstacle_size_x", default_value="0.12"),
            DeclareLaunchArgument("obstacle_size_y", default_value="0.12"),
            DeclareLaunchArgument("obstacle_size_z", default_value="0.18"),
            DeclareLaunchArgument("enable_trajectory_metrics", default_value="true"),
            DeclareLaunchArgument("enable_trajectory_clearance", default_value="true"),
            DeclareLaunchArgument("static_environment_world", default_value=""),
            DeclareLaunchArgument(
                "scene_profile", default_value="simplified",
                choices=["simplified", "gazebo_world"],
            ),
            DeclareLaunchArgument("include_target_collision", default_value="false"),
            DeclareLaunchArgument("enable_payload_prediction", default_value="false"),
            DeclareLaunchArgument("gazebo_server_backend", default_value="cli", choices=["cli", "native"]),
            DeclareLaunchArgument('sdk_render_worker_profile',default_value='stock',
                                  choices=['stock','llvmpipe_workers_8']),
            DeclareLaunchArgument('serial_controller_start',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('use_scene_origin',default_value='false',choices=['true','false']),
            DeclareLaunchArgument("move_group_lifecycle_fix", default_value="false"),
            DeclareLaunchArgument('owned_execute_trajectory',default_value='false'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    "gui": gui,
                    "gui_config": gui_config,
                    "world": world,
                    'finger_contact_profile':LaunchConfiguration('finger_contact_profile'),
                    "move_to_ready": "false",
                    "gazebo_server_backend": LaunchConfiguration("gazebo_server_backend"),
                    'sdk_render_worker_profile':LaunchConfiguration('sdk_render_worker_profile'),
                    "serial_controller_start": LaunchConfiguration("serial_controller_start"),
                }.items(),
            ),
            OpaqueFunction(function=_move_group, kwargs={"moveit_parameters": moveit_parameters}),
            Node(
                package="panda_manipulation_cpp",
                executable="trajectory_metrics_node",
                name="trajectory_metrics_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(enable_trajectory_metrics),
            ),
            Node(
                package="panda_manipulation_cpp",
                executable="trajectory_clearance_server",
                name="trajectory_clearance_server",
                output="screen",
                parameters=[
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    {"use_sim_time": True},
                ],
                condition=IfCondition(enable_trajectory_clearance),
            ),
            Node(
                package="moveit_servo",
                executable="servo_node",
                name="servo_node",
                output="screen",
                parameters=[
                    servo_params,
                    {"update_period": 0.02},
                    {"planning_group_name": "panda_arm"},
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits,
                    {"use_sim_time": True},
                ],
                condition=IfCondition(enable_servo),
            ),
            Node(
                package="panda_manipulation_cpp",
                executable="payload_prediction_server",
                name="payload_prediction_server",
                output="screen",
                # The private planning scene must not feed MoveGroup's monitor subscribers.
                remappings=[("/monitored_planning_scene", "/payload_prediction_server/monitored_planning_scene")],
                parameters=[moveit_parameters, {"use_sim_time": True,
                    "private_sparse_transfer_response": ParameterValue(
                        LaunchConfiguration("private_sparse_transfer_response"), value_type=bool),
                    "private_corridor_sampling": ParameterValue(
                        LaunchConfiguration("private_corridor_sampling"), value_type=bool),
                    "private_bounded_joint_search": ParameterValue(
                        LaunchConfiguration("private_bounded_joint_search"), value_type=bool),
                    "private_bounded_joint_clearance_screen": ParameterValue(
                        LaunchConfiguration("private_bounded_joint_clearance_screen"), value_type=bool),
                    "private_nominal_timing_retry": ParameterValue(
                        LaunchConfiguration("private_nominal_timing_retry"), value_type=bool)}],
                condition=IfCondition(LaunchConfiguration("enable_payload_prediction")),
            ),
            Node(
                package="panda_manipulation", executable="start_scene_admission",
                output="screen", condition=IfCondition(LaunchConfiguration("enable_start_scene_admission")),
                parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                            {"use_sim_time": True, "world_path": ParameterValue(world, value_type=str),
                             "verify_workcell_fk":ParameterValue(LaunchConfiguration('verify_workcell_fk'),value_type=bool),
                             "finger_contact_profile": ParameterValue(LaunchConfiguration('finger_contact_profile'), value_type=str),
                             "gate_start_scene_admission_discovery": ParameterValue(
                                 LaunchConfiguration("gate_start_scene_admission_discovery"), value_type=bool),
                             "trace_admission_timing": ParameterValue(LaunchConfiguration("trace_admission_timing"), value_type=bool),
                             "mounting_xacro": os.path.join(package_share, "urdf", "panda_gz.urdf.xacro")}],
            ),
            Node(
                package="panda_manipulation",
                executable="scene_manager",
                name="gazebo_moveit_scene_manager",
                output="screen",
                parameters=[
                    {
                        "publish_moveit_scene": True,
                        "guard_static_scene_bootstrap": ParameterValue(
                            LaunchConfiguration("gate_start_scene_admission_discovery"), value_type=bool
                        ),
                        "include_target_collision": ParameterValue(
                            LaunchConfiguration("include_target_collision"),
                            value_type=bool,
                        ),
                        "scene_profile": LaunchConfiguration("scene_profile"),
                        "collision_world_path": ParameterValue(world, value_type=str),
                        "robot_mounting_xacro": os.path.join(
                            package_share, "urdf", "panda_gz.urdf.xacro"
                        ),
                        "static_environment_world": ParameterValue(
                            LaunchConfiguration("static_environment_world"), value_type=str
                        ),
                        "obstacle_x": obstacle_x,
                        "obstacle_y": obstacle_y,
                        "obstacle_z": obstacle_z,
                        "obstacle_size_x": obstacle_size_x,
                        "obstacle_size_y": obstacle_size_y,
                        "obstacle_size_z": obstacle_size_z,
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", rviz_config],
                parameters=[
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.planning_pipelines,
                    moveit_config.joint_limits,
                    {"use_sim_time": True},
                ],
                condition=IfCondition(rviz),
            ),
            TimerAction(
                period=12.0,
                actions=[
                    Node(
                        package="panda_manipulation",
                        executable="moveit_gazebo_smoke_test",
                        name="moveit_gazebo_smoke_test",
                        output="screen",
                        condition=IfCondition(run_smoke_test),
                    )
                ],
            ),
            TimerAction(
                period=12.0,
                actions=[
                    Node(
                        package="panda_manipulation",
                        executable="servo_readiness_test",
                        name="servo_readiness_test",
                        output="screen",
                        parameters=[{"use_sim_time": True}],
                        condition=IfCondition(run_servo_readiness_test),
                    )
                ],
            ),
        ]
    )
