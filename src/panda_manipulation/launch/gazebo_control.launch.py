from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

from panda_manipulation.robot_description import build_gazebo_robot_description
from panda_manipulation.finger_contact_geometry import PROFILES as FINGER_PROFILES, launch_description as finger_description


def controller_spawners(context):
    from panda_manipulation.controller_start import ORDER
    if LaunchConfiguration('serial_controller_start').perform(context)!='true':
        return [Node(package='controller_manager',executable='spawner',output='screen',
                     arguments=[name,'--controller-manager','/controller_manager','--controller-manager-timeout','30'])
                for name in ORDER]
    nodes=[Node(package='panda_manipulation',executable='guarded_spawner',exec_name='spawner',output='screen',
                arguments=[name,'--controller-manager','/controller_manager']) for name in ORDER]

    def after(successor):
        def start(event,ctx):
            return [successor] if event.returncode==0 and not ctx.is_shutdown else []
        return start
    # Later controllers start only after authoritative activation and a clean process exit.
    return [RegisterEventHandler(OnProcessExit(target_action=node,on_exit=after(nxt)))
            for node,nxt in zip(nodes,nodes[1:])]+[nodes[0]]


def bridge_nodes(context, config_file):
    def node(name,file):
        return Node(package='ros_gz_bridge',executable='parameter_bridge',name=name,output='screen',
                    parameters=[{'config_file':str(file)}])
    if LaunchConfiguration('separate_rgbd_bridge').perform(context)!='true':
        return [node('gazebo_bridge',config_file)]
    import json
    from pathlib import Path
    from tempfile import TemporaryDirectory
    import yaml
    from panda_manipulation.rgbd_bridge_partition import partition

    control,rgbd,proof=partition(Path(config_file).read_bytes())
    staging=TemporaryDirectory(prefix='panda-gz-bridge-')
    p=Path(staging.name)
    def cleanup(_context):
        staging.cleanup()
        return []
    try:
        for name,rows in (('control',control),('rgbd',rgbd)):
            with (p/f'{name}.yaml').open('x') as stream:
                yaml.safe_dump(rows,stream,sort_keys=False)
        return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
                LogInfo(msg='PANDA_GZ_BRIDGE_PARTITION '+json.dumps(proof,sort_keys=True)),
                node('gazebo_bridge',p/'control.yaml'),node('gazebo_rgbd_bridge',p/'rgbd.yaml')]
    except BaseException:
        staging.cleanup()
        raise


def native_server(context):
    from panda_manipulation.experiment_process import TAG
    from panda_manipulation.sensor_runtime import WAIT_ENV, verify_wait_launch

    profile=LaunchConfiguration('sdk_render_worker_profile').perform(context)
    world=LaunchConfiguration('world')
    wait=context.environment.get(WAIT_ENV)
    native=(LaunchConfiguration('gui').perform(context).lower() not in ('true','1')
            and LaunchConfiguration('gazebo_server_backend').perform(context)=='native')
    if wait is not None:
        if not (native and profile=='llvmpipe_workers_8'
                and LaunchConfiguration('separate_rgbd_bridge').perform(context)=='true'):
            raise ValueError('sensor wait capture requires the guarded headless native SDK')
        binding=verify_wait_launch(world.perform(context),wait,context.environment.get(TAG))
        world=binding['world']
    if not native:
        if profile!='stock':raise ValueError('raster workers require the headless native SDK')
        return []
    include=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'),'launch','gz_server.launch.py'])),
        launch_arguments={'world_sdf_file':world,'verbosity_level':'3'}.items())
    if profile=='stock':return [include]
    if profile!='llvmpipe_workers_8':raise ValueError('unknown raster worker profile')
    return [GroupAction(scoped=True,actions=[SetEnvironmentVariable('LP_NUM_THREADS','8'),include])]


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    gui_config = LaunchConfiguration("gui_config")
    world = LaunchConfiguration("world")
    move_to_ready = LaunchConfiguration("move_to_ready")
    run_gripper_test = LaunchConfiguration("run_gripper_test")
    server_backend = LaunchConfiguration("gazebo_server_backend")

    package_share = get_package_share_directory("panda_manipulation")
    default_world = PathJoinSubstitution(
        [FindPackageShare("panda_manipulation"), "worlds", "panda_table.sdf"]
    )
    default_gui_config = PathJoinSubstitution(
        [FindPackageShare("panda_manipulation"), "config", "gazebo_demo.gui.config"]
    )
    robot_description = build_gazebo_robot_description(
        f"{package_share}/urdf/panda_gz.urdf.xacro"
    )

    gz_sim_launch = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("gui_config", default_value=default_gui_config),
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument('finger_contact_profile',default_value='stock',choices=list(FINGER_PROFILES)),
            OpaqueFunction(function=finger_description,kwargs=dict(base_xml=robot_description,
                config_name='finger_contact_gazebo_xml',gazebo_spawn_receipt=True)),
            DeclareLaunchArgument("move_to_ready", default_value="true"),
            DeclareLaunchArgument("run_gripper_test", default_value="false"),
            DeclareLaunchArgument("gazebo_server_backend", default_value="cli", choices=["cli", "native"]),
            DeclareLaunchArgument('serial_controller_start',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('separate_rgbd_bridge',default_value='false',choices=['true','false']),
            DeclareLaunchArgument('sdk_render_worker_profile',default_value='stock',
                                  choices=['stock','llvmpipe_workers_8']),
            OpaqueFunction(function=native_server),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch),
                launch_arguments={
                    "gz_args": [
                        "-r -v 3 --gui-config ",
                        gui_config,
                        " ",
                        world,
                    ]
                }.items(),
                condition=IfCondition(gui),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gz_sim_launch),
                launch_arguments={"gz_args": ["-r -s -v 3 ", world]}.items(),
                condition=IfCondition(PythonExpression(["'", gui, "'.lower() not in ('true', '1') and '", server_backend, "' == 'cli'"])),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": ParameterValue(LaunchConfiguration('finger_contact_gazebo_xml'),value_type=str),
                             "use_sim_time": True}],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="overhead_camera_static_tf",
                output="screen",
                arguments=[
                    "--x",
                    "0.65",
                    "--y",
                    "0.0",
                    "--z",
                    "0.93",
                    "--roll",
                    "3.14159265359",
                    "--pitch",
                    "0.0",
                    "--yaw",
                    "-1.57079632679",
                    "--frame-id",
                    "panda_link0",
                    "--child-frame-id",
                    "overhead_camera_optical_frame",
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="overhead_depth_camera_static_tf",
                output="screen",
                arguments=[
                    "--x",
                    "0.65",
                    "--y",
                    "0.0",
                    "--z",
                    "0.93",
                    "--roll",
                    "0.0",
                    "--pitch",
                    "1.57079632679",
                    "--yaw",
                    "0.0",
                    "--frame-id",
                    "panda_link0",
                    "--child-frame-id",
                    "overhead_depth_camera_frame",
                ],
            ),
            OpaqueFunction(function=bridge_nodes,kwargs={'config_file':f'{package_share}/config/gazebo_bridge.yaml'}),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gazebo_set_pose_bridge",
                output="screen",
                arguments=[
                    "/world/panda_table/set_pose@ros_gz_interfaces/srv/SetEntityPose"
                ],
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_panda",
                output="screen",
                arguments=[
                    "-world",
                    "panda_table",
                    "-topic",
                    "/robot_description",
                    "-name",
                    "panda",
                    "-allow_renaming",
                    "false",
                ],
            ),
            TimerAction(period=5.0,actions=[OpaqueFunction(function=controller_spawners)]),
            TimerAction(
                period=8.0,
                actions=[
                    Node(
                        package="panda_manipulation",
                        executable="gazebo_ready_pose",
                        name="gazebo_ready_pose",
                        output="screen",
                        condition=IfCondition(move_to_ready),
                    )
                ],
            ),
            TimerAction(
                period=8.0,
                actions=[
                    Node(
                        package="panda_manipulation",
                        executable="gazebo_gripper_smoke_test",
                        name="gazebo_gripper_smoke_test",
                        output="screen",
                        condition=IfCondition(run_gripper_test),
                    )
                ],
            ),
        ]
    )
