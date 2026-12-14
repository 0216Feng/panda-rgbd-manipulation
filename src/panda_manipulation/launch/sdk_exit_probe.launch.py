"""Explicit no-manipulation component isolation for SDK exit diagnostics."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('panda_manipulation')
    profile = LaunchConfiguration('profile')
    world = LaunchConfiguration('world')
    sensors = IfCondition(PythonExpression(["'", profile, "' == 'sensors_only'"]))
    robot = IfCondition(PythonExpression(["'", profile, "' == 'robot_idle'"]))
    return LaunchDescription([
        DeclareLaunchArgument('profile', choices=['sensors_only', 'robot_idle']),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'panda_table.sdf')),
        Node(package='ros_gz_sim', executable='gzserver', output='screen', condition=sensors,
             parameters=[{'world_sdf_file': world, 'verbosity_level': 3}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', condition=sensors,
             parameters=[{'config_file': os.path.join(share, 'config', 'gazebo_bridge.yaml')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gazebo_control.launch.py')),
            condition=robot, launch_arguments={'world': world, 'gui': 'false', 'gazebo_server_backend': 'native',
                                              'move_to_ready': 'false', 'run_gripper_test': 'false'}.items()),
    ])
