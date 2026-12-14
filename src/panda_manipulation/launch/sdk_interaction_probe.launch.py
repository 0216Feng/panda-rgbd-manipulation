"""Factor graph load and completed/retained hand exercise; never a pick task."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('panda_manipulation')
    graph = LaunchConfiguration('graph'); exercise = LaunchConfiguration('exercise'); world = LaunchConfiguration('world')
    control = IfCondition(PythonExpression(["'", graph, "' == 'control_only'"]))
    extended = IfCondition(PythonExpression(["'", graph, "' == 'extended_moveit'"]))
    return LaunchDescription([
        DeclareLaunchArgument('graph', choices=['control_only', 'extended_moveit']),
        DeclareLaunchArgument('exercise', choices=['idle', 'hand']),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'panda_table.sdf')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gazebo_control.launch.py')),
            condition=control, launch_arguments={'world': world, 'gui': 'false', 'gazebo_server_backend': 'native',
                                               'move_to_ready': 'false', 'run_gripper_test': 'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'moveit_gazebo.launch.py')),
            condition=extended, launch_arguments={'world': world, 'gui': 'false', 'rviz': 'false', 'run_smoke_test': 'false',
                'scene_profile': 'gazebo_world', 'include_target_collision': 'false', 'enable_payload_prediction': 'true',
                'enable_start_scene_admission': 'true', 'move_group_lifecycle_fix': 'true',
                'gazebo_server_backend': 'native', 'owned_execute_trajectory': 'true'}.items()),
        Node(package='panda_manipulation', executable='rgbd_target_pose_estimator', output='screen', condition=extended,
             parameters=[{'use_sim_time': True, 'base_frame': 'panda_link0', 'object_height_m': .08,
                          'minimum_depth_points': 3, 'rgb_x_bias_m': -.00465, 'rgb_y_bias_m': -.00050}]),
        TimerAction(period=8., actions=[
            Node(package='panda_manipulation', executable='gazebo_gripper_smoke_test', output='screen',
                 condition=IfCondition(PythonExpression(["'", exercise, "' == 'hand'"])),
                 parameters=[{'use_sim_time': True, 'linger_after_result': True, 'closed_position': .015,
                              'open_position': .04, 'motion_duration_s': 1.5,
                              'action_name': '/panda_hand_controller/follow_joint_trajectory'}]),
        ]),
    ])
