"""Owned simulation-only empty-hand effort exercise, never a pick task."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share=get_package_share_directory('panda_manipulation')
    return LaunchDescription([
        DeclareLaunchArgument('world',default_value=os.path.join(share,'worlds','panda_table.sdf')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share,'launch','gazebo_control.launch.py')),
            launch_arguments={'world':LaunchConfiguration('world'),'gui':'false','gazebo_server_backend':'native',
                'move_to_ready':'false','run_gripper_test':'false'}.items()),
        TimerAction(period=8.,actions=[Node(package='panda_manipulation',executable='hand_effort_sdk_probe',output='screen',
            parameters=[{'use_sim_time':True,'allow_simulated_empty_hand_exercise':True,'linger_after_result':True}])]),
    ])
