"""Acquire static-world RGB-D input; no manipulation task or action client."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=get_package_share_directory('panda_manipulation')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share,'worlds','panda_table.sdf')),
        DeclareLaunchArgument('separate_rgbd_bridge', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('enable_start_scene_admission', default_value='false'),
        DeclareLaunchArgument('finger_contact_profile',default_value='stock',choices=['stock','flat_pad_v1']),
        DeclareLaunchArgument('enable_transit_execution_diagnostic', default_value='false'),
        DeclareLaunchArgument('enable_clearance_diagnostic', default_value='false'),
        DeclareLaunchArgument('observe_showcase_rgb', default_value='false'),
        DeclareLaunchArgument('observe_side_metric', default_value='false'),
        DeclareLaunchArgument('pair_rgbd_acquisitions', default_value='false'),
        DeclareLaunchArgument('observe_near_top_metric', default_value='false'),
        DeclareLaunchArgument('diagnostic_depth_bridge_prefix', default_value=''),
        DeclareLaunchArgument('rgbd_minimum_top_area_ratio', default_value='0.0'),
        DeclareLaunchArgument('observe_acquired_target_pose', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share,'launch','moveit_gazebo.launch.py')),
            launch_arguments={'world':LaunchConfiguration('world'), 'gui':'false','rviz':'false',
                'run_smoke_test':'false','scene_profile':'gazebo_world','include_target_collision':'false',
                'gazebo_server_backend':'native','move_group_lifecycle_fix':'true',
                'separate_rgbd_bridge':LaunchConfiguration('separate_rgbd_bridge'),
                'enable_start_scene_admission':LaunchConfiguration('enable_start_scene_admission'),
                'finger_contact_profile':LaunchConfiguration('finger_contact_profile'),
                'enable_payload_prediction':PythonExpression(["('",LaunchConfiguration(
                    'enable_transit_execution_diagnostic'),"'.lower() in ('true','1') or '",
                    LaunchConfiguration('enable_clearance_diagnostic'),"'.lower() in ('true','1'))"]),
                'owned_execute_trajectory':LaunchConfiguration('enable_transit_execution_diagnostic')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='readonly_showcase_rgb_bridge',
             output='screen', condition=IfCondition(LaunchConfiguration('observe_showcase_rgb')),
             arguments=['/showcase_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='readonly_side_metric_bridge',
             prefix=LaunchConfiguration('diagnostic_depth_bridge_prefix'),
             output='screen', condition=IfCondition(LaunchConfiguration('observe_side_metric')),
             arguments=['/side_metric/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='readonly_near_top_metric_bridge',
             prefix=LaunchConfiguration('diagnostic_depth_bridge_prefix'),
             output='screen', condition=IfCondition(LaunchConfiguration('observe_near_top_metric')),
             arguments=['/near_top_metric/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='readonly_acquisition_pose_bridge',
             output='screen', condition=IfCondition(LaunchConfiguration('observe_acquired_target_pose')),
             parameters=[{'config_file':os.path.join(share,'config','gazebo_acquisition_pose_bridge.yaml'),
                          'override_timestamps_with_wall_time':False}]),
        Node(package='panda_manipulation', executable='rgbd_target_pose_estimator', output='screen',
             parameters=[{'use_sim_time':True,'base_frame':'panda_link0','object_height_m':.08,
                          'minimum_depth_points':3,'rgb_x_bias_m':-.00465,'rgb_y_bias_m':-.00050,
                          'minimum_top_area_ratio':ParameterValue(
                              LaunchConfiguration('rgbd_minimum_top_area_ratio'),value_type=float),
                          'record_input_lineage':True,'pair_rgbd_acquisitions':ParameterValue(
                              LaunchConfiguration('pair_rgbd_acquisitions'),value_type=bool)}]),
    ])
