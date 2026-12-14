"""Isolated actual-model collision audit; starts no controller or simulation."""

import hashlib
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from panda_manipulation.planning_world import planning_model_manifest
from panda_manipulation.shared_grasp_candidates import native_parameters


def launch_nodes(context):
    package = Path(get_package_share_directory('panda_manipulation'))
    config = (MoveItConfigsBuilder('panda', package_name='moveit_resources_panda_moveit_config')
              .robot_description(file_path=str(package / 'urdf/panda_gz.urdf.xacro'))
              .trajectory_execution(file_path=str(package / 'config/moveit_gazebo_controllers.yaml'))
              .planning_pipelines(default_planning_pipeline='ompl',
                                  pipelines=['ompl', 'pilz_industrial_motion_planner', 'stomp'])
              .to_moveit_configs().to_dict())
    manifest = planning_model_manifest(config, get_package_share_directory('moveit_resources_panda_description'))
    manifest['expanded_urdf_sha256'] = hashlib.sha256(config['robot_description'].encode()).hexdigest()
    manifest['expanded_srdf_sha256'] = hashlib.sha256(config['robot_description_semantic'].encode()).hexdigest()
    with Path(LaunchConfiguration('model_evidence_file').perform(context)).open('x', encoding='utf-8') as stream:
        json.dump(manifest, stream, sort_keys=True, indent=2, allow_nan=False)
        stream.write('\n')
    node = Node(package='panda_manipulation_cpp', executable='preclose_geometry_audit',
                output='screen', parameters=[config, native_parameters()])
    return [RegisterEventHandler(OnProcessExit(target_action=node,
             on_exit=[EmitEvent(event=Shutdown(reason='geometry audit completed'))])), node]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('model_evidence_file'), OpaqueFunction(function=launch_nodes)])
