"""Opt-in lifecycle fixes preserve upstream planning and exact source provenance."""
import hashlib
import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]


def load_launch_module(name):
    path = ROOT / 'src/panda_manipulation/launch' / name
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_vendored_move_group_has_only_recorded_lifecycle_changes():
    folder = ROOT / 'src/panda_manipulation_cpp/third_party/moveit2'
    text = (folder / 'move_group.cpp').read_text()
    metadata = json.loads((folder / 'provenance.json').read_text())
    patched = ('    move_group::MoveGroupExe mge(moveit_cpp, default_planning_pipeline, debug, capability_library_guard);\n'
               "    // Destroy the executor's waitables before capability plugins are unloaded.\n"
               '    rclcpp::executors::MultiThreadedExecutor executor;')
    upstream = ('    rclcpp::executors::MultiThreadedExecutor executor;\n\n'
                '    move_group::MoveGroupExe mge(moveit_cpp, default_planning_pipeline, debug);')
    assert text.count(patched) == 1
    restored = text.replace(patched, upstream)
    restored = restored.replace('#include <pluginlib/class_loader.hpp>\n', '')
    guard = ('  // ROS weak callback entries can outlive plugin instances during teardown.\n'
             '  pluginlib::ClassLoader<move_group::MoveGroupCapability> capability_library_guard(\n'
             '      "moveit_ros_move_group", "move_group::MoveGroupCapability");\n'
             '  pluginlib::ClassLoader<planning_interface::PlannerManager> planner_library_guard(\n'
             '      "moveit_core", "planning_interface::PlannerManager");\n'
             '  pluginlib::ClassLoader<planning_interface::PlanningRequestAdapter> request_library_guard(\n'
             '      "moveit_core", "planning_interface::PlanningRequestAdapter");\n'
             '  pluginlib::ClassLoader<planning_interface::PlanningResponseAdapter> response_library_guard(\n'
             '      "moveit_core", "planning_interface::PlanningResponseAdapter");\n'
             '  pluginlib::ClassLoader<moveit_controller_manager::MoveItControllerManager> controller_library_guard(\n'
             '      "moveit_core", "moveit_controller_manager::MoveItControllerManager");\n')
    load = ('  std::string controller_plugin;\n'
            '  if (nh->get_parameter("moveit_controller_manager", controller_plugin) && !controller_plugin.empty())\n'
            '    controller_library_guard.loadLibraryForClass(controller_plugin);\n')
    assert restored.count(guard) == 1 and restored.count(load) == 1
    assert text.index('controller_library_guard(') < text.index('rclcpp::Node::SharedPtr nh')
    restored = restored.replace(guard, '').replace(load, '')
    planners = ('  std::set<std::string> guarded_planners;\n'
                '  std::set<std::string> guarded_requests;\n'
                '  std::set<std::string> guarded_responses;\n'
                '  for (const auto& pipeline : moveit_cpp_options.planning_pipeline_options.pipeline_names)\n'
                '  {\n'
                '    std::vector<std::string> plugins;\n'
                '    if (nh->get_parameter(pipeline + ".planning_plugins", plugins))\n'
                '      for (const auto& plugin : plugins)\n'
                '        if (guarded_planners.insert(plugin).second)\n'
                '          planner_library_guard.loadLibraryForClass(plugin);\n'
                '    if (nh->get_parameter(pipeline + ".request_adapters", plugins))\n'
                '      for (const auto& plugin : plugins)\n'
                '        if (guarded_requests.insert(plugin).second)\n'
                '          request_library_guard.loadLibraryForClass(plugin);\n'
                '    if (nh->get_parameter(pipeline + ".response_adapters", plugins))\n'
                '      for (const auto& plugin : plugins)\n'
                '        if (guarded_responses.insert(plugin).second)\n'
                '          response_library_guard.loadLibraryForClass(plugin);\n'
                '  }\n\n')
    assert restored.count(planners) == 1
    restored = restored.replace(planners, '')
    constructor = ('  MoveGroupExe(const moveit_cpp::MoveItCppPtr& moveit_cpp, const std::string& default_planning_pipeline, bool debug,\n'
                   '               pluginlib::ClassLoader<MoveGroupCapability>& capability_library_guard)\n'
                   '    : capability_library_guard_(capability_library_guard)')
    original_constructor = ('  MoveGroupExe(const moveit_cpp::MoveItCppPtr& moveit_cpp, '
                            'const std::string& default_planning_pipeline, bool debug)')
    member = '  pluginlib::ClassLoader<MoveGroupCapability>& capability_library_guard_;\n'
    capability_load = '        capability_library_guard_.loadLibraryForClass(capability);\n'
    assert restored.count(constructor) == restored.count(member) == restored.count(capability_load) == 1
    restored = restored.replace(constructor, original_constructor).replace(member, '').replace(capability_load, '')
    assert hashlib.sha256(restored.encode()).hexdigest() == metadata['upstream_sha256']
    assert 'Software License Agreement (BSD License)' in text


@pytest.mark.parametrize('gui', ['true', 'false', 'True', '1', '0'])
@pytest.mark.parametrize('backend', ['cli', 'native'])
def test_exactly_one_gazebo_server_path_is_enabled(gui, backend):
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription
    context = LaunchContext()
    context.launch_configurations.update(gui=gui, gazebo_server_backend=backend, sdk_render_worker_profile='stock')
    module = load_launch_module('gazebo_control.launch.py')
    actions = [action for action in module.generate_launch_description().entities
               if isinstance(action, IncludeLaunchDescription)]
    enabled = [index for index, action in enumerate(actions) if action.condition.evaluate(context)]
    native = module.native_server(context)
    assert len(actions) == 2 and all(isinstance(action, IncludeLaunchDescription) for action in native)
    enabled.extend(len(actions) + index for index, _ in enumerate(native))
    expected = 0 if gui.lower() in ('true', '1') else (1 if backend == 'cli' else 2)
    assert enabled == [expected]


@pytest.mark.parametrize('enabled', ['false', 'true', 'True', '1', '0'])
def test_move_group_lifecycle_entry_point_is_explicitly_selected(monkeypatch, enabled):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.actions import Node
    context = LaunchContext()
    context.launch_configurations['move_group_lifecycle_fix'] = enabled
    module = load_launch_module('moveit_gazebo.launch.py')
    monkeypatch.setattr(module, 'finger_description', lambda *_args, **_kwargs: [])
    description = module.generate_launch_description()
    cadence, = (action for action in description.entities
                if isinstance(action, DeclareLaunchArgument) and action.name == 'guarded_scene_monitor_cadence')
    cadence.execute(context)
    node, = (entity for action in description.entities if isinstance(action, OpaqueFunction)
             for entity in (action.execute(context) or []) if isinstance(entity, Node))
    package = perform_substitutions(context, normalize_to_list_of_substitutions(node.node_package))
    executable = perform_substitutions(context, normalize_to_list_of_substitutions(node.node_executable))
    patched = enabled.lower() in ('true', '1')
    assert package == ('panda_manipulation_cpp' if patched else 'moveit_ros_move_group')
    assert executable == ('move_group_lifecycle' if patched else 'move_group')
