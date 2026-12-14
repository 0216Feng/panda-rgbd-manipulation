"""Check the real launch bindings without starting Gazebo or MoveGroup."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
import pytest


LAUNCH = Path(__file__).resolve().parents[1] / "launch"
FLAG = "guarded_scene_monitor_cadence"
PARAM = "publish_planning_scene_hz"


def load_launch(filename):
    spec = importlib.util.spec_from_file_location("test_scene_monitor_launch", LAUNCH / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def declare(description, name, context):
    argument, = (action for action in description.entities
                 if isinstance(action, DeclareLaunchArgument) and action.name == name)
    argument.execute(context)


@pytest.mark.parametrize("selection, expected", [(None, None), ("false", None), ("true", 20.0)])
def test_only_authority_receives_the_override(monkeypatch, selection, expected):
    launch = load_launch("moveit_gazebo.launch.py")
    description = launch.generate_launch_description()
    monkeypatch.setattr(launch, "Node", lambda **parameters: parameters)
    context = LaunchContext()
    if selection is not None:
        context.launch_configurations[FLAG] = selection
    declare(description, FLAG, context)
    shared = {"publish_planning_scene": True}
    authority, = launch._move_group(context, shared)
    assert authority["name"] == "move_group"
    parameters, private_settings = authority["parameters"]
    assert parameters == shared == {"publish_planning_scene": True}
    assert private_settings.get(PARAM) == expected
    assert (PARAM in private_settings) == (expected is not None)


@pytest.mark.parametrize("filename, selector, value, expected", [
    ("gazebo_pick.launch.py", "fixed_pad_diagnostic", None, "false"),
    ("gazebo_pick.launch.py", "fixed_pad_diagnostic", "true", "true"),
    ("mtc_gazebo_execution.launch.py", "fixed_pad_scene", None, "false"),
    ("mtc_gazebo_execution.launch.py", "fixed_pad_scene", "negative_y", "true"),
])
def test_frozen_task_scope_forwards_the_override(filename, selector, value, expected):
    description = load_launch(filename).generate_launch_description()
    context = LaunchContext()
    if value is not None:
        context.launch_configurations[selector] = value
    declare(description, selector, context)
    include, = (action for action in description.entities
                if isinstance(action, IncludeLaunchDescription) and FLAG in dict(action.launch_arguments))
    flag = dict(include.launch_arguments)[FLAG]
    assert perform_substitutions(context, normalize_to_list_of_substitutions(flag)) == expected
