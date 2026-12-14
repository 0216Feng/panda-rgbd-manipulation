"""Keep the guarded model parameters on the single native MoveGroup node."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from tempfile import TemporaryDirectory

from launch import LaunchContext
from launch.actions import RegisterEventHandler
import pytest
import yaml


@pytest.fixture
def launch_module(monkeypatch, tmp_path):
    path = Path(__file__).resolve().parents[1] / "launch" / "moveit_gazebo.launch.py"
    spec = spec_from_file_location("guarded_move_group_test_launch", path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    temporaries = []

    def temporary(**kwargs):
        directory = TemporaryDirectory(dir=tmp_path, **kwargs)
        temporaries.append(directory)
        return directory

    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(module, "TemporaryDirectory", temporary)
    try:
        yield module
    finally:
        for directory in temporaries:
            directory.cleanup()


def launch_context(guarded, lifecycle):
    context = LaunchContext()
    context.launch_configurations.update(
        guarded_scene_monitor_cadence=guarded, move_group_lifecycle_fix=lifecycle,
        owned_execute_trajectory="true", use_scene_origin="true",
    )
    return context


def test_guarded_native_name_and_scoped_parameters(launch_module):
    cleanup, node = launch_module._move_group(launch_context("true", "true"), {
        "robot_description": "<robot/>",
        "robot_description_semantic": "<robot name=\"panda\"/>",
        "publish_planning_scene_hz": 10.0,
        "trajectory_execution": {"allowed_start_tolerance": 0.01},
    })
    assert isinstance(cleanup, RegisterEventHandler)
    assert node["executable"] == "move_group_lifecycle"
    assert node["name"] is None
    assert "remappings" not in node
    path, = node["parameters"]
    params = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    assert set(params) == {"/move_group", "/moveit_simple_controller_manager"}
    assert params["/moveit_simple_controller_manager"] == {"ros__parameters": {"use_sim_time": True}}
    owner = params["/move_group"]["ros__parameters"]
    assert owner["robot_description"] == "<robot/>"
    assert owner["robot_description_semantic"] == '<robot name="panda"/>'
    assert owner["trajectory_execution.allowed_start_tolerance"] == 0.01
    assert owner["use_sim_time"] is True and owner["publish_planning_scene_hz"] == 20.0
    assert owner["capabilities"].split() == [
        "panda_manipulation_cpp/OwnedExecuteTrajectory", "panda_manipulation_cpp/SceneOrigin",
    ]
    assert owner["disable_capabilities"] == "move_group/MoveGroupExecuteTrajectoryAction"


@pytest.mark.parametrize(("guarded", "lifecycle", "executable"), (
    ("false", "false", "move_group"), ("false", "true", "move_group_lifecycle"), ("true", "false", "move_group"),
))
def test_legacy_and_non_lifecycle_keep_existing_launch(launch_module, guarded, lifecycle, executable):
    original = {"robot_description": "<robot/>"}
    node, = launch_module._move_group(launch_context(guarded, lifecycle), original)
    assert node["name"] == "move_group"
    assert node["executable"] == executable and node["parameters"][0] is original


def test_guarded_launch_refuses_a_namespace_that_misses_the_root_authority(launch_module):
    context = launch_context("true", "true")
    context.launch_configurations["ros_namespace"] = "/foreign"
    with pytest.raises(ValueError, match="root /move_group authority"):
        launch_module._move_group(context, {})
