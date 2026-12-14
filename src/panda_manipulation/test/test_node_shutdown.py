"""Exercise real node shutdown control flow without masking runtime errors."""

import ast
from pathlib import Path
from types import SimpleNamespace as NS
import signal
import subprocess

import pytest

from test_release_reproducibility import MODULE as SMOKE


ROOT = Path(__file__).resolve().parents[1] / "panda_manipulation"
NODES = ("scene_manager", "aruco_pose_estimator", "grasp_pose_generator",
         "manipulation_marker_publisher", "manipulation_task_manager",
         "rgbd_target_pose_estimator", "gazebo_pick_validator", "aruco_perception_validator",
         "target_object_manager", "pick_plan_pipeline", "attachment_readback", "home_feedback", "transfer_diagnostics",
         "depth_obstacle_tracker", "dynamic_obstacle_controller",
         "dynamic_obstacle_perception_validator", "trajectory_safety_monitor")


class ExternalShutdown(Exception):
    pass


def shutdown_code(name):
    tree = ast.parse((ROOT / f"{name}.py").read_text())
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main")
    block = next(node for node in main.body if isinstance(node, ast.Try) and any(
        isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
        and isinstance(call.func.value, ast.Name) and call.func.value.id == "rclpy"
        and call.func.attr == "spin" for call in ast.walk(node)))
    return compile(ast.Module(body=[block], type_ignores=[]), str(ROOT / f"{name}.py"), "exec")


@pytest.mark.parametrize("name", NODES)
@pytest.mark.parametrize("outcome", ["normal", "keyboard", "external", "runtime", "destroy"])
def test_node_shutdown_handles_only_shutdown_events_and_always_cleans_context(name, outcome):
    events = []
    def spin(_, **_options):
        events.append("spin")
        error = {"keyboard": KeyboardInterrupt, "external": ExternalShutdown,
                 "runtime": RuntimeError}.get(outcome)
        if error:
            raise error("test spin")
    def destroy():
        events.append("destroy")
        if outcome == "destroy":
            raise RuntimeError("test destroy")
    scope = {"node": NS(destroy_node=destroy, get_parameter=lambda _: NS(value=False)),
             "executor": None, "receiver": None, "ExternalShutdownException": ExternalShutdown,
             "__package__": "panda_manipulation", "os": NS(environ={}),
             "rclpy": NS(spin=spin, try_shutdown=lambda: events.append("shutdown"))}
    code = shutdown_code(name)
    if outcome in ("runtime", "destroy"):
        with pytest.raises(RuntimeError, match="test"):
            exec(code, scope)
    else:
        exec(code, scope)
    assert events == ["spin", "destroy", "shutdown"]


@pytest.mark.parametrize('fault', ['none', 'spin', 'close'])
def test_pick_pipeline_closes_owned_tail_before_destroying_node(monkeypatch, fault):
    from panda_manipulation import held_tail_receiver

    events = []
    source = object()
    node = NS(independent_held_tail=True, held_dispatch_inputs=source,
              get_parameter=lambda _: NS(value=False), destroy_node=lambda: events.append('destroy'))

    def close():
        events.append('close')
        if fault == 'close':
            raise RuntimeError('test close')

    def receiver(owner, inputs):
        assert owner is node and inputs is source
        events.append('open')
        return NS(close=close)

    def spin(owner, *, executor):
        assert owner is node and executor is None
        events.append('spin')
        if fault == 'spin':
            raise RuntimeError('test spin')

    monkeypatch.setattr(held_tail_receiver, 'HeldTailReceiver', receiver)
    scope = dict(__name__='panda_manipulation.pick_plan_pipeline', __package__='panda_manipulation',
                 node=node, receiver=None, executor=None, ExternalShutdownException=ExternalShutdown,
                 os=NS(environ={}),
                 rclpy=NS(spin=spin, try_shutdown=lambda: events.append('shutdown')))
    if fault != 'none':
        with pytest.raises(RuntimeError, match='test '+fault):
            exec(shutdown_code('pick_plan_pipeline'), scope)
    else:
        exec(shutdown_code('pick_plan_pipeline'), scope)
    assert events == ['open', 'spin', 'close', 'destroy', 'shutdown']


@pytest.mark.parametrize("escalate,exit_code", [(False, 0), (True, 0), (False, 1)])
def test_runner_signals_launch_first_and_only_escalates_the_group(monkeypatch, escalate, exit_code):
    sent, group = [], []
    process = NS(pid=123, returncode=None, send_signal=sent.append)
    waits = []
    def wait(timeout):
        waits.append(timeout)
        if escalate and len(waits) == 1:
            raise subprocess.TimeoutExpired("ros2 launch", timeout)
        process.returncode = exit_code
        return exit_code
    process.wait = wait
    monkeypatch.setattr(SMOKE.os, "killpg", lambda pid, sig: group.append((pid, sig)))
    assert SMOKE.stop_launch(process) is (not escalate and exit_code == 0)
    assert sent == [signal.SIGINT]
    assert group == ([(123, signal.SIGTERM)] if escalate else [])


@pytest.mark.parametrize("tail,graceful,expected", [
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\n", True, True),
    ("", True, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\n", False, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\nTraceback (most recent call last)", True, False),
    ("[ERROR] [scene-1]: process has died [pid 1, exit code 1]", True, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\nStack trace (most recent call last)", True, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\nSEVERE WARNING!!! Attempting to unload library", True, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\nreceived signal SIGSEGV", True, False),
    ("[INFO] [scene-1]: process has finished cleanly [pid 1]\nfailed to terminate", True, False),
])
def test_shutdown_report_requires_all_started_nodes_to_finish_without_errors(tail, graceful, expected):
    output = "[INFO] [scene-1]: process started with pid [1]\n" + tail
    assert SMOKE.shutdown_report(output, graceful)["verified"] is expected


def test_empty_log_cannot_verify_clean_shutdown():
    assert SMOKE.shutdown_report("", True)["verified"] is False
