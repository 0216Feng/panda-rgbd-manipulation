"""Verify virtual joint continuity and the actual asynchronous audit method."""

import ast
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import time

import pytest

from panda_manipulation.pick_plan_pipeline import (
    PANDA_ARM_JOINTS, PANDA_FINGER_JOINTS, merge_joint_positions,
    virtual_gripper_samples,
    grasp_candidate_clearance_eligible,
    HAND_EFFORT_EXECUTION,
)
from panda_manipulation.shared_hand_execution import POLICY as HAND_EXECUTION_POLICY


HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
NAMES = PANDA_ARM_JOINTS + PANDA_FINGER_JOINTS


def method(name):
    path = Path(__file__).resolve().parents[1] / "panda_manipulation/pick_plan_pipeline.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    module = ast.parse("from __future__ import annotations")
    module.body.append(function)
    scope = {
        "__name__": "panda_manipulation.pick_plan_pipeline", "__package__": "panda_manipulation",
        "SHARED_HAND_EXECUTION": HAND_EXECUTION_POLICY,
        "HAND_EFFORT_EXECUTION": HAND_EFFORT_EXECUTION,
        "RobotState": lambda: NS(joint_state=NS(header=NS(stamp=None), name=[], position=[])),
        "deepcopy": deepcopy, "time": time, "json": __import__("json"),
        "virtual_gripper_samples": virtual_gripper_samples,
        "merge_joint_positions": merge_joint_positions,
        "grasp_candidate_clearance_eligible": grasp_candidate_clearance_eligible,
        "PANDA_FINGER_JOINTS": PANDA_FINGER_JOINTS,
        "PANDA_ARM_JOINTS": PANDA_ARM_JOINTS,
        "GetStateValidity": NS(Request=lambda: NS()),
        "MotionPlanRequest": lambda: NS(start_state=NS(is_diff=False)),
        "Constraints": lambda: NS(joint_constraints=[]),
        "JointConstraint": lambda: NS(),
    }
    exec(compile(module, str(path), "exec"), scope)
    return scope[name]


def test_merge_preserves_uncommanded_fingers_and_updates_arm():
    names, positions = merge_joint_positions(["panda_joint1"], [0.2], NAMES, HOME + [0.035, 0.035])
    assert names == NAMES
    assert positions == [0.2] + HOME[1:] + [0.035, 0.035]


@pytest.mark.parametrize("names,positions", [
    (["a", "a"], [0.0, 0.0]), (["a"], []), (["a"], [float("nan")]), ([""], [0.0]),
])
def test_joint_overrides_reject_malformed_state(names, positions):
    with pytest.raises(ValueError):
        merge_joint_positions(names, positions)


def test_dense_finger_sweep_preserves_arm_and_asymmetric_start():
    names, samples = virtual_gripper_samples(NAMES, HOME + [0.035, 0.025], 0.024)
    assert names == NAMES
    assert samples[0] == HOME + [0.035, 0.025]
    assert samples[-1] == HOME + [0.024, 0.024]
    assert all(row[:7] == HOME for row in samples)
    assert all(max(abs(a - b) for a, b in zip(left[-2:], right[-2:])) <= 0.001000001
               for left, right in zip(samples, samples[1:]))


@pytest.mark.parametrize("positions,target,step", [
    (HOME, 0.024, 0.001), (HOME + [0.04, 0.04], -0.001, 0.001),
    (HOME + [0.041, 0.04], 0.024, 0.001),
    (HOME + [0.04, 0.04], float("inf"), 0.001),
    (HOME + [0.04, 0.04], 0.024, 0.002),
    ([0.0] * 7 + [0.04, 0.04], 0.024, 0.001),
])
def test_virtual_sweep_fails_closed(positions, target, step):
    with pytest.raises(ValueError):
        virtual_gripper_samples(NAMES[:len(positions)], positions, target, step)


def observer():
    pending = []
    steps = []
    failed = []
    states = []
    node = NS(
        current_start_state=NS(joint_state=NS(name=NAMES, position=HOME + [0.035, 0.035]),
                               is_diff=True, attached_collision_objects=["payload"]),
        active=True, virtual_gripper_generation=0, virtual_gripper_checks=[],
        diagnostic_validity_client="validity", record_step=lambda *args: steps.append(args),
        finish_failed=lambda reason: failed.append(reason),
        publish_demo_state=lambda *args: states.append(args),
        get_logger=lambda: NS(info=lambda _: None),
        call_place_precheck_service=lambda client, request, success, failure, timeout_s:
            pending.append((request, success, failure, timeout_s)),
        get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: None)),
        execute_trajectories=False, visualize_only_execution=True,
    )
    return node, pending, steps, failed, states


def test_virtual_audit_checks_whole_robot_payload_and_commits_only_after_all_samples():
    node, pending, steps, failed, states = observer()
    original = node.current_start_state
    completed = []
    method("run_plan_only_gripper_step")(node, "gripper_closed", 0.024, "grasp_pose",
                                         lambda: completed.append(True))
    while pending:
        request, success, failure, timeout = pending.pop(0)
        assert node.current_start_state is original
        assert request.group_name == ""
        assert request.robot_state.attached_collision_objects == ["payload"]
        assert request.robot_state.is_diff is True
        assert request.robot_state.joint_state.name == NAMES
        assert 0.0 < timeout <= 5.0
        success(NS(valid=True, contacts=[]))
    assert not failed
    assert completed == [True]
    assert node.current_start_state.joint_state.position == HOME + [0.024, 0.024]
    assert states == [("gripper_closed", "grasp_pose", "planned_only")]
    assert steps[0][1] is True
    report = node.virtual_gripper_checks[0]
    assert report["success"] is True
    assert report["requested_samples"] == report["validated_samples"]


def test_collision_in_middle_sample_keeps_original_state_and_does_not_continue():
    node, pending, steps, failed, states = observer()
    original = node.current_start_state
    method("run_plan_only_gripper_step")(node, "gripper_closed", 0.024, None,
                                         lambda: pytest.fail("must not advance"))
    pending.pop(0)[1](NS(valid=True, contacts=[]))
    pending.pop(0)[1](NS(valid=False, contacts=[NS(contact_body_1="panda_leftfinger", contact_body_2="obstacle")]))
    assert node.current_start_state is original
    assert not pending and not states
    assert "sample 2/" in failed[0]
    assert node.virtual_gripper_checks[0]["success"] is False


def test_service_timeout_and_late_response_do_not_change_state():
    node, pending, steps, failed, states = observer()
    original = node.current_start_state
    method("run_plan_only_gripper_step")(node, "gripper_closed", 0.024, None, lambda: None)
    request, success, failure, _ = pending.pop()
    failure("service response timed out")
    node.active = False
    success(NS(valid=True, contacts=[]))
    assert "timed out" in failed[0]
    assert node.current_start_state is original
    assert not states and not pending


def test_plan_only_arm_endpoint_retains_fingers_without_copying_attached_bodies():
    node, *_ = observer()
    trajectory = NS(joint_trajectory=NS(joint_names=PANDA_ARM_JOINTS,
                                       points=[NS(positions=HOME)]))
    state = method("end_state_from_trajectory")(node, trajectory)
    assert state.joint_state.name == NAMES
    assert state.joint_state.position == HOME + [0.035, 0.035]
    assert state.is_diff is True


def test_plan_only_home_has_explicit_fingers_but_execution_home_remains_joint_only():
    node, *_ = observer()
    node.plan_only_initial_finger_position = 0.024
    state = method("fixed_home_state")(node)
    assert state.joint_state.name == NAMES
    assert state.joint_state.position == HOME + [0.024, 0.024]
    node.execute_trajectories = True
    node.visualize_only_execution = False
    assert method("fixed_home_state")(node).joint_state.name == PANDA_ARM_JOINTS


def test_virtual_hand_opens_before_candidate_generation_without_reopening_after_it():
    calls = []
    continuation = lambda: calls.append("arm")
    node = NS(
        planning_scene_ready_timer=None, execute_trajectories=False,
        reset_to_home_before_execute=False, validate_plan_only_gripper=True,
        visualize_only_execution=True, gripper_open_position=0.035,
        after_gripper_prepared=continuation,
        run_gripper_step=lambda name, target, pose, next_: (calls.append("open"), next_()),
        begin_grasp_candidate_prevalidation=lambda next_=None: (calls.append("candidates"), next_()),
    )
    node.with_payload_contacts = lambda phase, next_: next_()
    node.after_planning_scene_ready_contact = lambda: method("after_planning_scene_ready_contact")(node)
    method("after_planning_scene_ready")(node)
    assert calls == ["open", "candidates", "arm"]


def test_return_home_uses_virtual_retreat_state_and_only_arm_goal_constraints():
    node, *_ = observer()
    node.group_name = "panda_arm"
    node.planning_attempts = 1
    node.allowed_planning_time = 5.0
    node.ompl_velocity_scaling_factor = 0.1
    node.planning_pipeline_id = "ompl"
    node.planner_ids = ["RRTConnectkConfigDefault"]
    node.fixed_home_state = lambda: NS(joint_state=NS(name=NAMES, position=HOME + [0.024, 0.024]))
    node.current_start_state.joint_state.position[0] = 0.3
    request = method("make_home_motion_plan_request")(node)
    assert request.start_state.joint_state.position == [0.3] + HOME[1:] + [0.035, 0.035]
    assert request.start_state.is_diff is True
    assert [item.joint_name for item in request.goal_constraints[0].joint_constraints] == PANDA_ARM_JOINTS
    node.execute_trajectories = True
    node.visualize_only_execution = False
    assert not hasattr(method("make_home_motion_plan_request")(node).start_state, "joint_state")
