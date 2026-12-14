"""Exercise actual scoring callbacks: missing evidence must never permit motion."""

from copy import deepcopy
from math import isfinite
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.pick_plan_pipeline import (
    normalized_joint_limit_margin, grasp_candidate_prevalidation_feasible,
    grasp_candidate_clearance_eligible, grasp_candidate_prevalidation_score,
)
from panda_manipulation.panda_kinematics import panda_translational_manipulability
from test_virtual_gripper_state import HOME, NAMES, method


def callback(name):
    function = method(name)
    function.__globals__.update(
        isfinite=isfinite,
        normalized_joint_limit_margin=normalized_joint_limit_margin,
        panda_translational_manipulability=panda_translational_manipulability,
        grasp_candidate_prevalidation_feasible=grasp_candidate_prevalidation_feasible,
        grasp_candidate_prevalidation_score=grasp_candidate_prevalidation_score,
        EvaluateTrajectoryClearance=NS(Request=lambda: NS()),
    )
    return function


def observer():
    stopped, scored, steps = [], [], []
    node = NS(active=True, grasp_candidate_prevalidation_results=[],
              grasp_candidate_min_obstacle_clearance_m=0.0,
              record_step=lambda *args: steps.append(args),
              finalize_grasp_candidate_score=lambda *args: scored.append(args))
    def stop(reason):
        stopped.append(reason)
        node.active = False
    node.finish_failed = stop
    node.on_grasp_candidate_clearance_failure = lambda *args: callback(
        "on_grasp_candidate_clearance_failure")(node, *args)
    return node, stopped, scored, steps


@pytest.mark.parametrize("reason", ["service unavailable", "service response timed out",
                                    "service request error: connection lost"])
def test_missing_clearance_ends_pipeline_without_selection_or_recovery(reason):
    node, stopped, scored, steps = observer()
    result, candidate = {"feasible": True}, {"grasp_pitch_offset_deg": -20.}
    node.on_grasp_candidate_clearance_failure(reason, candidate, result, 1., 1, 0., None)
    assert not node.active and not scored
    assert node.grasp_candidate_prevalidation_results == [result]
    assert result["feasible"] is False
    assert result["scene_clearance_available"] is False
    assert result["candidate"] is candidate
    assert stopped == [f"grasp_candidate_clearance: {reason}"]
    assert steps == [("grasp_candidate_clearance", False, stopped[0])]


def response():
    return NS(success=True, message="ok", minimum_clearance_m=.04,
              unfiltered_minimum_clearance_m=.02, minimum_point_index=0,
              unfiltered_minimum_point_index=0, robot_link="panda_hand",
              world_object="barrier", unfiltered_robot_link="panda_hand",
              unfiltered_world_object="table")


@pytest.mark.parametrize("field,value", [
    ("success", False), ("minimum_clearance_m", float("nan")),
    ("unfiltered_minimum_clearance_m", float("inf")),
    ("robot_link", ""), ("world_object", ""),
    ("unfiltered_robot_link", ""), ("unfiltered_world_object", ""),
])
def test_malformed_success_or_service_error_fails_closed(field, value):
    node, stopped, scored, _ = observer()
    reply = response()
    setattr(reply, field, value)
    result = {"feasible": True}
    callback("on_grasp_candidate_clearance_result")(node, reply, {}, result, 1., 1, 0., None)
    assert len(stopped) == 1 and not scored
    assert result["feasible"] is False
    assert result["scene_clearance_available"] is False


@pytest.mark.parametrize("distance,feasible", [(.02, True), (-.005, False)])
def test_valid_signed_response_remains_distinct_from_missing_evidence(distance, feasible):
    node, stopped, scored, _ = observer()
    reply = response()
    reply.unfiltered_minimum_clearance_m = distance
    result = {"feasible": True}
    callback("on_grasp_candidate_clearance_result")(node, reply, {}, result, 1., 1, 0., None)
    assert not stopped and len(scored) == 1
    assert result["scene_clearance_available"] is True
    assert result["feasible"] is feasible
    assert result["minimum_scene_clearance_m"] == distance
    assert bool(result.get("scene_clearance_collision")) is (not feasible)


def test_late_reply_cannot_revive_failed_pipeline():
    node, stopped, scored, _ = observer()
    result = {"feasible": True}
    node.on_grasp_candidate_clearance_failure("timeout", {}, result, 1., 1, 0., None)
    saved = deepcopy(result)
    callback("on_grasp_candidate_clearance_result")(node, response(), {}, result, 1., 1, 0., None)
    assert result == saved and len(stopped) == 1 and not scored


@pytest.mark.parametrize("distance,eligible", [(.002, False), (.005, True), (.012, True)])
def test_clearance_response_enforces_configured_margin(distance, eligible):
    node, stopped, scored, _ = observer()
    node.grasp_candidate_min_obstacle_clearance_m = .005
    reply = response()
    reply.minimum_clearance_m = distance
    result = {"feasible": True}
    callback("on_grasp_candidate_clearance_result")(node, reply, {}, result, 1., 1, 0., None)
    assert not stopped and len(scored) == 1
    assert result["feasible"] is eligible
    assert bool(result.get("clearance_margin_rejected")) is (not eligible)


@pytest.mark.parametrize("evidence", [
    {}, {"scene_clearance_available": False, "minimum_obstacle_clearance_m": .02},
    {"scene_clearance_available": True},
    {"scene_clearance_available": True, "minimum_obstacle_clearance_m": float("nan")},
    {"scene_clearance_available": True, "minimum_obstacle_clearance_m": float("inf")},
])
def test_positive_clearance_margin_requires_finite_measured_evidence(evidence):
    assert not grasp_candidate_clearance_eligible(evidence, .005)


@pytest.mark.parametrize("collision", [False, True])
def test_rejected_clearance_keeps_reason_without_preventing_bounded_branch_search(collision):
    node, _, _, _ = observer()
    completed, prechecks = [], []
    node.grasp_candidate_min_obstacle_clearance_m = .005
    node.grasp_candidate_clearance_reference_m = .05
    node.grasp_candidate_prevalidation_min_fraction = .98
    node.grasp_candidate_prevalidation_min_joint_limit_margin = .01
    node.get_parameter = lambda _: NS(value=True)
    node.complete_grasp_cartesian_candidate = completed.append
    node.precheck_grasp_place_endpoint = lambda *args, **kwargs: prechecks.append(args)
    result = {"feasible": False, "clearance_margin_rejected": True,
              "scene_clearance_collision": collision, "joint_limit_margin": .3,
              "joint_path_length_rad": 1., "planning_time_s": .1,
              "minimum_obstacle_clearance_m": .002,
              "minimum_scene_clearance_m": -.005 if collision else .002}
    callback("finalize_grasp_candidate_score")(node, {}, result, 1., 1, 0., None)
    assert not completed and len(prechecks) == 1
    assert "minimum_obstacle_clearance_m=0.0020" in result["approach_rejection_reason"]
    assert "required_obstacle_clearance_m=0.0050" in result["approach_rejection_reason"]
    if collision:
        assert "signed_scene_clearance=-0.0050m" in result["approach_rejection_reason"]


@pytest.mark.parametrize("original_collision", [False, True])
def test_remeasured_alternative_does_not_inherit_rejected_clearance_flags(original_collision):
    node, stopped, scored, _ = observer()
    node.grasp_candidate_min_obstacle_clearance_m = .005
    result = {"feasible": True, "scene_clearance_collision": original_collision,
              "clearance_margin_rejected": True,
              "clearance_validation_history": [{"minimum_obstacle_clearance_m": .002,
                                                "clearance_margin_rejected": True}]}
    callback("on_grasp_candidate_clearance_result")(node, response(), {}, result, 1., 1, 0., None)
    assert not stopped and len(scored) == 1 and result["feasible"]
    assert not result["scene_clearance_collision"] and not result["clearance_margin_rejected"]
    assert grasp_candidate_clearance_eligible(result, .005)
    assert len(result["clearance_validation_history"]) == 2
    assert result["clearance_validation_history"][0]["clearance_margin_rejected"]
    assert result["clearance_validation_history"][1]["minimum_obstacle_clearance_m"] == .04


def selection_observer(rows, margin):
    node, stopped, _, steps = observer()
    verdicts = []
    node.grasp_candidate_min_obstacle_clearance_m = margin
    node.grasp_candidate_prevalidation_results = rows
    node.get_parameter = lambda _: NS(value=True)
    node.grasp_candidate_prevalidation_min_joint_limit_margin = .01
    node.grasp_candidate_prevalidation_round = 1
    node.grasp_candidate_prevalidation_max_rounds = 2
    node.grasp_candidate_prevalidation_start_state = None
    node.equivalent_grasp_yaw_offsets_deg = [0., 90.]
    node.planner_id = "RRTConnectkConfigDefault"
    node.publish_active_candidate = lambda: None
    node.get_logger = lambda: NS(info=lambda _: None, warn=lambda _: None)
    node.stop_after_grasp_candidate_prevalidation = True
    node.publish_result = lambda *args: verdicts.append(args)
    return node, stopped, verdicts, steps


def selection_row(distance, score, yaw=0.):
    return {"candidate": {"label": str(yaw)}, "score": score, "yaw_offset_deg": yaw,
            "feasible": True, "place_endpoint_valid": True, "loaded_path_valid": True,
            "joint_limit_margin": .3, "scene_clearance_available": True,
            "minimum_obstacle_clearance_m": distance}


def test_selection_prefers_eligible_clearance_over_higher_score():
    node, stopped, verdicts, _ = selection_observer([
        selection_row(.002, 110.), selection_row(.012, 100., 90.),
    ], .005)
    callback("select_prevalidated_grasp_candidate")(node)
    assert not stopped and verdicts == [("SUCCESS", "")]
    assert node.candidate == {"label": "90.0"}
    assert node.selected_grasp_candidate_metrics["minimum_obstacle_clearance_m"] == .012


@pytest.mark.parametrize("collision,margin", [(False, .005), (True, 0.)])
def test_bounded_recovery_cannot_select_below_margin_or_colliding_candidate(collision, margin):
    row = selection_row(.002, 110.)
    row.update(feasible=False, scene_clearance_collision=collision)
    node, stopped, verdicts, steps = selection_observer([row], margin)
    callback("select_prevalidated_grasp_candidate")(node)
    assert len(stopped) == 1 and not verdicts and not steps
    assert not node.active


@pytest.mark.parametrize("execution,scoring", [(False, True), (True, True), (False, False)])
def test_scoring_explicitly_preserves_virtual_fingers_and_does_not_mutate_execution(execution, scoring):
    node, stopped, scored, _ = observer()
    def trajectory():
        return NS(joint_trajectory=NS(joint_names=NAMES[:7], points=[
            NS(positions=HOME[:], velocities=[0.] * 7, accelerations=[], effort=[])]))
    contact = NS(joint_state=NS(name=NAMES, position=HOME + [.035, .035]))
    node.end_state_from_trajectory = lambda _: contact
    node.execute_trajectories = execution
    node.grasp_candidate_prevalidation_min_fraction = .98
    node.grasp_candidate_prevalidation_min_joint_limit_margin = .01
    node.enable_grasp_candidate_clearance_scoring = scoring
    node.group_name = "panda_arm"
    node.grasp_candidate_clearance_excluded_world_objects = ["table"]
    node.trajectory_clearance_client = "clearance"
    requests = []
    node.call_place_precheck_service = lambda client, request, success, failure: requests.append(request)
    solution, prefix = trajectory(), trajectory()
    original_solution, original_prefix = deepcopy(solution), deepcopy(prefix)
    result = {"joint_limit_margin": .3, "pre_grasp_trajectory": prefix}
    future = NS(result=lambda: NS(fraction=1., error_code=NS(val=1), solution=solution))
    callback("on_grasp_prevalidation_cartesian_result")(node, future, 0., {}, result)
    assert not stopped
    assert solution == original_solution and prefix == original_prefix
    if not scoring:
        assert not requests and len(scored) == 1
        return
    assert not scored and len(requests) == 1
    joints = requests[0].trajectory.joint_trajectory
    assert len(joints.points) == 2
    assert joints.joint_names == (NAMES[:7] if execution else NAMES)
    for point in joints.points:
        assert point.positions == (HOME if execution else HOME + [.035, .035])
        assert len(point.velocities) == len(joints.joint_names)
        assert not point.accelerations and not point.effort
