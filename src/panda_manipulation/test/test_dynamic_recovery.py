"""Adversarial asynchronous cancellation and measured-stop cases."""

from concurrent.futures import Future
from copy import deepcopy
from types import SimpleNamespace as NS
from typing import List, Optional
import pytest
from panda_manipulation import dynamic_recovery as recovery
from panda_manipulation.home_feedback import JOINT_NAMES

STEP = "ompl_to_pre_grasp"


def stamp(n):
    a, b = divmod(n, 10**9)
    return NS(sec=a, nanosec=b)


def sample(ns, x=0.0, speed=0.0):
    return NS(
        name=JOINT_NAMES[:],
        header=NS(stamp=stamp(ns)),
        position=[x] + [0.0] * 6 + [0.035, 0.035],
        velocity=[speed] + [0.0] * 8,
    )


def fixture(monkeypatch):
    monkeypatch.setattr(recovery, "trajectory_digest", lambda traj: "f" * 64)
    tick = NS(wall=1.0, ros=10**9)
    sent, plans, failures, timers = [], [], [], []
    ack, result = Future(), Future()
    handle = NS(goal_id=NS(uuid=[8] * 16))

    def cancel():
        sent.append(True)
        return ack

    handle.cancel_goal_async = cancel

    def timer(period, cb, clock):
        t = NS(cancel=lambda: None, invoke=cb)
        timers.append(t)
        return t

    node = NS(
        active=True,
        active_execute_goal_handle=handle,
        active_execution_step=STEP,
        latest_joint_state=sample(tick.ros),
        latest_joint_state_received_monotonic_s=tick.wall,
        dynamic_replan_count=0,
        maximum_dynamic_replans=3,
        dynamic_replan_events=[],
        dynamic_replan_settle_s=0.75,
        create_timer=timer,
        destroy_timer=timers.remove,
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=tick.ros)),
        measured_robot_state=lambda: NS(joint_state=deepcopy(node.latest_joint_state)),
        record_step=lambda *a: None,
        finish_failed=failures.append,
    )
    owned = recovery.DynamicExecution(
        node,
        handle,
        result,
        STEP,
        object(),
        lambda: plans.append(node.current_start_state),
        object(),
        now=lambda: tick.wall,
    )
    node.dynamic_execution = owned
    payload = dict(
        execution=deepcopy(owned.binding),
        event="trajectory_invalidated",
        step=STEP,
        trajectory_index=2,
        check_latency_s=0.005,
        collision_lead_time_s=0.3,
        collision_contacts=[["panda_link5", "dynamic_obstacle_depth"]],
        obstacle=dict(
            state="TRACKING", cluster_points=24, frame_id="panda_link0", center=[0.37, 0.0, 0.15]
        ),
    )

    def move(seconds=0.11, x=0.025, v=0.0, age=0):
        tick.wall += seconds
        tick.ros += round(seconds * 1e9)
        node.latest_joint_state = sample(tick.ros - age, x, v)
        node.latest_joint_state_received_monotonic_s = tick.wall
        owned.stop.on_clock(stamp(tick.ros), tick.wall)
        owned.stop.on_joint(node.latest_joint_state, tick.wall)

    def acknowledge(ids=(8,), code=0):
        ack.set_result(
            NS(return_code=code, goals_canceling=[NS(goal_id=NS(uuid=[i] * 16)) for i in ids])
        )

    def terminal(status=5, code=-7):
        result.set_result(NS(status=status, result=NS(error_code=NS(val=code))))

    move()
    return NS(**locals())


def settle(f, **options):
    for i in range(11):
        f.move(**options)
        f.owned.tick()
        if f.owned.closed:
            break


@pytest.mark.parametrize("reverse", [False, True])
def test_requires_both_terminal_and_ack_before_sampling(monkeypatch, reverse):
    f = fixture(monkeypatch)
    assert f.owned.request(f.payload)
    assert f.owned.event["collision_contacts"] == f.payload["collision_contacts"]
    assert f.owned.event["collision_contacts"] is not f.payload["collision_contacts"]
    assert not f.owned.request(f.payload) and f.sent == [True]
    first, second = (f.terminal, f.acknowledge) if reverse else (f.acknowledge, f.terminal)
    first()
    f.move()
    assert f.owned.stop.started_at is None and not f.plans
    second()
    assert not f.plans
    settle(f)
    assert len(f.plans) == 1 and not f.failures and not f.timers
    assert f.plans[0].joint_state.position[0] == 0.025 and f.plans[0].is_diff
    assert f.node.dynamic_replan_count == 1 and f.node.dynamic_execution is None
    assert recovery.verify_event(f.owned.event)["positions"] == f.plans[0].joint_state.position
    f.owned.tick()
    assert len(f.plans) == 1


@pytest.mark.parametrize(
    "field", ["step", "policy", "uuid", "digest", "no-goal", "inactive", "boolean"]
)
def test_stale_invalidation_cannot_cancel_another_execution(monkeypatch, field):
    f = fixture(monkeypatch)
    if field == "step":
        f.payload["step"] = "other"
    if field == "policy":
        f.payload["event"] = "other"
    if field == "uuid":
        f.payload["execution"]["goal_uuid"] = [2] * 16
    if field == "digest":
        f.payload["execution"]["trajectory_sha256"] = "e" * 64
    if field == "no-goal":
        f.payload.pop("execution")
    if field == "inactive":
        f.node.active = False
    if field == "boolean":
        f.payload["execution"]["goal_uuid"][3] = True
    assert not f.owned.request(f.payload)
    assert not f.sent and not f.node.dynamic_replan_events


@pytest.mark.parametrize(
    "fault",
    [
        "wrong",
        "duplicate",
        "denied",
        "timeout",
        "ack-exception",
        "unconfirmed",
        "aborted",
        "success",
        "wrong-code",
        "terminal-timeout",
        "no-budget",
        "no-replan",
        "stale-trigger",
        "empty-obstacle",
        "missing-pairs",
        "other-pairs",
        "mixed-pairs",
        "no-movement",
        "gap",
        "stale-header",
        "drift",
        "speed",
        "late-motion",
        "clock-reset",
        "no-feedback",
    ],
)
def test_no_replanning_without_bounded_goal_and_joint_proof(monkeypatch, fault):
    f = fixture(monkeypatch)
    if fault == "stale-trigger":
        f.node.latest_joint_state_received_monotonic_s -= 2
    if fault == "no-movement":
        f.move(x=0.001)
    if fault == "missing-pairs":
        f.payload.pop("collision_contacts")
    if fault == "other-pairs":
        f.payload["collision_contacts"] = [["table", "panda_link3"]]
    if fault == "mixed-pairs":
        f.payload["collision_contacts"].append(["panda_link3", "panda_link5"])
    if fault == "empty-obstacle":
        f.payload["obstacle"] = None
    if fault == "no-budget":
        f.node.maximum_dynamic_replans = 0
    if fault == "no-replan":
        f.owned.callback = None
    assert f.owned.request(f.payload) and f.sent == [True]
    if fault == "wrong":
        f.acknowledge((1,))
    elif fault == "duplicate":
        f.acknowledge((8, 8))
    elif fault == "denied":
        f.acknowledge(code=1)
    elif fault == "unconfirmed":
        f.acknowledge(())
    elif fault == "ack-exception":
        f.ack.set_exception(RuntimeError("transport"))
    elif fault != "timeout":
        f.acknowledge()
    if fault == "aborted":
        f.terminal(status=6)
    elif fault == "success":
        f.terminal(status=4, code=1)
    elif fault == "wrong-code":
        f.terminal(code=-4)
    elif fault != "terminal-timeout":
        f.terminal()
    if fault in ("timeout", "terminal-timeout"):
        f.move(seconds=5.01)
        f.owned.observer.tick()
    if not f.owned.closed:
        if fault == "no-feedback":
            f.tick.wall += 2.1
            f.owned.tick()
        else:
            for i in range(12):
                f.move(
                    seconds=0.61 if fault == "gap" and i == 3 else 0.11,
                    x=0.025 + 0.01 * i if fault == "drift" else 0.025,
                    v=0.04 if fault == "speed" else 0.0,
                    age=900000000 if fault == "stale-header" else 0,
                )
                if fault == "clock-reset":
                    f.owned.stop.on_clock(stamp(1), f.tick.wall)
                if fault == "late-motion":
                    f.node.latest_joint_state.position[0] = 0.1
                f.owned.tick()
                if f.owned.closed:
                    break
    assert f.failures and f.owned.closed and not f.plans and not f.timers
    assert f.node.dynamic_replan_count == 0


@pytest.mark.parametrize("reverse", [False, True])
def test_feedback_at_later_callback_time_cannot_start_the_window(monkeypatch, reverse):
    f = fixture(monkeypatch)
    f.owned.request(f.payload)
    first, second = (f.terminal, f.acknowledge) if reverse else (f.acknowledge, f.terminal)
    first()
    f.move(seconds=0.008)
    second()
    boundary = f.tick.ros
    f.move(seconds=0.0002, age=200000)
    assert not f.owned.stop.samples and f.owned.stop.excluded[0]["stamp_ns"] == boundary
    assert f.owned.stop.latest_at is None
    for _ in range(10):
        f.move()
        f.owned.tick()
    assert not f.plans
    f.move()
    f.owned.tick()
    assert len(f.plans) == 1 and not f.failures
    event = deepcopy(f.owned.event)
    feedback = event["stop_feedback"]
    assert feedback["samples"][0]["stamp_ns"] > boundary
    assert feedback["elapsed_s"] - feedback["samples"][0]["elapsed_s"] >= 1
    assert recovery.verify_event(event)
    feedback["pre_boundary"][0]["stamp_ns"] = boundary + 1
    with pytest.raises(ValueError, match="boundary"):
        recovery.verify_event(event)


@pytest.mark.parametrize(
    "remaining", [1.908, 2.47, 8.0, 9.999, 10.0, 14.0, None, "bad", float("inf")]
)
def test_do_not_launch_into_simulator_shutdown(remaining):
    failures, steps = [], []
    node = NS(finish_failed=failures.append, record_step=lambda *args: steps.append(args))
    deadline = str(100 + remaining) if isinstance(remaining, float) else remaining
    ok = recovery.admit_dynamic_plan(node, "ompl_to_approach_recovery", 8.0, deadline, 100.0)
    if remaining in (None, 10.0, 14.0):
        assert ok and not failures and not steps
    else:
        assert (
            not ok
            and len(failures) == 1
            and steps == [("dynamic_plan_budget_refused", False, failures[0])]
        )


def test_stuck_boundary_cannot_authorize_motion(monkeypatch):
    f = fixture(monkeypatch)
    f.owned.request(f.payload)
    f.acknowledge()
    f.terminal()
    f.move(seconds=0.51, age=510000000)
    f.owned.tick()
    assert f.failures and not f.plans and not f.owned.stop.samples


def test_live_joint_ahead_of_node_clock_waits_for_confirmation(monkeypatch):
    f = fixture(monkeypatch)
    f.owned.request(f.payload)
    f.acknowledge()
    f.terminal()
    for _ in range(11):
        f.move()
    f.node.latest_joint_state.header.stamp = stamp(f.tick.ros + 1_000_000)
    f.owned.tick()
    assert not f.plans and not f.failures
    f.tick.ros += 1_000_000
    f.tick.wall += 0.001
    f.owned.stop.on_clock(stamp(f.tick.ros), f.tick.wall)
    f.owned.tick()
    assert len(f.plans) == 1 and not f.failures


def test_late_ack_or_timer_cannot_advance_replaced_or_inactive_session(monkeypatch):
    f = fixture(monkeypatch)
    f.owned.request(f.payload)
    f.terminal()
    replacement = object()
    f.node.dynamic_execution = replacement
    f.acknowledge()
    assert f.node.dynamic_execution is replacement and not f.failures and not f.plans
    g = fixture(monkeypatch)
    g.owned.request(g.payload)
    g.acknowledge()
    g.terminal()
    g.node.active = False
    g.owned.tick()
    assert not g.plans and not g.timers


@pytest.mark.parametrize(
    "fault", ["id", "clock", "trigger", "position", "velocity", "stamp", "goal", "seed"]
)
def test_independent_readback_rejects_changed_evidence(monkeypatch, fault):
    f = fixture(monkeypatch)
    f.owned.request(f.payload)
    f.acknowledge()
    f.terminal()
    settle(f)
    row = deepcopy(f.owned.event)
    if fault == "id":
        row["execution"]["goal_uuid"] = [1] * 16
    if fault == "clock":
        row["stop_feedback"]["samples"][-1]["clock_confirmation"]["stamp_ns"] += 1
    if fault == "trigger":
        row["trigger"]["displacement_rad"][0] = 0.0
    if fault == "position":
        row["stop_feedback"]["samples"][-2]["positions"][0] += 0.01
    if fault == "velocity":
        row["stop_feedback"]["samples"][-2]["velocities"][1] = 1.0
    if fault == "stamp":
        row["cancel_response_time_ns"] = 0
    if fault == "goal":
        row["cancellation"]["ack_goal_uuids"] = []
    if fault == "seed":
        row["replan_start"]["positions"][1] = 0.01
    with pytest.raises(ValueError):
        recovery.verify_event(row)


def monitor_methods():
    """Execute the actual ROS handlers against a deterministic, delayed validity reply."""
    import ast
    import json
    from pathlib import Path
    from panda_manipulation import trajectory_safety_monitor

    tree = ast.parse(Path(trajectory_safety_monitor.__file__).read_text())
    wanted = {
        "on_display_trajectory",
        "on_demo_state",
        "on_state_validity",
        "on_obstacle_detection",
    }
    nodes = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in wanted]
    env = dict(
        json=json,
        String=NS,
        DisplayTrajectory=NS,
        valid_identity=recovery.valid_identity,
        trajectory_digest=lambda value: value.digest,
        trajectory_collision_lead_s=lambda *a: 0.3,
    )
    exec(compile(ast.Module(body=nodes, type_ignores=[]), "safety_monitor", "exec"), env)
    return NS(**{k: env[k] for k in wanted})


def test_frame_during_validity_query_retains_one_pending_check():
    import json

    method = monitor_methods().on_obstacle_detection
    clock = NS(nanoseconds=1000)
    node = NS(
        active_step=STEP,
        hazard_sent=False,
        check_busy=True,
        pending_check_ns=None,
        scene_settle_ns=50,
        get_clock=lambda: NS(now=lambda: clock),
    )

    def frame(x):
        method(node, NS(data=json.dumps(dict(state="TRACKING", center=[x, 0, 0]))))

    frame(1)
    assert node.pending_check_ns == 1050 and node.check_busy
    clock.nanoseconds += 10
    frame(2)
    assert node.pending_check_ns == 1050 and node.obstacle_payload["center"][0] == 2
    node.hazard_sent = True
    node.pending_check_ns = None
    frame(3)
    assert node.pending_check_ns is None


def test_repeated_step_ignores_old_display_terminal_and_delayed_validity():
    import json

    callbacks = monitor_methods()
    node = NS(
        active_step=None,
        monitored_step_prefixes=("ompl_",),
        displays={},
        execution=None,
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=1000000000)),
        scene_settle_ns=1,
    )

    def state(index, mode="executing"):
        binding = dict(goal_uuid=[index] * 16, trajectory_sha256=str(index) * 64)
        callbacks.on_demo_state(
            node, NS(data=json.dumps(dict(mode=mode, step=STEP, execution=binding)))
        )

    def display(index):
        callbacks.on_display_trajectory(node, NS(trajectory=[NS(digest=str(index) * 64)]))

    display(1)
    state(1)
    old = node.execution
    assert node.latest_trajectory.digest == "1" * 64
    state(2)
    assert node.latest_trajectory is None
    display(2)
    current = node.execution
    node.check_busy = True
    node.check_step = STEP
    display(1)
    state(1, "executed")
    state(1, "canceling_for_dynamic_obstacle")
    callbacks.on_state_validity(node, NS(result=lambda: pytest.fail("unrelated callback")), 99, old)
    assert (
        node.execution is current
        and node.active_step == STEP
        and node.latest_trajectory.digest == "2" * 64
    )
    assert node.check_busy
    state(2, "executed")
    assert node.execution is None and node.active_step is None


def test_old_goal_result_cannot_complete_replacement(monkeypatch):
    from test_placement_precheck import method

    f = fixture(monkeypatch)
    f.node.dynamic_execution = None
    f.node.enable_dynamic_replanning = True
    f.node.dynamic_clock = object()
    f.node.on_execute_result = lambda *args: pytest.fail("late terminal advanced the new goal")
    f.node.publish_demo_state = lambda *args: None
    f.handle.accepted = True
    f.handle.get_result_async = lambda: f.result
    response = Future()
    response.set_result(f.handle)
    method("on_execute_goal_response", Optional=Optional)(
        f.node, response, STEP, None, "", None, lambda: None, object()
    )
    old = f.node.dynamic_execution
    replacement = object()
    f.node.dynamic_execution = replacement
    f.terminal()
    assert f.node.dynamic_execution is replacement and not old.current()


@pytest.mark.parametrize("backend", ["arm", "gripper"])
def test_controller_abort_cannot_fall_through_to_contact_acceptance(backend):
    from test_placement_precheck import method

    failures = []
    node = NS(
        active=True,
        enable_dynamic_replanning=True,
        active_execute_goal_handle=object(),
        record_step=lambda *args: None,
        finish_failed=failures.append,
    )
    done = Future()
    resume = lambda: pytest.fail("continued after an unowned abort")
    if backend == "arm":
        done.set_result(NS(status=6, result=NS(error_code=NS(val=-4))))
        method("on_execute_result", Optional=Optional, GoalStatus=NS(STATUS_SUCCEEDED=4))(
            node, done, "cartesian_approach", None, "", resume, resume, None
        )
    else:
        done.set_result(NS(status=6, result=NS(error_code=-5)))
        method(
            "on_gripper_trajectory_result",
            Optional=Optional,
            List=List,
            GoalStatus=NS(STATUS_SUCCEEDED=4),
        )(node, done, "gripper_closed", 0.022, [0.04, 0.04], None, resume)
    assert len(failures) == 1 and "status=6" in failures[0]


def test_dynamic_launch_uses_same_owned_cancel_server_and_sensor_clock():
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    demo = (root / "launch/dynamic_replanning_demo.launch.py").read_text()
    launch = (root / "launch/gazebo_pick.launch.py").read_text()
    for key in ["owned_execute_trajectory", "move_group_lifecycle_fix", "observe_home_feedback"]:
        assert f'"{key}": "true"' in demo
    assert '"grasp_height_offset": "0.115"' in demo
    assert (
        'enable_dynamic_replanning, "'
        in launch.split('name="gazebo_pick_pipeline"')[1].split('"plan_once"')[0]
    )


def test_dynamic_palm_gap_respects_the_box_and_stock_jaws():
    from panda_manipulation.stock_pinch_support import mesh_vertices, PALM_SHA, support

    palm = max(vertex[2] for vertex in mesh_vertices("hand.stl", PALM_SHA))
    assert 0.10 - 0.04 - palm < 0 and 0.115 - 0.04 - palm > 0.005
    assert abs(0.115 - 0.0584 - support()["first_contact_finger_xyz_m"][2]) < 0.04


def readiness():
    outcomes = []
    queries = []
    t = NS(now=1.0)
    node = NS(
        active=True,
        count_services=lambda _: 1,
        arm_controller_action_name="/panda_arm_controller/follow_joint_trajectory",
        gripper_action_name="/panda_hand_controller/follow_joint_trajectory",
        joint_state_wait_timeout_s=5.0,
        finish_failed=outcomes.append,
        dynamic_clock=None,
        destroy_timer=lambda tm: None,
        create_timer=lambda *a, **kw: NS(cancel=lambda: None),
    )

    def dispatch(_):
        queries.append(Future())
        return queries[-1]

    client = NS(service_is_ready=lambda: True, call_async=dispatch)
    gate = recovery.ControllerReadiness(
        node, client, dict, lambda: outcomes.append("opened"), now=lambda: t.now
    )
    arm = NS(name="panda_arm_controller", state="active")
    hand = NS(name="panda_hand_controller", state="active")
    return NS(**locals())


def test_open_waits_for_both_active_controllers_even_when_action_endpoint_exists():
    f = readiness()
    f.gate.begin()
    f.queries[0].set_result(NS(controller=[f.arm]))
    f.gate.tick()
    f.queries[1].set_result(NS(controller=[f.arm, NS(name=f.hand.name, state="inactive")]))
    assert not f.outcomes
    f.gate.tick()
    f.queries[2].set_result(NS(controller=[f.arm, f.hand]))
    f.gate.tick()
    assert f.outcomes == ["opened"] and f.gate.record["queries"] == 3


@pytest.mark.parametrize(
    "fault", ["duplicate", "ambiguous", "timeout", "late", "replacement", "inactive"]
)
def test_uncertain_controller_start_cannot_open_gripper(fault):
    f = readiness()
    f.gate.begin()
    if fault == "ambiguous":
        f.node.count_services = lambda _: 2
    if fault == "late":
        f.t.now += 2.0
    if fault == "inactive":
        f.node.active = False
    if fault == "replacement":
        f.node.dynamic_controller_readiness = {}
    if fault == "timeout":
        f.t.now += 1.1
        f.gate.tick()
    controllers = [f.arm, f.hand] + ([f.arm] if fault == "duplicate" else [])
    f.queries[0].set_result(NS(controller=controllers))
    assert f.gate.finished and "opened" not in f.outcomes


@pytest.mark.parametrize(
    "case",
    (
        "short",
        "same_yaw_left",
        "yaw_exhausted",
        "static",
        "no_replan",
        "no_base",
        "visual",
        "planning",
        "nan",
        "error",
        "negative",
    ),
)
def test_exhausted_dynamic_alignment_has_bounded_yaw_fallback(case):
    from math import isfinite
    from test_placement_precheck import fraction_failure_node, method

    node, _, calls, failures = fraction_failure_node()
    step = "cartesian_approach_recovery_alignment"
    node.enable_dynamic_replanning = case != "static"
    node.dynamic_replan_count = int(case != "no_replan")
    node.visualize_only_execution = case == "visual"
    node.execute_trajectories = case != "planning"
    node.cartesian_min_fraction = 0.98
    node.required_cartesian_fraction = method("required_cartesian_fraction").__get__(node)
    pose = dict(
        frame_id="panda_link0",
        position=dict(x=0.52, y=0.0, z=0.3),
        orientation=dict(x=1.0, y=0.0, z=0.0, w=0.0),
    )
    node.candidate.update(pre_grasp_pose=pose, grasp_pose=pose)
    node.base_candidate = None if case == "no_base" else node.candidate
    node.enable_cartesian_approach_recovery = True
    node.approach_recovery_ratios = [0.25, 0.5, 0.75, 0.9]
    node.approach_recovery_attempt_count = 3 if case == "same_yaw_left" else 4
    node.equivalent_grasp_recovery_yaw_offsets_deg = [90.0, -90.0, 180.0]
    node.equivalent_grasp_attempt_count = 3 if case == "yaw_exhausted" else 0
    for name in (
        "has_approach_recovery_candidate",
        "has_equivalent_grasp_orientation",
        "should_try_equivalent_grasp_orientation",
        "should_try_approach_recovery",
    ):
        setattr(node, name, method(name).__get__(node))
    node.plan_approach_recovery = lambda: calls.append("intermediate")
    from panda_manipulation import pick_plan_pipeline as pipeline

    node.plan_equivalent_grasp_orientation = method(
        "plan_equivalent_grasp_orientation",
        translated_pose_dict=pipeline.translated_pose_dict,
        equivalent_grasp_candidate=pipeline.equivalent_grasp_candidate,
    ).__get__(node)
    node.pre_grasp_alignment_staging_height = 0.2
    node.recovery_planner_id = "RRTConnectkConfigDefault"
    node.recovery_orientation_tolerance = 0.04
    node.cartesian_timing_retry_counts = {}
    node.contact_prefix_attempt_counts = {}
    node.measured_robot_state = lambda: "measured"
    node.publish_active_candidate = lambda: None
    node.after_equivalent_grasp_staging = lambda: None
    node.plan_ompl_step = lambda name, key, *a, **kw: calls.append(
        (name, node.candidate[key]["position"]["z"], node.current_start_state)
    )
    callback = method("on_cartesian_result", isfinite=isfinite)
    response = NS(
        fraction={"nan": float("nan"), "negative": -0.1}.get(case, 0.125),
        error_code=NS(val=-1 if case == "error" else 1),
    )
    future = NS(result=lambda: response)

    def forbidden():
        pytest.fail("short path advanced the task")

    if case == "short":
        callback(node, future, step, "goal", forbidden)
        assert calls.pop() == ("retry", None)
    node.cartesian_retry_used[step] = True
    callback(node, future, step, "goal", forbidden)
    if case == "short":
        assert not failures
        assert calls == [("ompl_to_equivalent_grasp_staging", 0.5, "measured")]
        assert node.active_grasp_yaw_offset_deg == 90.0
        assert node.equivalent_grasp_attempt_count == 1
        assert node.approach_recovery_attempt_count == 0
        assert "equivalent_grasp_staging_pose" not in node.base_candidate
    elif case == "same_yaw_left":
        assert calls == ["intermediate"] and not failures
    else:
        assert not calls and len(failures) == 1


@pytest.mark.parametrize("speed", [-0.18, 0.1, 0.18, 0.0, 0.01])
def test_lateral_prediction_covers_observed_occlusion_without_shrinking_any_axis(speed):
    from panda_manipulation.depth_obstacle_tracker import predicted_swept_box

    # Matrix 01 measured x=0.403885 for a 0.37 m box center.
    args = ((0.403885, -0.066478, 0.15), (0.0, speed, 0.0), (0.12, 0.12, 0.3), 0.65, 0.06)
    before = predicted_swept_box(*args)
    after = predicted_swept_box(*args, moving_lateral_padding_m=0.04)
    assert before[0] == after[0] and before[2] == after[2] and before[1][1:] == after[1][1:]
    if abs(speed) < 0.03:
        assert after == before
    else:
        assert after[1][0] == pytest.approx(0.20)
        assert after[0][0] - after[1][0] / 2 <= 0.37 - 0.06
        assert after[0][0] + after[1][0] / 2 >= 0.37 + 0.06


@pytest.mark.parametrize("method_name", ["plan_ompl_step", "retry_ompl_step"])
def test_expiring_simulator_refuses_before_ompl_dispatch(method_name):
    from test_placement_precheck import method

    steps, failures = [], []
    node = NS(
        candidate={"goal": {}},
        planner_ids=["RRTConnectkConfigDefault"],
        current_start_state=object(),
        to_pose_stamped=lambda target: object(),
        make_motion_plan_request=lambda *a, **kw: NS(allowed_planning_time=8.0),
        make_ompl_planning_options=lambda: NS(),
        enable_dynamic_replanning=True,
        record_step=lambda *a: steps.append(a),
        finish_failed=failures.append,
        move_client=NS(send_goal_async=lambda *a: pytest.fail("late dispatch")),
    )
    callback = method(
        method_name,
        MoveGroup=NS(Goal=NS),
        Optional=Optional,
        os=NS(environ={"PANDA_DYNAMIC_DEADLINE": "240.0"}),
        time=NS(monotonic=lambda: 238.092),
    )
    extra = (True, 0) if method_name == "retry_ompl_step" else ()
    callback(node, "ompl_to_approach_recovery", "goal", None, *extra)
    assert steps == [("dynamic_plan_budget_refused", False, failures[0])]
    assert "remaining=1.908s" in failures[0]
