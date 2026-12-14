"""Single-use dynamic recovery for a simulator ExecuteTrajectory goal."""

from __future__ import annotations

from copy import deepcopy
from math import isfinite
from time import monotonic

from .arm_stop_clock import ClockAlignedStop, joints, stamp_ns
from .arm_stop_feedback import STOP_SPEC, measured_arm_motion, stop_errors
from .hand_cancellation import CancellationObservation, cancellation_errors, uuid_values
from .home_feedback import JOINT_NAMES
from .shared_arm_timing import trajectory_digest

POLICY = "dynamic_owned_stop_v1"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def identity(handle, trajectory):
    goal = uuid_values(handle.goal_id)
    require(any(goal), "missing accepted goal UUID")
    return dict(goal_uuid=goal, trajectory_sha256=trajectory_digest(trajectory))


def valid_identity(value):
    if not isinstance(value, dict) or set(value) != {"goal_uuid", "trajectory_sha256"}:
        return False
    uuid = value["goal_uuid"]
    digest = value["trajectory_sha256"]
    return (
        type(uuid) is list
        and len(uuid) == 16
        and any(uuid)
        and all(type(b) is int and 0 <= b <= 255 for b in uuid)
        and type(digest) is str
        and len(digest) == 64
        and all(c in "0123456789abcdef" for c in digest)
    )


def verify_cancel(record, binding, step):
    require(valid_identity(binding), "invalid execution identity")
    require(
        isinstance(record, dict)
        and record.get("stage") == step
        and record.get("goal_uuid") == binding["goal_uuid"],
        "foreign or missing cancellation",
    )
    errors = cancellation_errors(record, policy=POLICY)
    require(
        not errors
        and record.get("verified") is True
        and record.get("errors") == []
        and type(record.get("terminal_error_code")) is int
        and type(record["ack_goal_uuids"][0]) is list
        and all(type(v) is int for v in record["ack_goal_uuids"][0])
        and record.get("transport_errors") == []
        and record.get("terminal_error_code") == -7,
        "incomplete cancellation: " + ", ".join(errors or ["expected a preempted MoveIt result"]),
    )


def admit_dynamic_plan(node, step_name, budget_s, deadline, now):
    """Leave time for a pending MoveGroup response and terminal publication."""
    if deadline is None:
        return True
    try:
        end = float(deadline)
        remaining = end - now
        valid = isfinite(remaining) and isfinite(budget_s) and budget_s > 0
    except (TypeError, ValueError, OverflowError):
        valid = False
    if valid and remaining >= budget_s + 2.0:
        return True
    reason = (
        f"{step_name}: remaining={remaining:.3f}s, planning={budget_s:.3f}s, terminal=2.000s"
        if valid
        else f"{step_name}: invalid planning deadline"
    )
    node.record_step("dynamic_plan_budget_refused", False, reason)
    node.finish_failed(reason)
    return False


def tracked_contact(pairs):
    """An invalid state alone does not identify the tracked obstacle."""
    return (
        type(pairs) is list
        and bool(pairs)
        and all(
            type(pair) is list
            and len(pair) == 2
            and all(type(name) is str and name for name in pair)
            and sorted(pair)[0] == "dynamic_obstacle_depth"
            and sorted(pair)[1].startswith("panda_")
            for pair in pairs
        )
    )


def verify_event(event):
    """Regrade before invoking a new planner and again when reading the log."""
    binding = event["execution"]
    verify_cancel(event["cancellation"], binding, event["step"])
    require(
        event["policy"] == POLICY
        and event["cancel_accepted"] is True
        and event["event"] == "trajectory_invalidated",
        "missing invalidation",
    )
    if "collision_contacts" in event:
        require(tracked_contact(event["collision_contacts"]), "unattributed invalid state")
    observed = event["stop_feedback"]
    require(
        observed["cancellation_goal_uuid"] == binding["goal_uuid"]
        and "clock_alignment" in observed
        and observed["probe_errors"] == [],
        "unbound stop samples",
    )
    errors = stop_errors(observed)
    require(not errors, ", ".join(errors))
    trigger = event["trigger"]
    positions = trigger["positions"]
    initial = observed["command_start_positions"]
    require(
        trigger["start_positions"] == initial
        and len(positions) == len(trigger["velocities"]) == 9
        and all(type(x) in (float, int) and isfinite(x) for x in positions + trigger["velocities"])
        and trigger["displacement_rad"] == [abs(positions[i] - initial[i]) for i in range(7)]
        and max(trigger["displacement_rad"]) >= 0.01
        and all(
            type(trigger[k]) in (float, int) and 0 <= trigger[k] <= 0.5
            for k in ("header_age_s", "receipt_age_s")
        ),
        "missing measured motion before cancellation",
    )
    start = event["replan_start"]
    tail = observed["samples"][-1]
    require(
        start["names"] == JOINT_NAMES
        and start["positions"] == tail["positions"]
        and start["stamp_ns"] == tail["stamp_ns"],
        "replan seed differs from measured stop",
    )
    request, ack, terminal, replan = (
        event[k]
        for k in (
            "received_time_ns",
            "cancel_response_time_ns",
            "cancel_terminal_time_ns",
            "replan_started_time_ns",
        )
    )
    require(
        all(type(v) is int and v > 0 for v in (request, ack, terminal, replan))
        and type(trigger["stamp_ns"]) is int
        and 0 < trigger["stamp_ns"] <= request
        and request - trigger["stamp_ns"] <= 500_000_000
        and request <= ack <= replan
        and request <= terminal <= replan
        and max(terminal, ack) < observed["samples"][0]["stamp_ns"] <= tail["stamp_ns"]
        and 0 <= replan - tail["stamp_ns"] <= 500_000_000,
        "unverified stop chronology",
    )
    require(
        event["cancel_ack_latency_s"] == (ack - request) / 1e9
        and event["replan_trigger_latency_s"] == (replan - request) / 1e9,
        "inconsistent callback clocks",
    )
    check_boundary(observed, max(terminal, ack))
    return start


class PostCancelStop(ClockAlignedStop):
    """The first selected joint state must postdate both cancellation callbacks."""

    def __init__(self):
        super().__init__()
        self.anchor_ns = None
        self.excluded = []

    def on_joint(self, message, now):
        if self.started_at is not None and not self.samples and self.anchor_ns is not None:
            try:
                ns = stamp_ns(message.header.stamp)
                if ns <= self.anchor_ns:
                    positions, velocities = joints(message)
                    elapsed = now - self.started_at
                    if (
                        ns <= 0
                        or self.anchor_ns - ns > 500_000_000
                        or not 0 <= elapsed <= 0.5
                        or len(self.excluded) >= 32
                    ):
                        raise ValueError("stale feedback at cancellation boundary")
                    self.excluded.append(
                        dict(
                            stamp_ns=ns,
                            elapsed_s=elapsed,
                            positions=positions,
                            velocities=velocities,
                        )
                    )
                    return
            except (AttributeError, TypeError, ValueError) as exc:
                self._fail(str(exc))
                return
        super().on_joint(message, now)

    def fields(self, now):
        return dict(super().fields(now), pre_boundary=deepcopy(self.excluded))


def check_boundary(observed, anchor):
    records = observed.get("pre_boundary", [])
    require(type(records) is list and len(records) <= 32, "invalid boundary observations")
    previous = -1.0
    for sample in records:
        at = sample["elapsed_s"]
        stamp = sample["stamp_ns"]
        require(
            type(stamp) is int
            and stamp > 0
            and 0 <= anchor - stamp <= 500_000_000
            and type(at) in (int, float)
            and 0 <= at <= 0.5
            and previous <= at < observed["samples"][0]["elapsed_s"]
            and len(sample["positions"]) == len(sample["velocities"]) == 9
            and all(
                type(v) in (int, float) and isfinite(v)
                for v in sample["positions"] + sample["velocities"]
            ),
            "invalid cancellation boundary sample",
        )
        previous = at


class OwnedCancel(CancellationObservation):
    def __init__(self, execution):
        self.execution = execution
        super().__init__(
            execution.node,
            execution.handle,
            execution.future,
            execution.step,
            "sensed obstacle",
            execution.cancel_complete,
            execution.clock,
            now=execution.now,
            policy=POLICY,
            error_code_reader=lambda result: result.error_code.val,
        )

    def on_ack(self, future):
        if not self.finished and self.ack_at is None:
            self.execution.event["cancel_response_time_ns"] = self.execution.ros_ns()
        super().on_ack(future)

    def on_terminal(self, future):
        if not self.finished and self.terminal_at is None:
            self.execution.event["cancel_terminal_time_ns"] = self.execution.ros_ns()
        super().on_terminal(future)


class DynamicExecution:
    def __init__(self, node, handle, future, step, trajectory, callback, clock, now=monotonic):
        self.node, self.handle, self.future = node, handle, future
        self.step, self.callback, self.clock, self.now = step, callback, clock, now
        self.binding = identity(handle, trajectory)
        self.stop = PostCancelStop()
        self.event = self.timer = self.observer = None
        self.closed = False
        self.issue = None
        try:
            self.start, _ = joints(node.latest_joint_state)
            require(
                0 <= self.ros_ns() - stamp_ns(node.latest_joint_state.header.stamp) <= 500_000_000
                and 0 <= now() - node.latest_joint_state_received_monotonic_s <= 0.5,
                "stale start state",
            )
        except (ValueError, TypeError, AttributeError) as exc:
            self.issue = "invalid initial joint evidence: " + str(exc)
            self.start = None

    def ros_ns(self):
        return self.node.get_clock().now().nanoseconds

    def current(self):
        return not self.closed and self.node.active and self.node.dynamic_execution is self

    def request(self, payload):
        if (
            not self.current()
            or self.event is not None
            or not isinstance(payload, dict)
            or payload.get("event") != "trajectory_invalidated"
            or payload.get("step") != self.step
            or not valid_identity(payload.get("execution"))
            or payload["execution"] != self.binding
        ):
            return False
        # Even failed motion evidence must cancel. It can never authorize a new plan.
        self.event = deepcopy(
            {
                k: payload[k]
                for k in (
                    "step",
                    "execution",
                    "event",
                    "trajectory_index",
                    "obstacle",
                    "check_latency_s",
                    "collision_lead_time_s",
                    "collision_contacts",
                )
                if k in payload
            }
        )
        self.event.update(policy=POLICY, received_time_ns=self.ros_ns(), cancel_accepted=False)
        self.node.dynamic_replan_events.append(self.event)
        obstacle = payload.get("obstacle")
        if (
            type(payload.get("trajectory_index")) is not int
            or payload["trajectory_index"] < 0
            or not isinstance(obstacle, dict)
            or obstacle.get("state") != "TRACKING"
            or obstacle.get("frame_id") != "panda_link0"
            or type(obstacle.get("cluster_points")) is not int
            or obstacle["cluster_points"] <= 0
        ):
            self.issue = "invalid obstacle or trajectory observation"
        if not tracked_contact(payload.get("collision_contacts")):
            self.issue = "no exclusive tracked obstacle contact in the predicted trajectory"
        if self.start is not None:
            try:
                self.event["trigger"] = measured_arm_motion(
                    self.node.latest_joint_state,
                    self.event["received_time_ns"] * 1e-9,
                    self.now() - self.node.latest_joint_state_received_monotonic_s,
                    self.start,
                )
            except (ValueError, TypeError, AttributeError) as exc:
                self.issue = "invalid motion evidence: " + str(exc)
        self.observer = OwnedCancel(self)
        self.observer.start()
        return True

    def retire(self):
        self.closed = True
        if self.timer is not None:
            self.timer.cancel()
            self.node.destroy_timer(self.timer)
            self.timer = None
        if self.node.dynamic_execution is self:
            self.node.dynamic_execution = None

    def fail(self, reason):
        if not self.current():
            self.retire()
            return
        self.event.update(recovery_state="REFUSED", refusal=reason)
        self.retire()
        self.node.record_step(self.step + "_dynamic_replan", False, reason)
        self.node.finish_failed(self.step + ": dynamic recovery: " + reason)

    def cancel_complete(self, record):
        if not self.current():
            self.retire()
            return
        self.event["cancellation"] = deepcopy(record)
        try:
            verify_cancel(record, self.binding, self.step)
            require(
                self.node.active_execute_goal_handle is self.handle,
                "execution changed during cancellation",
            )
            self.node.active_execute_goal_handle = None
            self.node.active_execution_step = None
            ack = self.event["cancel_response_time_ns"]
            self.event.update(
                cancel_accepted=True,
                cancel_ack_latency_s=(ack - self.event["received_time_ns"]) / 1e9,
            )
            require(not self.issue, self.issue)
            require(
                self.callback is not None
                and self.node.dynamic_replan_count < self.node.maximum_dynamic_replans,
                "dynamic replan unavailable or budget exhausted",
            )
            self.event["recovery_state"] = "OBSERVING"
            self.stop.anchor_ns = max(ack, self.event["cancel_terminal_time_ns"])
            self.stop.start(self.now())
            self.timer = self.node.create_timer(0.02, self.tick, clock=self.clock)
        except (ValueError, KeyError, TypeError, AttributeError, RuntimeError) as error:
            self.fail(str(error))

    def tick(self):
        if not self.current():
            self.retire()
            return
        now = self.now()
        elapsed = now - self.stop.started_at
        ros = self.ros_ns()
        if self.node.active_execute_goal_handle is not None:
            self.fail("new command before stop verification")
            return
        if elapsed > STOP_SPEC["maximum_window_s"] or self.stop.error:
            self.fail(self.stop.error or "stationarity observation deadline")
            return
        anchor = max(self.event["cancel_terminal_time_ns"], self.event["cancel_response_time_ns"])
        if not self.stop.ready(now) or (ros - anchor) / 1e9 < self.node.dynamic_replan_settle_s:
            return
        try:
            # A joint callback can arrive a tick ahead of the ROS clock.
            # Wait within the same deadline instead of admitting a future state.
            if stamp_ns(self.node.latest_joint_state.header.stamp) > ros:
                return
            report = dict(
                STOP_SPEC,
                joint_names=JOINT_NAMES[:],
                probe_errors=[],
                cancellation_goal_uuid=self.binding["goal_uuid"],
                command_start_positions=self.start,
                **self.stop.fields(now),
            )
            self.event["stop_feedback"] = report
            require(report["samples"], "no post-cancel feedback")
            tail = report["samples"][-1]
            self.event.update(
                replan_started_time_ns=ros,
                replan_trigger_latency_s=(ros - self.event["received_time_ns"]) / 1e9,
                replan_start=dict(
                    names=JOINT_NAMES[:], positions=tail["positions"][:], stamp_ns=tail["stamp_ns"]
                ),
            )
            start = verify_event(self.event)
            state = self.node.measured_robot_state()
            require(state is not None, "no measured restart state")
            latest, vel = joints(self.node.latest_joint_state)
            require(
                0 <= now - self.node.latest_joint_state_received_monotonic_s <= 0.5
                and tail["stamp_ns"] <= stamp_ns(self.node.latest_joint_state.header.stamp) <= ros,
                "stale live state at restart",
            )
            require(
                all(
                    abs(a - b) <= (0.001 if i < 7 else 0.0001)
                    and abs(vel[i]) <= (0.02 if i < 7 else 0.002)
                    for i, (a, b) in enumerate(zip(latest, start["positions"]))
                ),
                "late motion after observed stop",
            )
            state.joint_state.name = start["names"][:]
            state.joint_state.position = start["positions"][:]
            state.joint_state.header.stamp.sec, state.joint_state.header.stamp.nanosec = divmod(
                start["stamp_ns"], 10**9
            )
            state.is_diff = True
        except (ValueError, KeyError, IndexError, TypeError, AttributeError, RuntimeError) as error:
            self.fail(str(error))
            return
        self.event["recovery_state"] = "READY"
        self.retire()
        self.node.dynamic_replan_count += 1
        self.node.current_start_state = state
        self.node.record_step(
            self.step + "_dynamic_replan", True, "owned cancellation and measured stop verified"
        )
        self.callback()


class ControllerReadiness:
    """Observe both controller states before the first dynamic-demo hand command."""

    SERVICE = "/controller_manager/list_controllers"

    def __init__(self, node, client, request, ready, now=monotonic):
        self.node, self.client, self.request = node, client, request
        self.ready, self.now = ready, now
        self.start = now()
        self.pending = self.timer = None
        self.finished = False
        self.record = dict(queries=0, controllers=[], state="WAITING")
        node.dynamic_controller_readiness = self.record

    def begin(self):
        self.timer = self.node.create_timer(0.1, self.tick, clock=self.node.dynamic_clock)
        self.tick()

    def end(self, error=None):
        if self.finished:
            return
        self.finished = True
        self.timer.cancel()
        self.node.destroy_timer(self.timer)
        self.record.update(
            elapsed_s=self.now() - self.start, state="REFUSED" if error is not None else "READY"
        )
        if not self.node.active or self.node.dynamic_controller_readiness is not self.record:
            return
        if error is not None:
            self.record["reason"] = error
            self.node.finish_failed("dynamic controller readiness: " + error)
        else:
            self.ready()

    def tick(self):
        from .gazebo_gripper_smoke_test import CONTROLLER_QUERY_TIMEOUT_S

        if self.finished:
            return
        if (
            not self.node.active
            or self.node.dynamic_controller_readiness is not self.record
            or self.now() - self.start >= self.node.joint_state_wait_timeout_s
        ):
            self.end("startup deadline or inactive task")
            return
        if self.pending is not None:
            if self.now() - self.sent >= CONTROLLER_QUERY_TIMEOUT_S:
                self.end("controller query timed out")
            return
        count = self.node.count_services(self.SERVICE)
        if count > 1:
            self.end("ambiguous controller manager")
            return
        if count != 1 or not self.client.service_is_ready():
            return
        self.sent = self.now()
        self.record["queries"] += 1
        try:
            self.pending = self.client.call_async(self.request())
            self.pending.add_done_callback(self.observe)
        except Exception as error:
            self.end(str(error))

    def observe(self, future):
        from .gazebo_gripper_smoke_test import controller_observation, controller_admission_errors

        if self.finished or self.pending is not future:
            return
        self.pending = None
        received = self.now()
        try:
            response = future.result()
            entries = list(response.controller)
            names = [x.name for x in entries]
            require(len(names) == len(set(names)), "duplicate controllers")
            require(self.node.count_services(self.SERVICE) == 1, "controller manager changed")
            require(
                received - self.start < self.node.joint_state_wait_timeout_s,
                "late controller response",
            )
            controllers = []
            for action in (self.node.arm_controller_action_name, self.node.gripper_action_name):
                name, suffix = action.strip("/").split("/")
                require(suffix == "follow_joint_trajectory", "unexpected trajectory action")
                if name not in names:
                    return
                controllers.append(controller_observation(response, name, self.sent, received))
            self.record["controllers"] = controllers
            if any(r["state"] != "active" for r in controllers):
                return
            checked = self.now()
            for row in controllers:
                errors = controller_admission_errors(row, row["controller"], checked)
                require(not errors, ", ".join(errors))
            self.record["checked_at"] = checked
        except Exception as error:
            self.end(str(error))
            return
        self.end()
