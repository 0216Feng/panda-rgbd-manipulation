#!/usr/bin/env python3
"""Read-only dynamic demo event audit. Never authorizes motion or release credit."""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from math import isclose, isfinite
from pathlib import Path
import re
import sys

NODES = {
    "trajectory_safety_monitor": ("hazard", "event"),
    "gazebo_pick_pipeline": ("pipeline", "dynamic_replan_count"),
    "gazebo_pick_validator": ("placement", "lift_delta_m"),
    "dynamic_obstacle_perception_validator": ("perception", "mean_error_m"),
}
LOGGER = re.compile(r"\[(" + "|".join(NODES) + r")\]:\s*(\{.*)$")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
POLICY = "dynamic_demo_event_replay_v1"


class Reject(ValueError):
    def __init__(self, stage, code, detail):
        super().__init__(detail)
        self.stage, self.code = stage, code


def need(ok, stage, code, detail):
    if not ok:
        raise Reject(stage, code, detail)


def number(value):
    return type(value) in (int, float) and isfinite(value) and value >= 0


def unique(pairs):
    result = {}
    for key, value in pairs:
        need(key not in result, "capture", "DUPLICATE_KEY", key)
        result[key] = value
    return result


def events(lines):
    terminals = {}
    hazards = []
    for line_no, line in enumerate(lines, 1):
        match = LOGGER.search(ANSI.sub("", line))
        if not match:
            continue
        kind, field = NODES[match[1]]
        try:
            payload = json.loads(
                match[2],
                object_pairs_hook=unique,
                parse_constant=lambda token: invalid_constant(token),
            )
        except Reject:
            raise
        except ValueError as error:
            raise Reject("capture", "TRUNCATED_JSON", f"line {line_no}") from error
        if field not in payload:
            continue
        if kind == "pipeline" and payload.get("final_state") == "WAITING":
            # The ROS node publishes readiness progress on its terminal topic.
            continue
        if kind == "hazard":
            hazards.append(payload)
        else:
            need(kind not in terminals, kind, "MULTIPLE_TERMINALS", f"line {line_no}")
            terminals[kind] = payload
    return terminals, hazards


def invalid_constant(token):
    raise Reject("capture", "NONFINITE", token)


def verify_chain(pipeline, hazards):
    n = pipeline.get("dynamic_replan_count")
    chain = pipeline.get("dynamic_replan_events")
    need(
        type(n) is int
        and 1 <= n <= 3
        and isinstance(chain, list)
        and len(chain) == len(hazards) == n,
        "replan",
        "EVENT_COUNT",
        "one invalidation per replan required",
    )
    end = -1
    for i, (sent, event) in enumerate(zip(hazards, chain)):
        slot = f"event {i+1}"
        need(
            isinstance(event, dict)
            and isinstance(sent, dict)
            and sent.get("event") == "trajectory_invalidated"
            and isinstance(sent.get("step"), str)
            and sent["step"].startswith("ompl_")
            and type(sent.get("trajectory_index")) is int
            and sent["trajectory_index"] >= 0
            and all(number(sent.get(k)) for k in ("check_latency_s", "collision_lead_time_s")),
            "monitor",
            "INVALID_HAZARD",
            slot,
        )
        obstacle = sent.get("obstacle")
        need(
            isinstance(obstacle, dict)
            and obstacle.get("state") == "TRACKING"
            and obstacle.get("frame_id") == "panda_link0"
            and type(obstacle.get("cluster_points")) is int
            and obstacle["cluster_points"] > 0
            and isinstance(obstacle.get("center"), list)
            and len(obstacle["center"]) == 3
            and all(type(x) in (float, int) and isfinite(x) for x in obstacle["center"]),
            "perception",
            "TRACK_MISSING",
            slot,
        )
        need(
            all(
                k in event and json.dumps(event[k], sort_keys=True) == json.dumps(v, sort_keys=True)
                for k, v in sent.items()
            ),
            "monitor",
            "UNMATCHED_HAZARD",
            slot,
        )
        need(event.get("cancel_accepted") is True, "cancel", "CANCEL_UNCONFIRMED", slot)
        received, ack, start = (
            event.get(k)
            for k in ("received_time_ns", "cancel_response_time_ns", "replan_started_time_ns")
        )
        need(
            all(type(t) is int and t > 0 for t in (received, ack, start))
            and end < received <= ack <= start,
            "cancel",
            "INVALID_CHRONOLOGY",
            slot,
        )
        for name, stamp in [("cancel_ack_latency_s", ack), ("replan_trigger_latency_s", start)]:
            latency = event.get(name)
            need(
                number(latency)
                and isclose(latency, (stamp - received) / 1e9, abs_tol=1e-9, rel_tol=0),
                "replan",
                "TIMING_MISMATCH",
                slot + " " + name,
            )
        end = start


def verify(terminals, hazards, *, samples, min_span, skip):
    need(
        type(samples) is int
        and samples > 0
        and number(min_span)
        and min_span > 0
        and type(skip) is int
        and skip >= 0,
        "inputs",
        "INVALID_WINDOW",
        "invalid tracking window",
    )
    for stage in ("pipeline", "placement", "perception"):
        value = terminals.get(stage)
        need(isinstance(value, dict), stage, "MISSING_TERMINAL", stage)
        need(
            value.get("final_state") == "SUCCESS",
            stage,
            "FAILED_TERMINAL",
            str(value.get("failure_reason") or value.get("reason") or stage),
        )
    p = terminals["perception"]
    mean, peak, span = (p.get(k) for k in ("mean_error_m", "max_error_m", "tracking_span_m"))
    need(
        type(p.get("samples")) is int
        and p["samples"] >= samples
        and type(p.get("skipped_initial_samples")) is int
        and p["skipped_initial_samples"] == skip
        and all(number(x) for x in (mean, peak, span))
        and mean <= peak <= 0.06
        and mean <= 0.03
        and span >= min_span,
        "perception",
        "INVALID_TRACKING_WINDOW",
        "sample count, span or error bound",
    )
    t = terminals["placement"]
    lift, error, tilt = (t.get(k) for k in ("lift_delta_m", "place_error_m", "final_tilt_deg"))
    need(
        t.get("pipeline_state") == "SUCCESS"
        and all(number(x) for x in (lift, error, tilt))
        and lift >= 0.05
        and error <= 0.08
        and tilt <= 20,
        "placement",
        "INVALID_MEASUREMENTS",
        "lift, placement or tilt outside demo limits",
    )
    verify_chain(terminals["pipeline"], hazards)


def verify_owned(pipeline):
    from panda_manipulation.dynamic_recovery import verify_event

    observed = set()
    for row in pipeline["dynamic_replan_events"]:
        try:
            need(
                row.get("recovery_state") == "READY",
                "stop",
                "INCOMPLETE_STOP",
                "recovery was not admitted",
            )
            verify_event(row)
            goal = tuple(row["execution"]["goal_uuid"])
            need(goal not in observed, "stop", "REUSED_GOAL", "repeated cancel goal")
            observed.add(goal)
        except Reject:
            raise
        except (KeyError, TypeError, ValueError, IndexError, AttributeError) as error:
            raise Reject("stop", "INVALID_STOP", str(error)) from error
    return len(observed)


def audit(data, *, samples, min_span, skip, require_owned=False):
    result = dict(
        policy=POLICY,
        log_sha256=sha256(data).hexdigest(),
        required_samples=samples,
        minimum_span_m=min_span,
        skipped_initial_samples=skip,
        physical_credit=0,
        motion_commands=0,
        standstill_independently_verified=False,
    )
    try:
        terminals, hazards = events(data.decode("utf-8").splitlines())
        result.update(
            terminal_states={k: v.get("final_state") for k, v in terminals.items()},
            invalidations=len(hazards),
        )
        verify(terminals, hazards, samples=samples, min_span=min_span, skip=skip)
        if require_owned or any(
            "policy" in row or "cancellation" in row
            for row in terminals["pipeline"]["dynamic_replan_events"]
        ):
            count = verify_owned(terminals["pipeline"])
            return dict(
                result,
                state="CONSISTENT",
                stage="replay",
                code="OWNED_STOP_VERIFIED",
                verified_goal_count=count,
                stop_feedback_replayed=True,
            )
        return dict(result, state="CONSISTENT", stage="replay", code="EVENT_CHAIN_ONLY")
    except Reject as problem:
        return dict(
            result, state="REFUSED", stage=problem.stage, code=problem.code, reason=str(problem)
        )
    except (UnicodeError, OverflowError, RecursionError):
        return dict(result, state="REFUSED", stage="capture", code="INVALID_ENCODING_OR_RANGE")


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("log", type=Path)
    cli.add_argument("--required-samples", type=int, required=True)
    cli.add_argument("--minimum-span-m", type=float, required=True)
    cli.add_argument("--skip", type=int, required=True)
    cli.add_argument(
        "--require-owned",
        action="store_true",
        help="require UUID, canceled terminal and measured stop for every replan",
    )
    args = cli.parse_args(argv)
    try:
        result = audit(
            args.log.read_bytes(),
            samples=args.required_samples,
            min_span=args.minimum_span_m,
            skip=args.skip,
            require_owned=args.require_owned,
        )
        print(json.dumps(result, sort_keys=True, allow_nan=False))
        return 0 if result["state"] == "CONSISTENT" else 2
    except (OSError, ValueError, ImportError) as error:
        print(
            json.dumps(
                dict(stage="input", code="INVALID_INPUT", state="REFUSED", reason=str(error))
            )
        )
        return 2


if __name__ == "__main__":
    sys.exit(main())
