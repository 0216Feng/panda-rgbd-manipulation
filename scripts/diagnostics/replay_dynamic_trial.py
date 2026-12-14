#!/usr/bin/env python3
"""Recompute dynamic simulation evidence from a retained launch log and exit receipt."""
import argparse
import hashlib
import json
from math import dist, isclose
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
# Keep a sourced installation ahead of the offline source fallback. Otherwise
# reviewing a prior slot changes the package identity seen by the next one.
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.append(str(ROOT / "src/panda_manipulation"))
from check_ros_graph_smoke import shutdown_report
from diagnostics.check_dynamic_evidence import audit, events
from panda_manipulation.fixed_regression import controller_failure
from run_gazebo_physics_benchmark import parse_home_feedback
from panda_manipulation.home_feedback import verify_home_feedback
from panda_manipulation.gazebo_gripper_smoke_test import controller_admission_errors


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def prove_exit(text, lifecycle):
    c = lifecycle["cleanup"]
    service = c["gazebo_stop_service"]
    require(
        c["graceful_launch_exit"] is True
        and c["residual_owned_group"] is False
        and c["log_drain_completed"] is True
        and c["log_drain_errors"] == []
        and service["requested"] is True
        and service["acknowledged"] is True
        and service["clean_exit_observed"] is True
        and service["return_code"] == 0,
        "missing or unclean SDK exit",
    )
    health = shutdown_report(text, True)
    require(
        health["verified"] is True
        and lifecycle["strict_shutdown_verified"] is True
        and lifecycle["shutdown_health"] == dict(health, gazebo_stop_acknowledged=True),
        "shutdown log differs from exit consumer",
    )
    return len(health["clean_exit_nodes"])


def check_placement(data):
    initial, final = data["initial_pose"], data["final_pose"]
    require(len(initial) == len(final) == 3, "3D target poses required")
    lift = data["max_z"] - initial[2]
    error = dist(final, [0.50, 0.12, 0.76])
    require(
        isclose(lift, data["lift_delta_m"], abs_tol=1e-9, rel_tol=0)
        and isclose(error, data["place_error_m"], abs_tol=1e-9, rel_tol=0),
        "measured pose differs from declared outcome",
    )
    return dict(lift_mm=lift * 1000, placement_mm=error * 1000, tilt_deg=data["final_tilt_deg"])


def check_startup(evidence):
    require(
        evidence["state"] == "READY"
        and type(evidence["queries"]) is int
        and evidence["queries"] >= 1,
        "controller readiness missing",
    )
    states = evidence["controllers"]
    require(
        len(states) == 2
        and states[0]["query_sent_monotonic_s"] == states[1]["query_sent_monotonic_s"]
        and states[0]["query_received_monotonic_s"] == states[1]["query_received_monotonic_s"],
        "different controller snapshots",
    )
    for s, name in zip(states, ["panda_arm_controller", "panda_hand_controller"]):
        require(
            s["service_name"] == "/controller_manager/list_controllers"
            and not controller_admission_errors(s, name, evidence["checked_at"]),
            "controller not active",
        )


def replay(path, *, require_startup=False):
    raw = path.read_bytes()
    text = raw.decode("utf-8")
    receipt = json.loads(path.with_suffix(".receipt.json").read_bytes())
    row = receipt["outcome"]
    claim = row["event_replay"]
    require(hashlib.sha256(raw).hexdigest() == claim["log_sha256"], "launch bytes changed")
    checked = audit(
        raw,
        samples=claim["required_samples"],
        min_span=claim["minimum_span_m"],
        skip=claim["skipped_initial_samples"],
        require_owned=True,
    )
    require(
        checked == claim and checked["code"] == "OWNED_STOP_VERIFIED",
        "replay rejected: " + checked["code"],
    )
    lines = text.splitlines()
    terminals, alerts = events(lines)
    pipeline = terminals["pipeline"]
    require(
        not controller_failure(pipeline, text),
        "CONTROLLER_FAILURE: retained abort or tolerance violation",
    )
    startup = pipeline.get("dynamic_controller_readiness")
    if require_startup or startup and "checked_at" in startup:
        check_startup(startup)
    homes = [value for line in lines if (value := parse_home_feedback(line)) is not None]
    require(
        homes == [receipt["home"]]
        and verify_home_feedback(homes[0], pipeline)["final_state"] == "SUCCESS",
        "measured home missing or duplicated",
    )
    clean = prove_exit(text, receipt["lifecycle"])
    contacts = {}
    runtime = None
    if "sensor_runtime" in row:
        from diagnostics.obstacle_witness import selected_runtime, verify_runtime

        runtime = selected_runtime()
        contacts["sensor_sha256"] = verify_runtime(row["sensor_runtime"], runtime, text)
    if "obstacle_witness" in row:
        from diagnostics.obstacle_witness import evidence

        declared = row["obstacle_witness"]
        measured = evidence(path, declared["trial"], homes[0], runtime)
        require(
            measured == declared and measured["state"] == "CLEAR",
            "obstacle witness conflict or contact",
        )
        contacts["obstacle_witness"] = measured
    require(
        row["final_state"] == row["home_state"] == "SUCCESS" and row["clean_shutdown"] is True,
        "original outcome did not pass",
    )
    require(
        pipeline["enable_dynamic_replanning"] is True
        and pipeline["execute_trajectories"] is True
        and pipeline["visualize_only_execution"] is False
        and pipeline["ompl_execution_backend"] == "execute_trajectory"
        and pipeline["planner_id"] == row["planner_id"],
        "execution profile mismatch",
    )
    require(
        row["dynamic_replan_count"] == row["safety_events"] == len(alerts),
        "invalidation count mismatch",
    )
    cycles = []
    for event in pipeline["dynamic_replan_events"]:
        require(
            event["obstacle"]["prediction_enabled"] is row["motion_prediction_enabled"]
            and event["obstacle"]["prediction_horizon_s"] == row["prediction_horizon_s"],
            "prediction settings differ from observed detection",
        )
        if runtime is not None:
            from panda_manipulation.dynamic_recovery import tracked_contact

            require(tracked_contact(event.get("collision_contacts")), "unattributed invalid state")
        cancel = event["cancellation"]
        observation = event["stop_feedback"]
        cycles.append(
            dict(
                step=event["step"],
                cancel_ack_wall_ms=cancel["ack_elapsed_s"] * 1000,
                cancel_ack_sim_ms=event["cancel_ack_latency_s"] * 1000,
                replan_sim_ms=event["replan_trigger_latency_s"] * 1000,
                observation_wall_s=observation["elapsed_s"],
                sample_count=len(observation["samples"]),
                maximum_motion_rad=max(event["trigger"]["displacement_rad"]),
                stationary_tail_s=observation["samples"][-1]["elapsed_s"]
                - observation["samples"][-3]["elapsed_s"],
            )
        )
    require(
        [
            r["step"]
            for r in pipeline["steps"]
            if r["step"].endswith("_dynamic_replan") and r["success"] is True
        ]
        == [r["step"] + "_dynamic_replan" for r in cycles],
        "step history differs from stop reports",
    )
    if runtime is not None:
        for cycle, alert in zip(cycles, alerts, strict=True):
            cycle.update(
                collision_contacts=alert["collision_contacts"],
                collision_lead_time_s=alert["collision_lead_time_s"],
                detected_center=alert["obstacle"]["center"],
            )
    return dict(
        state="REPLAY_VERIFIED",
        log_sha256=claim["log_sha256"],
        scenario=row["scenario_name"],
        planner=row["planner_id"],
        speed_mps=row["obstacle_speed_mps"],
        delay_s=row["obstacle_trigger_delay_s"],
        cycles=cycles,
        clean_exit_nodes=clean,
        physical_credit=0,
        depth_error_mm=terminals["perception"]["mean_error_m"] * 1000,
        **check_placement(terminals["placement"]),
        **contacts,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args(argv)
    try:
        print(json.dumps(replay(args.log), sort_keys=True, allow_nan=False))
        return 0
    except (KeyError, TypeError, ValueError, OSError, IndexError, OverflowError) as error:
        print(json.dumps(dict(state="REFUSED", reason=str(error), physical_credit=0)))
        return 2


if __name__ == "__main__":
    sys.exit(main())
