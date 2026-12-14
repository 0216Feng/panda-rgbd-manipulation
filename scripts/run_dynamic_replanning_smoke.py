"""Run one isolated RGB-D online-replanning physical pick trial."""

from __future__ import annotations

import argparse
import json
import os
import selectors
import signal
import subprocess
import time
from pathlib import Path
from statistics import fmean
from typing import Any, Dict, Optional


def stop_process_group(process: subprocess.Popen[str]) -> None:
    if process.poll() is not None:
        return
    for sig, wait_s in ((signal.SIGINT, 15), (signal.SIGTERM, 5)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait_s)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue
    os.killpg(process.pid, signal.SIGKILL)
    process.wait(timeout=5)


def verify_trial(log_path, args, lifecycle, pipeline, home):
    """Require the original cancellation, feedback, measured home and owned exits."""
    from diagnostics.check_dynamic_evidence import audit
    from panda_manipulation.home_feedback import verify_home_feedback
    from panda_manipulation.fixed_regression import controller_failure

    replay = audit(
        log_path.read_bytes(),
        samples=args.perception_required_samples,
        min_span=args.perception_minimum_span_m,
        skip=args.perception_skip_initial_samples,
        require_owned=True,
    )
    if replay["state"] != "CONSISTENT":
        return False, replay, replay["code"] + ": " + replay.get("reason", "")
    if controller_failure(pipeline, log_path.read_text(encoding="utf-8")):
        return (
            False,
            replay,
            "CONTROLLER_FAILURE: an aborted motion cannot be recovered into a passing trial",
        )
    if lifecycle.get("strict_shutdown_verified") is not True:
        return False, replay, "unclean launch or simulation shutdown"
    try:
        measured = verify_home_feedback(home, pipeline)
        if measured["final_state"] != "SUCCESS":
            raise ValueError("home feedback failed")
    except (TypeError, KeyError, ValueError, AttributeError) as error:
        return False, replay, "home evidence: " + str(error)
    return True, replay, "owned cancellation, measured stop, replanning and placement verified"


def json_payload(line: str) -> Optional[Dict[str, Any]]:
    start = line.find("{")
    if start < 0:
        return None
    try:
        return json.loads(line[start:])
    except json.JSONDecodeError:
        return None


def mean_event_metric(events: list[Dict[str, Any]], key: str) -> Optional[float]:
    values = [float(event[key]) for event in events if event.get(key) is not None]
    return fmean(values) if values else None


def result_reason(
    success: bool,
    pipeline: Optional[Dict[str, Any]],
    physical: Optional[Dict[str, Any]],
    perception: Optional[Dict[str, Any]],
    safety_events: list[Dict[str, Any]],
) -> str:
    if success:
        return "online cancellation, replanning and physical pick verified"
    if pipeline is None:
        return "pick pipeline result was not received"
    if pipeline.get("final_state") != "SUCCESS":
        return str(
            pipeline.get("failure_reason") or pipeline.get("reason") or "pick pipeline failed"
        )
    if physical is None:
        return "Gazebo physical validation result was not received"
    if physical.get("final_state") != "SUCCESS":
        return str(
            physical.get("failure_reason")
            or physical.get("reason")
            or "Gazebo physical validation failed"
        )
    if perception is None:
        return "dynamic obstacle perception validation result was not received"
    if perception.get("final_state") != "SUCCESS":
        return str(
            perception.get("failure_reason")
            or perception.get("reason")
            or "dynamic obstacle perception validation failed"
        )
    if not safety_events:
        return "trajectory safety monitor did not publish a hazard event"
    return "required dynamic-replanning evidence was not observed"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout-s", type=float, default=180.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--scenario-name", default="nominal_crossing")
    parser.add_argument("--obstacle-start-y", type=float, default=-0.55)
    parser.add_argument("--obstacle-end-y", type=float, default=0.55)
    parser.add_argument("--obstacle-speed-mps", type=float, default=0.14)
    parser.add_argument("--obstacle-trigger-delay-s", type=float, default=0.2)
    parser.add_argument("--perception-required-samples", type=int, default=12)
    parser.add_argument("--perception-minimum-span-m", type=float, default=0.12)
    parser.add_argument("--perception-skip-initial-samples", type=int, default=5)
    parser.add_argument("--enable-motion-prediction", action="store_true")
    parser.add_argument("--prediction-horizon-s", type=float, default=0.65)
    parser.add_argument("--log", default="dynamic_replanning_smoke.log")
    args = parser.parse_args()
    from run_gazebo_physics_benchmark import isolated_trial_environment, parse_home_feedback
    from python_execution_lifecycle import finish_launch
    from diagnostics.obstacle_witness import prepare, evidence, selected_runtime, verify_runtime
    from panda_manipulation.sensor_runtime import SensorRuntimeObserver

    log_path = Path(args.log)
    receipt_path = log_path.with_suffix(".receipt.json")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    if log_path.exists() or receipt_path.exists():
        parser.error("use a fresh log path; earlier attempts are immutable")
    env = isolated_trial_environment(1)
    runtime = selected_runtime()
    observer = SensorRuntimeObserver(runtime)
    world, token = prepare(log_path, env, runtime)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["RCUTILS_COLORIZED_OUTPUT"] = "0"
    command = [
        "ros2",
        "launch",
        "panda_manipulation",
        "dynamic_replanning_demo.launch.py",
        f"world:={world}",
        f"gui:={'true' if args.gui else 'false'}",
        f"rviz:={'true' if args.rviz else 'false'}",
        f"planner_id:={args.planner_id}",
        f"obstacle_start_y:={args.obstacle_start_y}",
        f"obstacle_end_y:={args.obstacle_end_y}",
        f"obstacle_speed_mps:={args.obstacle_speed_mps}",
        f"obstacle_trigger_delay_s:={args.obstacle_trigger_delay_s}",
        f"perception_required_samples:={args.perception_required_samples}",
        f"perception_minimum_span_m:={args.perception_minimum_span_m}",
        f"perception_skip_initial_samples:={args.perception_skip_initial_samples}",
        f"enable_motion_prediction:={'true' if args.enable_motion_prediction else 'false'}",
        f"prediction_horizon_s:={args.prediction_horizon_s}",
    ]
    # Reserve one common timeout across all child callbacks.
    started = time.monotonic()
    env["PANDA_DYNAMIC_DEADLINE"] = str(started + args.timeout_s)
    log_file = log_path.open("x", encoding="utf-8")
    try:
        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=env,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
    except BaseException:
        log_file.close()
        raise
    home = None
    pipeline = None
    physical = None
    perception = None
    safety_events = []
    selector = selectors.DefaultSelector()
    assert process.stdout is not None
    selector.register(process.stdout, selectors.EVENT_READ)
    try:
        with log_file:
            while time.monotonic() - started < args.timeout_s:
                observer.tick(log_path, process.pid, env, time.monotonic())
                events = selector.select(timeout=0.5)
                for key, _ in events:
                    line = key.fileobj.readline()
                    if not line:
                        continue
                    log_file.write(line)
                    log_file.flush()
                    if "Home feedback: " in line:
                        home = parse_home_feedback(line)
                    payload = json_payload(line)
                    if not isinstance(payload, dict):
                        continue
                    if "trajectory_safety_monitor" in line and payload.get("event"):
                        safety_events.append(payload)
                    elif (
                        "gazebo_pick_pipeline" in line
                        and "dynamic_replan_count" in payload
                        and payload.get("final_state") in ("SUCCESS", "FAILED")
                    ):
                        pipeline = payload
                    elif "gazebo_pick_validator" in line and "lift_delta_m" in payload:
                        physical = payload
                    elif (
                        "dynamic_obstacle_perception_validator" in line
                        and "mean_error_m" in payload
                    ):
                        perception = payload
                if all(x is not None for x in (pipeline, physical, perception, home)):
                    break
                if (
                    pipeline is not None
                    and pipeline.get("final_state") == "FAILED"
                    and physical is not None
                ):
                    break
                if process.poll() is not None:
                    break
    finally:
        selector.close()
        if args.gui:
            stop_process_group(process)
            lifecycle = dict(strict_shutdown_verified=False, reason="GUI run has no SDK exit proof")
        else:
            lifecycle = finish_launch(process, env, log_path)
    elapsed_s = time.monotonic() - started
    success, audit, decision = verify_trial(log_path, args, lifecycle, pipeline, home)
    sensor = observer.report()
    try:
        verify_runtime(sensor, runtime, log_path.read_text(encoding="utf8"))
    except (KeyError, TypeError, ValueError) as error:
        if success:
            decision = str(error)
        success = False
    try:
        contacts = evidence(log_path, token, home, runtime)
        if contacts["state"] != "CLEAR":
            if success:
                decision = "obstacle witness: " + contacts["state"]
            success = False
    except (OSError, KeyError, IndexError, TypeError, ValueError) as error:
        contacts = dict(state="INVALID", trial=token, reason=str(error))
        if success:
            decision = str(error)
        success = False
    dynamic_events = list((pipeline or {}).get("dynamic_replan_events", []))
    output = {
        "final_state": "SUCCESS" if success else "FAILED",
        "planner_id": args.planner_id,
        "scenario_name": args.scenario_name,
        "obstacle_start_y": args.obstacle_start_y,
        "obstacle_end_y": args.obstacle_end_y,
        "obstacle_speed_mps": args.obstacle_speed_mps,
        "obstacle_trigger_delay_s": args.obstacle_trigger_delay_s,
        "motion_prediction_enabled": args.enable_motion_prediction,
        "prediction_horizon_s": args.prediction_horizon_s,
        "perception_required_samples": args.perception_required_samples,
        "perception_skip_initial_samples": args.perception_skip_initial_samples,
        "elapsed_s": elapsed_s,
        "dynamic_replan_count": (pipeline or {}).get("dynamic_replan_count", 0),
        "safety_events": len(safety_events),
        "pipeline_state": (pipeline or {}).get("final_state"),
        "physical_state": (physical or {}).get("final_state"),
        "perception_state": (perception or {}).get("final_state"),
        "perception_mean_error_m": (perception or {}).get("mean_error_m"),
        "perception_max_error_m": (perception or {}).get("max_error_m"),
        "safety_check_latency_s": mean_event_metric(safety_events, "check_latency_s"),
        "collision_lead_time_s": mean_event_metric(
            safety_events,
            "collision_lead_time_s",
        ),
        "cancel_ack_latency_s": mean_event_metric(dynamic_events, "cancel_ack_latency_s"),
        "cancel_ack_wall_s": mean_event_metric(
            [e["cancellation"] for e in dynamic_events if isinstance(e.get("cancellation"), dict)],
            "ack_elapsed_s",
        ),
        "replan_trigger_latency_s": mean_event_metric(
            dynamic_events,
            "replan_trigger_latency_s",
        ),
        "ompl_planning_time_s": (pipeline or {}).get("ompl_planning_time_s"),
        "ompl_joint_path_length_rad": (pipeline or {}).get("ompl_joint_path_length_rad"),
        "lift_delta_m": (physical or {}).get("lift_delta_m"),
        "place_error_m": (physical or {}).get("place_error_m"),
        "reason": decision,
        "event_replay": audit,
        "obstacle_witness": contacts,
        "sensor_runtime": sensor,
        "home_state": (home or {}).get("final_state"),
        "clean_shutdown": lifecycle["strict_shutdown_verified"],
    }
    with receipt_path.open("x", encoding="utf-8") as stream:
        json.dump(
            dict(outcome=output, lifecycle=lifecycle, home=home), stream, indent=2, allow_nan=False
        )
    print(json.dumps(output, indent=2))
    print(f"Log: {log_path}")
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
