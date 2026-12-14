#!/usr/bin/env python3
"""Run source-bound grasp-candidate planning benchmarks without execution."""

from __future__ import annotations

import argparse
import csv
import hashlib
import html
import json
import math
import random
import selectors
import shutil
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from statistics import mean, pstdev
from typing import Any, Dict, Optional


REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_ROOT = Path(__file__).resolve().parent
PACKAGE_ROOT = REPO_ROOT / "src" / "panda_manipulation"
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SCRIPT_ROOT))

from panda_manipulation.grasp_ablation import (  # noqa: E402
    candidate_sets_from_payloads,
    run_score_ablation,
    write_ablation_csv,
    write_ablation_markdown,
    write_ablation_svg,
)
from panda_manipulation.physics_benchmark import (  # noqa: E402
    CHALLENGE_SCENARIOS,
    ChallengeScenario,
    wilson_interval,
    write_trial_world,
)
from run_gazebo_physics_benchmark import (  # noqa: E402
    DEFAULT_WORLD_PATH,
    PLANNER_SUITE,
    benchmark_source_manifest,
    isolated_trial_environment,
    parse_pipeline_status,
    parse_pipeline_activity,
    trial_timeout_reason,
    stop_gazebo_world,
    stop_process_group,
)


TRIAL_FIELDS = (
    "trial",
    "planning_pipeline_id",
    "planner_id",
    "scenario_index",
    "scenario_name",
    "scenario_family",
    "target_x",
    "target_y",
    "final_state",
    "prevalidation_outcome",
    "failure_reason",
    "elapsed_s",
    "candidate_count",
    "feasible_candidate_count",
    "selected_yaw_offset_deg",
    "selected_score",
    "selected_planning_time_s",
    "selected_joint_path_length_rad",
    "selected_max_joint_step_rad",
    "selected_joint_path_tortuosity",
    "selected_minimum_obstacle_clearance_m",
    "selected_joint_limit_margin",
    "selected_translational_isotropy",
    "physical_execution_verified",
    "source_sha256",
)

PLANNING_PIPELINES = (
    "ompl",
    "pilz_industrial_motion_planner",
    "stomp",
)
DEFAULT_PLANNER_BY_PIPELINE = {
    "ompl": PLANNER_SUITE[0],
    "pilz_industrial_motion_planner": "PTP",
    "stomp": "STOMP",
}
PLANNING_FAMILY_SUITE = tuple(DEFAULT_PLANNER_BY_PIPELINE.items())
CLEARANCE_UNBOUNDED_THRESHOLD_M = 1.0e6


def source_manifest() -> Dict[str, object]:
    """Extend the physical benchmark fingerprint with this runner."""
    manifest = benchmark_source_manifest()
    files = dict(manifest["files"])
    runner = Path(__file__).resolve()
    relative = runner.relative_to(REPO_ROOT).as_posix()
    files[relative] = hashlib.sha256(runner.read_bytes()).hexdigest()
    combined = hashlib.sha256()
    for path, digest in sorted(files.items()):
        combined.update(path.encode("utf-8") + b"\0" + digest.encode("ascii") + b"\n")
    return {"schema_version": 1, "sha256": combined.hexdigest(), "files": files}


def scenarios_from_args(args: argparse.Namespace) -> list[ChallengeScenario]:
    rng = random.Random(args.seed)
    if args.challenge_obstacles:
        pool = (
            [item for item in CHALLENGE_SCENARIOS if item.name == args.challenge_scenario]
            if args.challenge_scenario
            else CHALLENGE_SCENARIOS
        )
        scenarios = []
        for index in range(args.trials):
            base = pool[index % len(pool)]
            if args.challenge_jitter_m <= 0.0:
                scenarios.append(base)
                continue
            dx = rng.uniform(-args.challenge_jitter_m, args.challenge_jitter_m)
            dy = rng.uniform(-args.challenge_jitter_m, args.challenge_jitter_m)
            obstacle_x, obstacle_y, obstacle_z = base.obstacle_pose_xyz
            scenarios.append(
                ChallengeScenario(
                    f"{base.name}_jitter_{index + 1:03d}",
                    base.target_x + dx,
                    base.target_y + dy,
                    (obstacle_x + dx, obstacle_y + dy, obstacle_z),
                    base.obstacle_size_xyz,
                )
            )
        return scenarios
    return [
        ChallengeScenario(
            f"{'random' if args.randomize_target else 'baseline'}_{index + 1:03d}",
            rng.uniform(args.target_x_min, args.target_x_max)
            if args.randomize_target
            else 0.52,
            rng.uniform(args.target_y_min, args.target_y_max)
            if args.randomize_target
            else 0.0,
            (0.42, 0.30, 0.09),
            (0.12, 0.12, 0.18),
        )
        for index in range(args.trials)
    ]


def build_launch_command(
    scenario: ChallengeScenario,
    planning_pipeline_id: str,
    planner_id: str,
    world_path: Path,
    challenge_obstacles: bool,
    rotate_equivalent_approach: bool = False,
    grasp_pitch_offset_deg: float = 0.0,
    full_pipeline_plan_only: bool = False,
    force_grasp_yaw_deg: Optional[float] = None,
    grasp_samples_per_yaw: int = 3,
    pre_place_candidate_attempts: int = 8,
    direct_place_candidate_attempts: int = 8,
    validate_virtual_gripper: bool = False,
    initial_finger_position: float = 0.04,
    gripper_open_position: float = 0.04,
    scene_profile: str = "simplified",
    grasp_height_offset: Optional[float] = None,
    min_obstacle_clearance_m: float = 0.0,
) -> list[str]:
    """Build one planning-only launch command for inspection and testing."""
    if not math.isfinite(min_obstacle_clearance_m) or min_obstacle_clearance_m < 0.0:
        raise ValueError("minimum obstacle clearance must be finite and nonnegative")
    command = [
        "ros2",
        "launch",
        "panda_manipulation",
        "gazebo_pick.launch.py",
        "gui:=false",
        "rviz:=false",
        "run_pick_validator:=false",
        "enable_grasp_candidate_prevalidation:=true",
        "stop_after_grasp_candidate_prevalidation:="
        f"{'false' if full_pipeline_plan_only else 'true'}",
        f"planning_pipeline_id:={planning_pipeline_id}",
        f"planner_ids_csv:={planner_id}",
        f"target_x:={scenario.target_x:.6f}",
        f"target_y:={scenario.target_y:.6f}",
        f"world:={world_path.resolve()}",
        f"scene_profile:={scene_profile}",
        "rotate_equivalent_grasp_approach:="
        f"{'true' if rotate_equivalent_approach else 'false'}",
        f"grasp_pitch_offset_deg:={grasp_pitch_offset_deg:.6f}",
        f"grasp_candidate_min_obstacle_clearance_m:={min_obstacle_clearance_m:.17g}",
    ]
    if grasp_height_offset is not None:
        if not math.isfinite(grasp_height_offset) or grasp_height_offset <= 0:
            raise ValueError("grasp height offset must be finite and positive")
        command.append(f"grasp_height_offset:={grasp_height_offset:.6f}")
    if full_pipeline_plan_only:
        command.extend(
            [
                "execute_trajectories:=false",
                "visualize_only_execution:=true",
                "execute_gripper:=false",
                "use_fixed_home_start:=true",
                "enable_tactile_grasp_supervision:=false",
                "enable_physical_grasp_verification:=false",
                "use_ompl_for_place:=true",
                "use_cartesian_pre_place_transfer:=false",
                "diagnose_rejected_descent:=true",
                "grasp_candidate_prevalidation_samples_per_yaw:="
                f"{grasp_samples_per_yaw}",
                f"pre_place_candidate_attempts:={pre_place_candidate_attempts}",
                f"direct_place_candidate_attempts:={direct_place_candidate_attempts}",
            ]
        )
    if validate_virtual_gripper:
        if not full_pipeline_plan_only:
            raise ValueError("virtual gripper validation requires full-pipeline plan-only mode")
        command.extend([
            "validate_plan_only_gripper:=true",
            f"plan_only_initial_finger_position:={initial_finger_position}",
            f"gripper_open_position:={gripper_open_position}",
        ])
    if force_grasp_yaw_deg is not None:
        command.extend(
            [
                "force_grasp_yaw_offset:=true",
                f"forced_grasp_yaw_offset_deg:={force_grasp_yaw_deg:.6f}",
            ]
        )
    if abs(grasp_pitch_offset_deg) > 1e-9:
        command.extend(
            [
                "enable_place_endpoint_precheck:=true",
                "enable_loaded_path_precheck:=true",
            ]
        )
    if challenge_obstacles:
        x, y, z = scenario.obstacle_pose_xyz
        sx, sy, sz = scenario.obstacle_size_xyz
        command.extend(
            [
                f"obstacle_x:={x:.6f}",
                f"obstacle_y:={y:.6f}",
                f"obstacle_z:={z:.6f}",
                f"obstacle_size_x:={sx:.6f}",
                f"obstacle_size_y:={sy:.6f}",
                f"obstacle_size_z:={sz:.6f}",
                f"static_environment_world:={world_path.resolve()}",
                "pre_grasp_orientation_tolerance:=0.10",
            ]
        )
        if full_pipeline_plan_only:
            command.extend(
                [
                    "diagnose_direct_path:=true",
                    "require_direct_path_blocked:=false",
                    "place_x:=0.50",
                    # The base world's parked auxiliary obstacle occupies the
                    # negative-Y placement corner. Keep the full-plan goal on
                    # the opposite side so this benchmark isolates routing
                    # around the configured challenge obstacle.
                    "place_y:=0.30",
                ]
            )
    return command


def pipeline_process_death_reason(line: str, latest_exception: str) -> str | None:
    if "process has died" not in line:
        return None
    if "trajectory_clearance_server" in line:
        return "required trajectory clearance service died: " + line.strip()
    if "pick_plan_pipeline" not in line:
        return None
    return "pick pipeline process died" + (
        f": {latest_exception}" if latest_exception else ""
    )


def enforce_strict_prevalidation_outcome(
    payload: Dict[str, object],
) -> Dict[str, object]:
    """Fail closed when a pipeline success lacks a strict-feasible candidate set."""
    if payload.get("final_state") != "SUCCESS":
        return payload
    if candidate_sets_from_payloads([payload]):
        return payload
    corrected = dict(payload)
    corrected.update(
        final_state="FAILED",
        failure_reason=(
            "pipeline reported success without a strict-feasible grasp candidate set"
        ),
    )
    return corrected


def run_trial(
    trial: int,
    scenario: ChallengeScenario,
    planning_pipeline_id: str,
    planner_id: str,
    world_path: Path,
    log_dir: Path,
    timeout_s: float,
    challenge_obstacles: bool,
    rotate_equivalent_approach: bool,
    grasp_pitch_offset_deg: float,
    full_pipeline_plan_only: bool,
    force_grasp_yaw_deg: Optional[float],
    grasp_samples_per_yaw: int,
    pre_place_candidate_attempts: int,
    direct_place_candidate_attempts: int,
    validate_virtual_gripper: bool = False,
    initial_finger_position: float = 0.04,
    gripper_open_position: float = 0.04,
    scene_profile: str = "simplified",
    grasp_height_offset: Optional[float] = None,
    min_obstacle_clearance_m: float = 0.0,
) -> Dict[str, object]:
    command = build_launch_command(
        scenario,
        planning_pipeline_id,
        planner_id,
        world_path,
        challenge_obstacles,
        rotate_equivalent_approach,
        grasp_pitch_offset_deg,
        full_pipeline_plan_only,
        force_grasp_yaw_deg,
        grasp_samples_per_yaw,
        pre_place_candidate_attempts,
        direct_place_candidate_attempts,
        validate_virtual_gripper,
        initial_finger_position,
        gripper_open_position,
        scene_profile,
        grasp_height_offset,
        min_obstacle_clearance_m,
    )

    stop_gazebo_world(world_path)
    started = time.monotonic()
    process = subprocess.Popen(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
        start_new_session=True,
        env=isolated_trial_environment(trial),
    )
    selector = selectors.DefaultSelector()
    assert process.stdout is not None
    selector.register(process.stdout, selectors.EVENT_READ)
    final_payload: Optional[Dict[str, Any]] = None
    latest_payload: Optional[Dict[str, Any]] = None
    latest_exception = ""
    latest_activity = None
    log_path = log_dir / f"trial_{trial:03d}.log"
    try:
        with log_path.open("w", encoding="utf-8") as stream:
            while time.monotonic() - started < timeout_s:
                for key, _ in selector.select(timeout=0.5):
                    line = key.fileobj.readline()
                    if not line:
                        continue
                    stream.write(line)
                    stream.flush()
                    stripped = line.strip()
                    activity = parse_pipeline_activity(line)
                    if activity is not None:
                        latest_activity = activity
                    if any(
                        marker in stripped
                        for marker in ("Error:", "Exception:", "TypeError:", "ValueError:")
                    ):
                        latest_exception = stripped
                    death_reason = pipeline_process_death_reason(
                        line,
                        latest_exception,
                    )
                    if death_reason is not None:
                        final_payload = {
                            "final_state": "FAILED",
                            "failure_reason": death_reason,
                            "grasp_candidate_prevalidation_results": (latest_payload or {}).get(
                                "grasp_candidate_prevalidation_results", []),
                        }
                        break
                    payload = parse_pipeline_status(line)
                    if payload is None:
                        continue
                    latest_payload = payload
                    if payload.get("final_state") in {"SUCCESS", "FAILED"}:
                        final_payload = payload
                        break
                if final_payload is not None or process.poll() is not None:
                    break
    finally:
        selector.close()
        stop_process_group(process)
        stop_gazebo_world(world_path)

    elapsed_s = time.monotonic() - started
    if final_payload is None:
        final_payload = {
            "final_state": "FAILED",
            "failure_reason": (
                trial_timeout_reason(timeout_s, latest_payload, latest_activity)
                if elapsed_s >= timeout_s
                else f"launch exited before result (code={process.returncode})"
            ),
            "grasp_candidate_prevalidation_results": [],
            "last_task_activity": latest_activity,
        }
    if not full_pipeline_plan_only:
        final_payload = enforce_strict_prevalidation_outcome(final_payload)
    if validate_virtual_gripper and final_payload.get("final_state") == "SUCCESS":
        checks = final_payload.get("virtual_gripper_checks", [])
        checked_steps = [item.get("step") for item in checks if item.get("success")]
        if (
            final_payload.get("validate_plan_only_gripper") is not True
            or checked_steps.count("gripper_open") < 2
            or "gripper_closed" not in checked_steps
            or "gripper_release" not in checked_steps
            or any(item.get("execution_performed") is not False
                   or item.get("requested_samples", 0) < 2
                   or item.get("validated_samples") != item.get("requested_samples")
                   for item in checks)
        ):
            final_payload.update(final_state="FAILED", failure_reason="virtual gripper audit is incomplete")
    final_payload.update(
        {
            "trial": trial,
            "scenario_name": scenario.name,
            "target_x": scenario.target_x,
            "target_y": scenario.target_y,
            "planning_pipeline_id_requested": planning_pipeline_id,
            "planner_id_requested": planner_id,
            "elapsed_s": elapsed_s,
            "physical_execution_verified": False,
            "validation_scope": (
                "full_pipeline_plan_only"
                if full_pipeline_plan_only
                else "strict_prevalidation"
            ),
        }
    )
    return final_payload


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def read_jsonl(path: Path) -> list[Dict[str, object]]:
    payloads = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip():
            continue
        value = json.loads(line)
        if not isinstance(value, dict):
            raise ValueError(f"results line {line_number} is not a JSON object")
        payloads.append(value)
    return payloads


def experiment_config(
    args: argparse.Namespace,
    manifest: Dict[str, object],
) -> Dict[str, object]:
    excluded = {"output_dir", "resume"}
    return {
        "schema_version": 1,
        "source_sha256": manifest["sha256"],
        "arguments": {
            key: value
            for key, value in vars(args).items()
            if key not in excluded
        },
    }


def benchmark_cases(
    planner_specs: list[tuple[str, str]],
    scenarios: list[ChallengeScenario],
) -> list[tuple[str, str, int, ChallengeScenario]]:
    return [
        (planning_pipeline_id, planner_id, scenario_index, scenario)
        for planning_pipeline_id, planner_id in planner_specs
        for scenario_index, scenario in enumerate(scenarios, start=1)
    ]


def validate_resume_payloads(
    payloads: list[Dict[str, object]],
    cases: list[tuple[str, str, int, ChallengeScenario]],
) -> None:
    if len(payloads) > len(cases):
        raise ValueError(
            f"resume results contain {len(payloads)} rows for a {len(cases)}-trial matrix"
        )
    for index, payload in enumerate(payloads):
        planning_pipeline_id, planner_id, scenario_index, scenario = cases[index]
        actual = (
            str(payload.get("planning_pipeline_id_requested", "")),
            str(payload.get("planner_id_requested", "")),
            int(payload.get("scenario_index", 0)),
            str(payload.get("scenario_name", "")),
            round(float(payload.get("target_x", float("nan"))), 12),
            round(float(payload.get("target_y", float("nan"))), 12),
        )
        expected = (
            planning_pipeline_id,
            planner_id,
            scenario_index,
            scenario.name,
            round(scenario.target_x, 12),
            round(scenario.target_y, 12),
        )
        if actual != expected:
            raise ValueError(
                f"resume results mismatch at trial {index + 1}: "
                f"expected {expected}, found {actual}"
            )


def trial_row(payload: Dict[str, object]) -> Dict[str, object]:
    """Flatten one pipeline result without implying physical execution."""
    candidates = payload.get("grasp_candidate_prevalidation_results", [])
    candidate_rows = candidates if isinstance(candidates, list) else []
    selected = payload.get("selected_grasp_candidate_metrics", {})
    selected_metrics = selected if isinstance(selected, dict) else {}
    scenario_name = str(payload.get("scenario_name", ""))
    failure_reason = str(payload.get("failure_reason") or "")
    steps = payload.get("steps", [])
    step_rows = steps if isinstance(steps, list) else []
    recovery_selected = any(
        isinstance(step, dict)
        and step.get("step") == "grasp_candidate_prevalidation_fallback_selected"
        and bool(step.get("success"))
        for step in step_rows
    )
    strict_selected = any(
        isinstance(step, dict)
        and step.get("step") == "grasp_candidate_prevalidation_selected"
        and bool(step.get("success"))
        for step in step_rows
    )
    if payload.get("final_state") == "SUCCESS" and recovery_selected:
        prevalidation_outcome = "recovery_validated"
    elif payload.get("final_state") == "SUCCESS":
        prevalidation_outcome = "strict_feasible"
    elif failure_reason.startswith(
        "grasp candidate prevalidation requires bounded recovery"
    ):
        prevalidation_outcome = "bounded_recovery_required"
    elif (
        payload.get("validation_scope") == "full_pipeline_plan_only"
        and recovery_selected
    ):
        prevalidation_outcome = "recovery_downstream_failure"
    elif (
        payload.get("validation_scope") == "full_pipeline_plan_only"
        and strict_selected
    ):
        prevalidation_outcome = "strict_downstream_failure"
    else:
        prevalidation_outcome = "hard_failure"
    clearance = selected_metrics.get("minimum_obstacle_clearance_m")
    if clearance is not None:
        clearance = float(clearance)
        if not math.isfinite(clearance) or clearance >= CLEARANCE_UNBOUNDED_THRESHOLD_M:
            clearance = None
    row = {
        "trial": int(payload.get("trial", 0)),
        "planning_pipeline_id": str(
            payload.get("planning_pipeline_id_requested")
            or payload.get("planning_pipeline_id")
            or "ompl"
        ),
        "planner_id": str(
            payload.get("planner_id_requested") or payload.get("planner_id") or ""
        ),
        "scenario_index": int(payload.get("scenario_index", 0)),
        "scenario_name": scenario_name,
        "scenario_family": scenario_name.partition("_jitter_")[0],
        "target_x": float(payload.get("target_x", 0.0)),
        "target_y": float(payload.get("target_y", 0.0)),
        "final_state": str(payload.get("final_state", "FAILED")),
        "prevalidation_outcome": prevalidation_outcome,
        "failure_reason": failure_reason,
        "elapsed_s": float(payload.get("elapsed_s", 0.0)),
        "candidate_count": len(candidate_rows),
        "feasible_candidate_count": sum(
            bool(candidate.get("feasible"))
            for candidate in candidate_rows
            if isinstance(candidate, dict)
        ),
        "selected_yaw_offset_deg": selected_metrics.get("yaw_offset_deg"),
        "selected_score": selected_metrics.get("score"),
        "selected_planning_time_s": selected_metrics.get("planning_time_s"),
        "selected_joint_path_length_rad": selected_metrics.get(
            "joint_path_length_rad"
        ),
        "selected_max_joint_step_rad": selected_metrics.get("max_joint_step_rad"),
        "selected_joint_path_tortuosity": selected_metrics.get(
            "joint_path_tortuosity"
        ),
        "selected_minimum_obstacle_clearance_m": clearance,
        "selected_joint_limit_margin": selected_metrics.get("joint_limit_margin"),
        "selected_translational_isotropy": selected_metrics.get(
            "translational_isotropy"
        ),
        "physical_execution_verified": False,
        "source_sha256": str(payload.get("source_sha256", "")),
    }
    return row


def finite_values(rows: list[Dict[str, object]], key: str) -> list[float]:
    values = []
    for row in rows:
        value = row.get(key)
        if value is None:
            continue
        number = float(value)
        if math.isfinite(number):
            values.append(number)
    return values


def metric_summary(rows: list[Dict[str, object]], key: str) -> Dict[str, object]:
    values = finite_values(rows, key)
    return {
        "count": len(values),
        "mean": mean(values) if values else None,
        "stddev": pstdev(values) if len(values) > 1 else 0.0 if values else None,
    }


def summarize_trials(payloads: list[Dict[str, object]]) -> Dict[str, object]:
    """Aggregate planner-separated metrics for planning-only evidence."""
    rows = [trial_row(payload) for payload in payloads]
    planners = sorted(
        {
            (str(row["planning_pipeline_id"]), str(row["planner_id"]))
            for row in rows
        }
    )
    by_planner = []
    metric_keys = (
        "elapsed_s",
        "selected_planning_time_s",
        "selected_joint_path_length_rad",
        "selected_max_joint_step_rad",
        "selected_joint_path_tortuosity",
        "selected_minimum_obstacle_clearance_m",
        "selected_joint_limit_margin",
        "selected_translational_isotropy",
    )
    for planning_pipeline_id, planner in planners:
        planner_rows = [
            row
            for row in rows
            if row["planning_pipeline_id"] == planning_pipeline_id
            and row["planner_id"] == planner
        ]
        successful = [row for row in planner_rows if row["final_state"] == "SUCCESS"]
        strict_feasible = sum(
            row["prevalidation_outcome"] == "strict_feasible"
            for row in planner_rows
        )
        recovery_validated = sum(
            row["prevalidation_outcome"] == "recovery_validated"
            for row in planner_rows
        )
        strict_downstream_failures = sum(
            row["prevalidation_outcome"] == "strict_downstream_failure"
            for row in planner_rows
        )
        recovery_downstream_failures = sum(
            row["prevalidation_outcome"] == "recovery_downstream_failure"
            for row in planner_rows
        )
        planner_summary = {
            "planning_pipeline_id": planning_pipeline_id,
            "planner_id": planner,
            "trials": len(planner_rows),
            "successes": len(successful),
            "failures": len(planner_rows) - len(successful),
            "strict_feasible": strict_feasible,
            "strict_prevalidation_successes": (
                strict_feasible + strict_downstream_failures
            ),
            "validated_recovery_successes": recovery_validated,
            "strict_downstream_failures": strict_downstream_failures,
            "recovery_downstream_failures": recovery_downstream_failures,
            "downstream_failures": (
                strict_downstream_failures + recovery_downstream_failures
            ),
            "bounded_recovery_required": sum(
                row["prevalidation_outcome"] == "bounded_recovery_required"
                for row in planner_rows
            ),
            "hard_failures": sum(
                row["prevalidation_outcome"] == "hard_failure"
                for row in planner_rows
            ),
            "success_rate": len(successful) / len(planner_rows),
            "success_rate_ci": wilson_interval(len(successful), len(planner_rows)),
            "strict_success_rate": (
                strict_feasible + strict_downstream_failures
            ) / len(planner_rows),
            "strict_success_rate_ci": wilson_interval(
                strict_feasible + strict_downstream_failures,
                len(planner_rows),
            ),
            "failure_reasons": dict(
                Counter(
                    str(row["failure_reason"] or "unknown")
                    for row in planner_rows
                    if row["final_state"] != "SUCCESS"
                )
            ),
        }
        planner_summary.update(
            {
                key: metric_summary(
                    planner_rows if key == "elapsed_s" else successful,
                    key,
                )
                for key in metric_keys
            }
        )
        by_planner.append(planner_summary)
    by_scenario_family = []
    scenario_groups = sorted(
        {
            (
                str(row["scenario_family"]),
                str(row["planning_pipeline_id"]),
                str(row["planner_id"]),
            )
            for row in rows
        }
    )
    for scenario_family, planning_pipeline_id, planner in scenario_groups:
        group_rows = [
            row
            for row in rows
            if row["scenario_family"] == scenario_family
            and row["planning_pipeline_id"] == planning_pipeline_id
            and row["planner_id"] == planner
        ]
        successes = sum(row["final_state"] == "SUCCESS" for row in group_rows)
        strict_feasible = sum(
            row["prevalidation_outcome"] == "strict_feasible"
            for row in group_rows
        )
        recovery_validated = sum(
            row["prevalidation_outcome"] == "recovery_validated"
            for row in group_rows
        )
        strict_downstream_failures = sum(
            row["prevalidation_outcome"] == "strict_downstream_failure"
            for row in group_rows
        )
        recovery_downstream_failures = sum(
            row["prevalidation_outcome"] == "recovery_downstream_failure"
            for row in group_rows
        )
        by_scenario_family.append(
            {
                "scenario_family": scenario_family,
                "planning_pipeline_id": planning_pipeline_id,
                "planner_id": planner,
                "trials": len(group_rows),
                "successes": successes,
                "failures": len(group_rows) - successes,
                "strict_feasible": strict_feasible,
                "strict_prevalidation_successes": (
                    strict_feasible + strict_downstream_failures
                ),
                "validated_recovery_successes": recovery_validated,
                "strict_downstream_failures": strict_downstream_failures,
                "recovery_downstream_failures": recovery_downstream_failures,
                "downstream_failures": (
                    strict_downstream_failures + recovery_downstream_failures
                ),
                "bounded_recovery_required": sum(
                    row["prevalidation_outcome"]
                    == "bounded_recovery_required"
                    for row in group_rows
                ),
                "hard_failures": sum(
                    row["prevalidation_outcome"] == "hard_failure"
                    for row in group_rows
                ),
                "success_rate": successes / len(group_rows),
                "success_rate_ci": wilson_interval(successes, len(group_rows)),
                "strict_success_rate": (
                    strict_feasible + strict_downstream_failures
                ) / len(group_rows),
                "strict_success_rate_ci": wilson_interval(
                    strict_feasible + strict_downstream_failures,
                    len(group_rows),
                ),
            }
        )
    strict_feasible = sum(
        row["prevalidation_outcome"] == "strict_feasible" for row in rows
    )
    recovery_validated = sum(
        row["prevalidation_outcome"] == "recovery_validated" for row in rows
    )
    strict_downstream_failures = sum(
        row["prevalidation_outcome"] == "strict_downstream_failure" for row in rows
    )
    recovery_downstream_failures = sum(
        row["prevalidation_outcome"] == "recovery_downstream_failure"
        for row in rows
    )
    strict_prevalidation_successes = strict_feasible + strict_downstream_failures
    planning_successes = strict_feasible + recovery_validated
    bounded_recovery_required = sum(
        row["prevalidation_outcome"] == "bounded_recovery_required" for row in rows
    )
    return {
        "schema_version": 4,
        "trials": len(rows),
        "prevalidation_successes": strict_prevalidation_successes,
        "prevalidation_failures": len(rows) - strict_prevalidation_successes,
        "strict_full_pipeline_successes": strict_feasible,
        "validated_recovery_successes": recovery_validated,
        "strict_downstream_failures": strict_downstream_failures,
        "recovery_downstream_failures": recovery_downstream_failures,
        "downstream_failures": (
            strict_downstream_failures + recovery_downstream_failures
        ),
        "planning_successes": planning_successes,
        "planning_failures": len(rows) - planning_successes,
        "bounded_recovery_required": bounded_recovery_required,
        "hard_failures": sum(
            row["prevalidation_outcome"] == "hard_failure" for row in rows
        ),
        "prevalidation_success_rate": (
            strict_prevalidation_successes / len(rows) if rows else 0.0
        ),
        "prevalidation_success_rate_ci": wilson_interval(
            strict_prevalidation_successes, len(rows)
        ),
        "planning_success_rate": planning_successes / len(rows) if rows else 0.0,
        "planning_success_rate_ci": wilson_interval(planning_successes, len(rows)),
        "candidate_sets": len(candidate_sets_from_payloads(payloads)),
        "physical_execution_verified": False,
        "by_planner": by_planner,
        "by_scenario_family": by_scenario_family,
    }


def format_metric(value: object, digits: int = 4) -> str:
    return "N/A" if value is None else f"{float(value):.{digits}f}"


def write_planning_reports(
    output_dir: Path,
    payloads: list[Dict[str, object]],
) -> Dict[str, object]:
    """Write trial CSV plus planner-level JSON, Markdown, and SVG reports."""
    rows = [trial_row(payload) for payload in payloads]
    summary = summarize_trials(payloads)
    with (output_dir / "planning_trials.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=TRIAL_FIELDS)
        writer.writeheader()
        writer.writerows(
            {key: row.get(key, "") for key in TRIAL_FIELDS} for row in rows
        )
    write_json(output_dir / "summary.json", summary)

    ci = summary["prevalidation_success_rate_ci"] or (0.0, 0.0)
    lines = [
        "# Planning-Only Grasp Candidate Benchmark",
        "",
        f"- Trials: {summary['trials']}",
        f"- Successful prevalidations: {summary['prevalidation_successes']}",
        f"- Strict full-pipeline successes: {summary['strict_full_pipeline_successes']}",
        f"- Validated bounded recoveries: {summary['validated_recovery_successes']}",
        f"- Downstream planning failures: {summary['downstream_failures']}",
        f"- Bounded recovery required: {summary['bounded_recovery_required']}",
        f"- Hard failures: {summary['hard_failures']}",
        f"- Strict prevalidation success rate: {summary['prevalidation_success_rate']:.1%} "
        f"(95% Wilson CI {ci[0]:.1%}-{ci[1]:.1%})",
        f"- Full planning success rate: {summary['planning_success_rate']:.1%}",
        f"- Strict-feasible candidate sets: {summary['candidate_sets']}",
        "- Physical execution verified: no",
        "",
        "This benchmark starts a fresh Gazebo/MoveIt PlanningScene for every "
        "trial and never commands the arm or gripper. Strict mode stops after "
        "candidate prevalidation; full-pipeline plan-only mode also validates "
        "bounded recovery, lift, place, retreat, and return-home planning. It "
        "measures planning quality and does not contribute to physical grasp "
        "reliability.",
        "",
        "## By Planner",
        "",
        "| Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure | Planning time (s) | Path (rad) | Max step (rad) | Tortuosity | Min obstacle clearance (m) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for planner in summary["by_planner"]:
        planner_ci = planner["strict_success_rate_ci"] or (0.0, 0.0)
        lines.append(
            f"| {planner['planning_pipeline_id']} / {planner['planner_id']} | "
            f"{planner['strict_prevalidation_successes']}/{planner['trials']} "
            f"({planner['strict_success_rate']:.1%}, CI {planner_ci[0]:.1%}-{planner_ci[1]:.1%}) | "
            f"{planner['strict_feasible']}/{planner['trials']} | "
            f"{planner['validated_recovery_successes']}/{planner['trials']} | "
            f"{planner['downstream_failures']}/{planner['trials']} | "
            f"{planner['bounded_recovery_required']}/{planner['trials']} | "
            f"{planner['hard_failures']}/{planner['trials']} | "
            f"{format_metric(planner['selected_planning_time_s']['mean'])} | "
            f"{format_metric(planner['selected_joint_path_length_rad']['mean'])} | "
            f"{format_metric(planner['selected_max_joint_step_rad']['mean'])} | "
            f"{format_metric(planner['selected_joint_path_tortuosity']['mean'])} | "
            f"{format_metric(planner['selected_minimum_obstacle_clearance_m']['mean'])} |"
        )
    if summary["by_scenario_family"]:
        lines.extend(
            [
                "",
                "## By Scenario Family",
                "",
                "| Scenario family | Pipeline / planner | Strict gate | Strict complete | Recovery validated | Downstream failure | Recovery required | Hard failure |",
                "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for group in summary["by_scenario_family"]:
            group_ci = group["strict_success_rate_ci"] or (0.0, 0.0)
            lines.append(
                f"| {group['scenario_family']} | "
                f"{group['planning_pipeline_id']} / {group['planner_id']} | "
                f"{group['strict_prevalidation_successes']}/{group['trials']} "
                f"({group['strict_success_rate']:.1%}, CI "
                f"{group_ci[0]:.1%}-{group_ci[1]:.1%}) | "
                f"{group['strict_feasible']}/{group['trials']} | "
                f"{group['validated_recovery_successes']}/{group['trials']} | "
                f"{group['downstream_failures']}/{group['trials']} | "
                f"{group['bounded_recovery_required']}/{group['trials']} | "
                f"{group['hard_failures']}/{group['trials']} |"
            )
    failures = Counter(
        str(row["failure_reason"] or "unknown")
        for row in rows
        if row["final_state"] != "SUCCESS"
    )
    if failures:
        lines.extend(["", "## Failure Reasons", ""])
        lines.extend(f"- {reason}: {count}" for reason, count in failures.most_common())
    (output_dir / "planning_summary.md").write_text(
        "\n".join(lines) + "\n", encoding="utf-8"
    )
    write_planning_svg(output_dir / "planning_summary.svg", summary)
    return summary


def write_result_artifacts(
    output_dir: Path,
    payloads: list[Dict[str, object]],
) -> Dict[str, object]:
    results_path = output_dir / "results.jsonl"
    results_path.write_text(
        "".join(json.dumps(payload, sort_keys=True) + "\n" for payload in payloads),
        encoding="utf-8",
    )
    candidate_sets = candidate_sets_from_payloads(payloads, preserve_trial_ids=True)
    if candidate_sets:
        rows = run_score_ablation(candidate_sets)
        write_ablation_csv(output_dir / "grasp_ablation.csv", rows)
        write_ablation_markdown(output_dir / "grasp_ablation.md", rows)
        write_ablation_svg(output_dir / "grasp_ablation.svg", rows)
    return write_planning_reports(output_dir, payloads)


def write_planning_svg(path: Path, summary: Dict[str, object]) -> None:
    planners = list(summary["by_planner"])
    width, height = 1560, 470
    colors = ("#2563eb", "#0f766e", "#b45309")
    metrics = (
        ("success_rate", "Success rate", 1.0),
        ("selected_planning_time_s", "Planning time (s)", None),
        ("selected_joint_path_length_rad", "Path length (rad)", None),
        ("selected_max_joint_step_rad", "Max joint step (rad)", None),
        (
            "selected_minimum_obstacle_clearance_m",
            "Min obstacle clearance (m)",
            None,
        ),
    )
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<text x="40" y="44" font-family="sans-serif" font-size="24" font-weight="700" fill="#111827">Planning-only grasp candidate benchmark</text>',
        '<text x="40" y="70" font-family="sans-serif" font-size="13" fill="#475569">Fresh PlanningScene trials; no arm or gripper execution</text>',
    ]
    for metric_index, (key, label, fixed_max) in enumerate(metrics):
        x0 = 40 + metric_index * 300
        values = []
        for planner in planners:
            value = planner[key] if key == "success_rate" else planner[key]["mean"]
            values.append(None if value is None else float(value))
        finite_metric_values = [value for value in values if value is not None]
        maximum = fixed_max or max(finite_metric_values + [1e-9]) * 1.1
        parts.append(
            f'<text x="{x0}" y="112" font-family="sans-serif" font-size="14" font-weight="600" fill="#1f2937">{html.escape(label)}</text>'
        )
        for index, (planner, value) in enumerate(zip(planners, values)):
            y = 140 + index * 86
            bar_width = 0.0 if value is None else max(1.0, 255.0 * value / maximum)
            value_label = "N/A" if value is None else f"{value:.4f}"
            short_name = (
                f"{planner['planning_pipeline_id']}/"
                f"{str(planner['planner_id']).replace('kConfigDefault', '')}"
            )
            parts.extend(
                [
                    f'<text x="{x0}" y="{y}" font-family="sans-serif" font-size="11" fill="#334155">{html.escape(short_name)}</text>',
                    f'<rect x="{x0}" y="{y + 10}" width="255" height="24" rx="3" fill="#e2e8f0"/>',
                    f'<rect x="{x0}" y="{y + 10}" width="{bar_width:.2f}" height="24" rx="3" fill="{colors[index % len(colors)]}"/>',
                    f'<text x="{x0 + 6}" y="{y + 27}" font-family="monospace" font-size="12" fill="#0f172a">{value_label}</text>',
                ]
            )
    parts.append("</svg>")
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Run fresh-world MoveIt grasp-candidate prevalidation without "
            "commanding the arm or gripper."
        )
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=3,
        help="number of scenarios per planning configuration",
    )
    planner_group = parser.add_mutually_exclusive_group()
    planner_group.add_argument(
        "--planner-id",
        default=None,
        help="planner ID within --planning-pipeline-id",
    )
    planner_group.add_argument(
        "--planner-suite",
        action="store_true",
        help="compare the three OMPL planners",
    )
    planner_group.add_argument(
        "--planning-family-suite",
        action="store_true",
        help="compare OMPL/RRTConnect, Pilz/PTP, and STOMP/STOMP",
    )
    parser.add_argument(
        "--planning-pipeline-id",
        choices=PLANNING_PIPELINES,
        default="ompl",
    )
    parser.add_argument("--challenge-obstacles", action="store_true")
    parser.add_argument(
        "--rotate-equivalent-approach",
        action="store_true",
        help=(
            "rotate pre-grasp and grasp positions around the target together "
            "with each equivalent yaw; intended for planning ablation"
        ),
    )
    parser.add_argument(
        "--grasp-pitch-offset-deg",
        type=float,
        default=0.0,
        help="fixed closing-axis grasp pitch for planning ablation (+/-20 deg)",
    )
    parser.add_argument(
        "--grasp-height-offset", type=float, default=None,
        help="explicit object-center to hand height in metres for TCP-matched diagnostics",
    )
    parser.add_argument(
        "--min-obstacle-clearance-m", type=float, default=0.0,
        help="reject grasp candidates below this measured obstacle clearance (default disabled)",
    )
    parser.add_argument(
        "--full-pipeline-plan-only",
        action="store_true",
        help=(
            "continue through bounded recovery, lift, and place planning with "
            "arm and gripper execution disabled"
        ),
    )
    parser.add_argument("--validate-virtual-gripper", action="store_true",
                        help="audit explicit nine-joint finger sweeps with MoveIt state validity")
    parser.add_argument("--initial-finger-position", type=float, default=0.04)
    parser.add_argument("--gripper-open-position", type=float, default=0.04)
    parser.add_argument("--scene-profile", choices=("simplified", "gazebo_world"), default="simplified")
    parser.add_argument(
        "--force-grasp-yaw-deg",
        type=float,
        default=None,
        help="force one grasp yaw offset for controlled downstream-planning ablation",
    )
    parser.add_argument(
        "--grasp-samples-per-yaw",
        type=int,
        default=3,
        help="bounded OMPL/IK branch samples for each grasp yaw in full-plan mode",
    )
    parser.add_argument(
        "--pre-place-candidate-attempts",
        type=int,
        default=8,
        help="bounded pre-place candidates in full-plan mode",
    )
    parser.add_argument(
        "--direct-place-candidate-attempts",
        type=int,
        default=8,
        help="bounded direct-place fallback candidates in full-plan mode",
    )
    parser.add_argument(
        "--challenge-scenario",
        choices=[scenario.name for scenario in CHALLENGE_SCENARIOS],
    )
    parser.add_argument(
        "--challenge-jitter-m",
        type=float,
        default=0.0,
        help=(
            "seeded XY translation applied to both target and obstacle; "
            "requires --challenge-obstacles"
        ),
    )
    parser.add_argument("--randomize-target", action="store_true")
    parser.add_argument("--target-x-min", type=float, default=0.48)
    parser.add_argument("--target-x-max", type=float, default=0.56)
    parser.add_argument("--target-y-min", type=float, default=-0.06)
    parser.add_argument("--target-y-max", type=float, default=0.06)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--timeout-s", type=float, default=90.0)
    parser.add_argument(
        "--output-dir",
        default="artifacts/runs/grasp_candidate_benchmark",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help=(
            "continue a source/config/scenario-compatible matrix from results.jsonl"
        ),
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if args.validate_virtual_gripper and not args.full_pipeline_plan_only:
        parser.error("--validate-virtual-gripper requires --full-pipeline-plan-only")
    for name in ("initial_finger_position", "gripper_open_position"):
        value = getattr(args, name)
        if not math.isfinite(value) or not 0.0 <= value <= 0.04:
            parser.error(f"--{name.replace('_', '-')} must be within [0, 0.04] m")
    if args.trials <= 0:
        parser.error("--trials must be positive")
    if args.timeout_s <= 0.0:
        parser.error("--timeout-s must be positive")
    if args.grasp_samples_per_yaw <= 0:
        parser.error("--grasp-samples-per-yaw must be positive")
    if args.pre_place_candidate_attempts <= 0:
        parser.error("--pre-place-candidate-attempts must be positive")
    if args.direct_place_candidate_attempts <= 0:
        parser.error("--direct-place-candidate-attempts must be positive")
    if shutil.which("ros2") is None:
        parser.error("ros2 was not found; source ROS2 and the workspace first")
    if args.challenge_scenario and not args.challenge_obstacles:
        parser.error("--challenge-scenario requires --challenge-obstacles")
    if not math.isfinite(args.challenge_jitter_m):
        parser.error("--challenge-jitter-m must be finite")
    if not math.isfinite(args.grasp_pitch_offset_deg):
        parser.error("--grasp-pitch-offset-deg must be finite")
    if abs(args.grasp_pitch_offset_deg) > 20.0:
        parser.error("--grasp-pitch-offset-deg must be within +/-20 degrees")
    if args.grasp_height_offset is not None and (
        not math.isfinite(args.grasp_height_offset) or args.grasp_height_offset <= 0
    ):
        parser.error("--grasp-height-offset must be finite and positive")
    if (not math.isfinite(args.min_obstacle_clearance_m)
            or args.min_obstacle_clearance_m < 0.0):
        parser.error("--min-obstacle-clearance-m must be finite and nonnegative")
    if not 0.0 <= args.challenge_jitter_m <= 0.05:
        parser.error("--challenge-jitter-m must be between 0 and 0.05 m")
    if args.challenge_jitter_m > 0.0 and not args.challenge_obstacles:
        parser.error("--challenge-jitter-m requires --challenge-obstacles")
    if args.challenge_obstacles and args.randomize_target:
        parser.error("--challenge-obstacles and --randomize-target are mutually exclusive")
    if args.planner_suite and args.planning_pipeline_id != "ompl":
        parser.error("--planner-suite currently supports only the ompl pipeline")
    if args.planning_family_suite and args.planning_pipeline_id != "ompl":
        parser.error(
            "--planning-family-suite defines its own pipelines; do not select "
            "a non-default --planning-pipeline-id"
        )
    if (
        args.planner_id is None
        and not args.planner_suite
        and not args.planning_family_suite
    ):
        args.planner_id = DEFAULT_PLANNER_BY_PIPELINE[args.planning_pipeline_id]
    bounds = (
        args.target_x_min,
        args.target_x_max,
        args.target_y_min,
        args.target_y_max,
    )
    if not all(math.isfinite(value) for value in bounds):
        parser.error("target bounds must be finite")
    if args.target_x_min > args.target_x_max:
        parser.error("--target-x-min must not exceed --target-x-max")
    if args.target_y_min > args.target_y_max:
        parser.error("--target-y-min must not exceed --target-y-max")

    output_dir = Path(args.output_dir)
    output_has_files = output_dir.exists() and any(output_dir.iterdir())
    if output_has_files and not args.resume:
        parser.error("output directory is not empty; use a new path")
    if args.resume and not output_has_files:
        parser.error("--resume requires an existing nonempty output directory")
    log_dir = output_dir / "logs"
    world_dir = output_dir / "worlds"
    log_dir.mkdir(parents=True, exist_ok=True)
    world_dir.mkdir(parents=True, exist_ok=True)

    manifest = source_manifest()
    config = experiment_config(args, manifest)
    manifest_path = output_dir / "source_manifest.json"
    config_path = output_dir / "experiment_config.json"
    results_path = output_dir / "results.jsonl"
    if args.resume:
        if not manifest_path.is_file() or not config_path.is_file() or not results_path.is_file():
            parser.error(
                "resume requires source_manifest.json, experiment_config.json, "
                "and results.jsonl"
            )
        if json.loads(manifest_path.read_text(encoding="utf-8")) != manifest:
            parser.error("resume source manifest differs from the current source tree")
        if json.loads(config_path.read_text(encoding="utf-8")) != config:
            parser.error("resume configuration differs from the requested matrix")
    else:
        write_json(manifest_path, manifest)
        write_json(config_path, config)

    scenarios = scenarios_from_args(args)
    if args.planning_family_suite:
        planner_specs = list(PLANNING_FAMILY_SUITE)
    elif args.planner_suite:
        planner_specs = [("ompl", planner_id) for planner_id in PLANNER_SUITE]
    else:
        planner_specs = [(args.planning_pipeline_id, args.planner_id)]
    cases = benchmark_cases(planner_specs, scenarios)
    total_runs = len(cases)
    print(
        f"Benchmark matrix: {len(scenarios)} scenario(s) x "
        f"{len(planner_specs)} planning configuration(s) = "
        f"{total_runs} planning trial(s).",
        flush=True,
    )
    try:
        payloads = read_jsonl(results_path) if args.resume else []
        validate_resume_payloads(payloads, cases)
    except (ValueError, json.JSONDecodeError) as exc:
        parser.error(str(exc))
    if payloads:
        print(
            f"Resuming from {output_dir}: {len(payloads)}/{total_runs} "
            "planning trial(s) already recorded.",
            flush=True,
        )
    for run_index, case in enumerate(cases, start=1):
        if run_index <= len(payloads):
            continue
        planning_pipeline_id, planner_id, scenario_index, scenario = case
        planner_slug = (
            f"{planning_pipeline_id}_{planner_id}"
            .replace("kConfigDefault", "")
            .replace("/", "_")
        )
        world_path = (
            world_dir / f"{planner_slug}_scenario_{scenario_index:03d}.sdf"
        )
        write_trial_world(
            DEFAULT_WORLD_PATH,
            world_path,
            scenario.target_x,
            scenario.target_y,
            scenario.obstacle_pose_xyz if args.challenge_obstacles else None,
            scenario.obstacle_size_xyz if args.challenge_obstacles else None,
        )
        print(
            f"[{run_index}/{total_runs}] pipeline={planning_pipeline_id}, "
            f"planner={planner_id}, "
            f"scenario={scenario_index}:{scenario.name}, "
            f"target=({scenario.target_x:.3f}, {scenario.target_y:.3f})...",
            flush=True,
        )
        payload = run_trial(
            run_index,
            scenario,
            planning_pipeline_id,
            planner_id,
            world_path,
            log_dir,
            args.timeout_s,
            args.challenge_obstacles,
            args.rotate_equivalent_approach,
            args.grasp_pitch_offset_deg,
            args.full_pipeline_plan_only,
            args.force_grasp_yaw_deg,
            args.grasp_samples_per_yaw,
            args.pre_place_candidate_attempts,
            args.direct_place_candidate_attempts,
            args.validate_virtual_gripper,
            args.initial_finger_position,
            args.gripper_open_position,
            args.scene_profile,
            args.grasp_height_offset,
            args.min_obstacle_clearance_m,
        )
        payload.update(
            {
                "scenario_index": scenario_index,
                "source_sha256": manifest["sha256"],
            }
        )
        payloads.append(payload)
        write_result_artifacts(output_dir, payloads)
        print(
            f"[{run_index}/{total_runs}] {payload['final_state']} "
            f"({float(payload['elapsed_s']):.1f}s): "
            f"{payload.get('failure_reason') or 'candidate set recorded'}",
            flush=True,
        )
    candidate_sets = candidate_sets_from_payloads(payloads)
    summary = write_result_artifacts(output_dir, payloads)
    strict_successes = int(summary["prevalidation_successes"])
    planning_successes = int(summary["planning_successes"])
    print(
        f"Completed {len(payloads)} planning trials: {strict_successes} strict "
        f"prevalidations, {summary['validated_recovery_successes']} validated "
        f"recoveries, {len(candidate_sets)} strict candidate sets. "
        f"Outputs: {output_dir}",
        flush=True,
    )
    if args.full_pipeline_plan_only:
        return 0 if planning_successes == len(payloads) else 1
    return (
        0
        if strict_successes == len(payloads)
        and len(candidate_sets) == len(payloads)
        else 1
    )


if __name__ == "__main__":
    raise SystemExit(main())
