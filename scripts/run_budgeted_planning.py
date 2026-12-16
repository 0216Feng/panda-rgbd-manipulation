#!/usr/bin/env python3
"""Run one plan-only Panda task, then check the measured full-pipeline limit."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
from diagnostics.stage_envelope import admit, ENVELOPE
from diagnostics.final_stage_metrics import final_stages
from diagnostics.archive_v13_split import save, read
from panda_manipulation.conditioning_fixtures import JOINT_FIXTURES


def check_result(payload, log, scene):
    task = payload["task_result"]
    if (
        task["execution_performed"] is not False
        or task["planner_id"] != "RRTConnectkConfigDefault"
        or task["task_profile"] != "multistage"
        or task["scene_profile"] != scene
        or payload["model_inputs"]["sha256"] != ENVELOPE["models"]["staged"]
    ):
        raise ValueError("expected the same fixed plan-only model")
    ok = payload["passed"] is True and task["final_state"] == "SUCCESS"
    clocks = task["planner_interface_wall_time_s"]
    timed = admit(dict(solved=ok, interface_s=clocks))
    stages = final_stages(log, task)
    clearance = task["minimum_clearance_m"]
    quality = scene == "none" or (clearance is not None and clearance >= ENVELOPE["clearance_m"])
    if ok and (
        len(stages) != 3
        or log.count("FEASIBLE_FIRST_V1 refine=1") != 3
        or log.count("BOUNDED_SEED_V1 range=0.350000000") != 3
    ):
        raise ValueError("rebuild with PANDA_FAST_SOFT_COST and PANDA_FEASIBLE_FIRST enabled")
    return dict(
        accepted=timed and quality,
        exact_task=ok,
        interface_s=clocks,
        limit_s=ENVELOPE["pipeline_limit_s"],
        clearance_m=clearance,
        stages=stages,
        solver_request_s=ENVELOPE["solver_request_s"],
        execution_performed=False,
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument(
        "--joint-fixture", metavar="FIXTURE", choices=list(JOINT_FIXTURES), default="wide"
    )
    cli.add_argument("--seed", type=int, default=42)
    cli.add_argument("--scene-profile", choices=["barrier", "none"], default="barrier")
    args = cli.parse_args()
    out = args.output.resolve()
    if out.exists():
        cli.error("output must be a new directory")
    cmd = [
        sys.executable,
        "-B",
        str(ROOT / "scripts/run_conditioned_ompl_smoke.py"),
        "--output",
        str(out),
        "--mode",
        "objective",
        "--planner-id",
        "RRTConnectkConfigDefault",
        "--seed",
        str(args.seed),
        "--task-profile",
        "multistage",
        "--joint-fixture",
        args.joint_fixture,
        "--scene-profile",
        args.scene_profile,
        "--planning-budget-s",
        str(ENVELOPE["solver_request_s"]),
        "--planner-objective",
        "path_length",
        "--planner-log-level",
        "info",
    ]
    proc = subprocess.run(cmd, cwd=ROOT)
    if proc.returncode not in (0, 1) or not (out / "result.json").is_file():
        return 2
    report = check_result(
        read(out / "result.json"), (out / "launch.log").read_text(), args.scene_profile
    )
    if proc.returncode and report["accepted"]:
        raise ValueError("contradictory worker status")
    save(out / "admission.json", report)
    print(json.dumps(report, sort_keys=True, allow_nan=False))
    return 0 if report["accepted"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
