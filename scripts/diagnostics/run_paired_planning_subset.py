#!/usr/bin/env python3
"""Run or replay two fixed development trios on a clean, sourced ROS checkout."""
import argparse
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

ROOT = Path.cwd().resolve()
sys.path.insert(0, str(ROOT / "scripts"))
import run_conditioning_ablation as ablation
from run_dynamic_series import read, require, write

TRIALS = (10, 11, 12, 76, 77, 78)


def selected(matrix):
    rows = [matrix[n - 1] for n in TRIALS]
    for trio, task, seed in [(rows[:3], "baseline_free", 71), (rows[3:], "wide_barrier", 42)]:
        require(
            {r["mode"] for r in trio} == {"objective", "upstream", "control"}
            and all(
                r["planner"] == "RRTstarkConfigDefault"
                and r["task"]["id"] == task
                and r["seed"] == seed
                for r in trio
            ),
            "mismatched planning inputs",
        )
    return rows


def snapshot(folder):
    protocol = read(ablation.DEFAULT_PROTOCOL)
    ablation.validate_protocol(protocol)
    require(
        ablation.ROOT == ROOT and not ablation.git("status", "--porcelain"),
        "clean checkout required",
    )
    registration = read(ROOT / "artifacts/baselines/v1.1.0/planning/registration.json")
    launch = (
        ROOT / "install/panda_manipulation/share/panda_manipulation/launch/mtc_plan_smoke.launch.py"
    )
    reference = registration["installed_launch"]
    require(
        ablation.digest(launch) == reference["launch_sha256"]
        and reference["defaults"]["execute_task"] == "false"
        and reference["defaults"]["start_state_source"] == "fixed_joint_positions",
        "unverified planning-only launch",
    )
    sources = (
        set(ablation.SOURCES)
        | {p.as_posix() for p in ablation.SOURCE_FILES}
        | ablation.RESUME_SOURCES
        | {
            ablation.DEFAULT_PROTOCOL.relative_to(ROOT).as_posix(),
            "scripts/run_conditioning_ablation.py",
        }
    )
    checksums = {p: ablation.digest(ROOT / p) for p in sorted(sources)}
    for name, expected in checksums.items():
        blob = subprocess.check_output(
            [*ablation.GIT, "show", "HEAD:" + name], cwd=ROOT, timeout=20
        )
        require(sha256(blob).hexdigest() == expected, "source differs: " + name)
    return dict(
        source_commit=ablation.git("rev-parse", "HEAD"),
        source_sha256=checksums,
        protocol_sha256=ablation.digest(ablation.DEFAULT_PROTOCOL),
        protocol=protocol,
        development_subset=True,
        matrix=selected(ablation.trial_matrix(protocol)),
        selected_trials=len(TRIALS),
        original_indices=list(TRIALS),
        resume_policy=ablation.RESUME_POLICY,
        runtime=ablation.installed_runtime(),
        driver_sha256=ablation.digest(Path(__file__)),
        output_directory=folder.relative_to(ROOT).as_posix(),
        formal_credit=0,
    )


def review(folder):
    manifest = read(folder / "study_manifest.json")
    require(
        {k: v for k, v in manifest.items() if k not in ("visibility", "run_id")}
        == snapshot(folder),
        "changed study or runtime",
    )
    receipts, pending = ablation.existing_slots(folder, manifest)
    require(pending is None and len(receipts) == 6, "incomplete subset")
    rows = ablation.study_rows(folder, manifest, receipts)
    output = []
    for i, (original, r) in enumerate(zip(TRIALS, rows, strict=True), 1):
        require(
            not r["worker_timeout"] and not r["native_fault"] and not r["evidence_errors"],
            "trial evidence fault at " + str(i),
        )
        capture = folder / f"trial_{i:03d}"
        task = read(capture / "result.json")["task_result"]
        require(
            task["final_state"] == ("SUCCESS" if r["plan_passed"] else "FAILED"),
            "inconsistent result",
        )
        output.append(
            dict(
                original=original,
                mode=r["mode"],
                seed=r["seed"],
                task=r["task_id"],
                solved=r["plan_passed"],
                reason=r["reason"].strip(),
                log_sha256=ablation.digest(capture / "launch.log"),
            )
        )
    return dict(
        policy="matched_rrtstar_development_v1",
        plan_only=True,
        attempts=6,
        solved=sum(r["solved"] for r in output),
        outcomes=output,
        formal_credit=0,
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--lock", type=Path)
    cli.add_argument("--execute", action="store_true")
    args = cli.parse_args()
    path = args.directory.resolve()
    require(
        path.is_relative_to(ROOT / "artifacts/runs") and path != ROOT / "artifacts/runs",
        "use an independent study directory",
    )
    if args.execute:
        require(os.geteuid() != 0 and args.lock is not None, "ordinary user and lock required")
        with args.lock.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
            plan = dict(snapshot(path), run_id=uuid4().hex, visibility=ablation.visibility_proof())
            path.mkdir(parents=True)
            write(path / "study_manifest.json", plan)
            ablation.execute_study(path, plan, None)
            write(path / "review.json", review(path))
    result = review(path)
    require(result == read(path / "review.json"), "independent subset replay differs")
    print(json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    main()
