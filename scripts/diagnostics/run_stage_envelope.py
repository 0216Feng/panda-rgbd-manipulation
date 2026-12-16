#!/usr/bin/env python3
"""Collect the separate response-inclusive timing check without modifying the optimizer study."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
from uuid import uuid4

ROOT = Path.cwd().resolve()
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics.run_optimizer_study import collect_one, audit as staged_audit
from diagnostics.run_feasibility_screen import (
    design,
    ablation,
    require,
    read,
    write,
    native_connect,
    rrtstar_stages,
    final_stages,
)
from diagnostics.stage_envelope import ENVELOPE, inputs, summarize


def plan_for(folder):
    base = design(folder, "forward", True)
    trials = inputs()
    return dict(
        base,
        screen=ENVELOPE,
        protocol=dict(base["protocol"], planning_budget_s=2.0),
        matrix=trials,
        order="rotating",
        selected_trials=len(trials),
        source_files={
            name: ablation.digest(ROOT / "scripts/diagnostics" / name)
            for name in (
                "stage_envelope.py",
                "run_stage_envelope.py",
                "run_optimizer_study.py",
                "report_v13_dual.py",
                "report_v13_split.py",
                "report_v13_holdout.py",
            )
        },
    )


def audit(folder, plan, idx, receipt, ids):
    t = plan["matrix"][idx - 1]
    if t["method"] == "staged":
        return staged_audit(folder, plan, idx, receipt, ids)
    capture, _, _, terminal = ablation.slot_paths(folder, idx)
    data = read(capture / "result.json")
    meta = read(capture / "manifest.json")
    task = data["task_result"]
    require(
        not ablation.binding_errors(t, meta, data, plan, plan["protocol"]),
        "invalid reference inputs",
    )
    ok = task["final_state"] == "SUCCESS"
    require(
        task["final_state"] in ("SUCCESS", "FAILED")
        and not data["reports"]
        and task["execution_performed"] is False
        and data["passed"] is ok
        and receipt["worker_exit"] == int(not ok)
        and not any(receipt[k] for k in ("worker_timeout", "forced_cleanup", "interrupted"))
        and not any("native lifecycle error" in e for e in data["errors"])
        and task["planner_id"] == t["planner"]
        and task["validation_max_joint_step_rad"] == 0.01,
        "invalid reference terminal",
    )
    fp = ablation.paired_fingerprint(meta, data)
    key = t["task"]["id"]
    require(
        ids.setdefault(key, fp) == fp
        and ids.setdefault("_model", (fp["urdf"], fp["meshes"])) == (fp["urdf"], fp["meshes"]),
        "different input",
    )
    log = (capture / "launch.log").read_text()
    stages = (
        native_connect(log, task, meta, [])
        if t["method"] == "standard"
        else rrtstar_stages(log, task, [])
    )
    return dict(
        slot=idx,
        case=key,
        scene=t["task"]["scene_profile"],
        budget=2,
        seed=t["seed"],
        method=t["method"],
        solved=ok,
        cost=task["conditioning_integrated_cost"] if ok else None,
        length=task["conditioning_joint_path_length_l2_rad"] if ok else None,
        clearance=task.get("minimum_clearance_m") if ok else None,
        reason=task["reason"].strip(),
        stages=stages,
        final_stages=final_stages(log, task),
        interface_s=task["planner_interface_wall_time_s"],
        timeout="failed with error code TIMED_OUT" in log,
        fingerprint=hashlib.sha256(json.dumps(fp, sort_keys=True).encode()).hexdigest(),
        log_sha256=ablation.digest(capture / "launch.log"),
        receipt_sha256=ablation.digest(terminal),
        model_sha256=data["model_inputs"]["sha256"],
    )


def replay(folder):
    plan = read(folder / "study_manifest.json")
    require(
        read(folder / "registration.json")
        == dict(sha256=ablation.digest(folder / "study_manifest.json"))
        and {k: v for k, v in plan.items() if k not in ("run_id", "visibility")}
        == plan_for(folder),
        "registration drift",
    )
    receipts, pending = ablation.existing_slots(folder, plan)
    require(not pending or not ablation.slot_paths(folder, pending)[2].exists(), "unclosed trial")
    ids = {}
    return plan, [audit(folder, plan, i, r, ids) for i, r in enumerate(receipts, 1)], ids


def execute(folder, action):
    if action == "register":
        plan = dict(plan_for(folder), visibility=ablation.visibility_proof(), run_id=uuid4().hex)
        folder.mkdir(parents=True)
        write(folder / "study_manifest.json", plan)
        write(
            folder / "registration.json",
            dict(sha256=ablation.digest(folder / "study_manifest.json")),
        )
        print("registered", read(folder / "registration.json"), flush=True)
        return
    plan, rows, ids = replay(folder)
    if action == "next":
        with ablation.study_lease(folder), ablation.ownership_scope(
            ablation.visibility_proof(plan["visibility"])
        ), ablation.PauseSignals() as signals:
            require(not ablation.owned_processes(plan["run_id"]), "live worker")
            for i in range(len(rows) + 1, min(len(rows) + 24, len(plan["matrix"])) + 1):
                if signals.mode:
                    break
                r = audit(folder, plan, i, collect_one(folder, plan, i), ids)
                rows.append(r)
                print(i, r["method"], r["solved"], max(r["interface_s"]), flush=True)
    if len(rows) == plan["selected_trials"]:
        value = dict(rows=rows, summary=summarize(rows))
        if action == "next":
            write(folder / "review.json", value)
        require(read(folder / "review.json") == value, "review drift")
        print(value["summary"]["decision"]["gates"], flush=True)
    print("verified", len(rows), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("action", choices=["register", "next", "review"])
    cli.add_argument("directory", type=Path)
    args = cli.parse_args()
    folder = args.directory.resolve()
    require(os.geteuid() != 0 and ROOT / "artifacts/runs" in folder.parents, "invalid run folder")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    with (ROOT / "artifacts/runs/plan.lock").open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        execute(folder, args.action)
