#!/usr/bin/env python3
"""Register and collect one immutable optimizer comparison in a sourced Linux checkout."""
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
from diagnostics.run_paired_planning_subset import snapshot, ablation, read, write, require
from diagnostics.run_feasibility_screen import check_trace, TRACE
from diagnostics.final_stage_metrics import final_stages
from diagnostics.optimizer_study import PROTOCOL, matrix, optimizer_trace
from ament_index_python.packages import get_package_prefix
from panda_manipulation.conditioning_fixtures import joint_fixture

ASSETS = ROOT / "scripts/diagnostics/optimizer_reference"


def design(path, pilot):
    plan = snapshot(path)
    plan.pop("original_indices")
    trials = matrix(pilot)
    source = [
        ASSETS / f
        for f in (
            "reference.cpp",
            "reference.xml",
            "reference.launch.py",
            "CMakeLists.txt",
            "package.xml",
        )
    ]
    source += [
        ROOT / "scripts/diagnostics" / name
        for name in (
            "run_optimizer_study.py",
            "optimizer_study.py",
            "run_feasibility_screen.py",
            "final_stage_metrics.py",
            "report_v13_holdout.py",
        )
    ]
    prefix = Path(get_package_prefix("panda_optimizer_reference"))
    require(prefix.resolve() == ROOT / "build/optimizers/install", "wrong optimizer installation")
    require(
        ablation.digest(prefix / "share/panda_optimizer_reference/reference.xml")
        == ablation.digest(ASSETS / "reference.xml"),
        "plugin descriptor mismatch",
    )
    flags = (ROOT / "build/panda_manipulation_cpp/CMakeCache.txt").read_text().splitlines()
    require(
        all(
            k in flags
            for k in (
                "PANDA_FEASIBLE_FIRST:BOOL=ON",
                "PANDA_FAST_SOFT_COST:BOOL=ON",
                "CMAKE_BUILD_TYPE:STRING=Release",
            )
        ),
        "build flags",
    )
    require(
        plan["protocol"]["planner_range"] == 0
        and plan["protocol"]["planner_objective"] == "path_length",
        "base settings",
    )
    return dict(
        plan,
        screen=PROTOCOL,
        pilot=pilot,
        selected_trials=len(trials),
        matrix=trials,
        inputs={t["task"]["id"]: joint_fixture(t["task"]["id"]) for t in trials},
        software={str(p.relative_to(ROOT)): ablation.digest(p) for p in source},
        plugin=ablation.digest(prefix / "lib/liboptimizer_reference.so"),
        original_acceptance=ablation.digest(ROOT / "docs/releases/v1.3-dual/registration.json"),
    )


def protocol(plan, trial):
    return dict(plan["protocol"], planning_budget_s=float(trial["budget"]))


def collect_one(root, plan, i):
    trial = plan["matrix"][i - 1]
    folder, log, begin, end = ablation.slot_paths(root, i)
    start = ablation.slot_start(plan, i)
    ablation.atomic(begin, start)
    params = protocol(plan, trial)
    outcome = ablation.run_owned_trial(
        ablation.trial_command(trial, folder, params),
        folder,
        log,
        start["worker_tag"],
        params["worker_timeout_s"],
    )
    artifacts = ablation.slot_artifacts(folder, log)
    receipt = dict(start=start, artifacts=artifacts, **outcome)
    ablation.verify_terminal(receipt, start, artifacts)
    ablation.atomic(end, receipt)
    return receipt


def audit(root, plan, i, receipt, identities):
    trial = plan["matrix"][i - 1]
    folder, _, _, end = ablation.slot_paths(root, i)
    require(
        receipt["worker_exit"] in (0, 1)
        and not any(receipt[k] for k in ("worker_timeout", "forced_cleanup", "interrupted")),
        "worker fault",
    )
    data = read(folder / "result.json")
    meta = read(folder / "manifest.json")
    task = data["task_result"]
    errors = ablation.binding_errors(trial, meta, data, plan, protocol(plan, trial))
    require(not errors, str(errors))
    key = trial["task"]["id"]
    fp = ablation.paired_fingerprint(meta, data)
    require(identities.setdefault(key, fp) == fp, "planning inputs differ")
    require(
        identities.setdefault("_model", (fp["urdf"], fp["meshes"])) == (fp["urdf"], fp["meshes"]),
        "world model changed",
    )
    model = data["model_inputs"]["sha256"]
    require(model == PROTOCOL["model_hashes"][trial["method"]], "OMPL inputs changed")
    ok = task["final_state"] == "SUCCESS"
    require(
        task["planner_id"] == trial["planner"]
        and task["final_state"] in ("SUCCESS", "FAILED")
        and task["execution_performed"] is False
        and task["validation_max_joint_step_rad"] == 0.01
        and data["passed"] is ok
        and receipt["worker_exit"] == int(not ok)
        and not any("native lifecycle error" in e for e in data["errors"]),
        "unverified terminal",
    )
    log = (folder / "launch.log").read_text()
    reports = data["reports"]
    clocks = task["planner_interface_wall_time_s"]
    if trial["method"] == "staged":
        require("OPT_REF_V1" not in log and "OPT_CONTEXT_V1" not in log, "wrong staged plugin")
        stages = check_trace(log, reports, True, ok)
        markers = TRACE.findall(log)
        require(
            len(markers) == len(reports) == len(clocks) == log.count("SOFT_COST_V1") > 0,
            "missing acceleration trace",
        )
        for j, (m, report) in enumerate(zip(markers, reports, strict=True)):
            calls, checks, bad = map(int, m[:3])
            error = float(m[3])
            # RRTConnect may time out before a feasible seed reaches the
            # objective. Validate both counters and retain that failed stage.
            if calls == 0:
                require(
                    not ok
                    and j == len(reports) - 1
                    and j >= len(stages)
                    and report["success"] is False
                    and report["search_cost_evaluations"] == 0
                    and checks == bad == 0
                    and error == 0
                    and "failed with error code TIMED_OUT" in log,
                    "unexpected missing cost evidence",
                )
            else:
                require(
                    0 < calls <= report["search_cost_evaluations"]
                    and checks == 1 + calls // 256
                    and not bad
                    and 0 <= error <= 1e-8,
                    "parity error",
                )
        for j, r in enumerate(reports):
            if j >= len(stages):
                stages.append(dict(first_s=None, search_s=None))
            stages[j].update(
                exact=r["solution_available"] and not r["approximate_solution"],
                approximate=r["approximate_solution"],
                solver_wall_s=r["solve_wall_time_s"],
            )
    else:
        require(
            not reports and meta["command"][2] == str(ASSETS / "reference.launch.py"),
            "wrong reference",
        )
        stages = optimizer_trace(log, trial, task)
    final = final_stages(log, task)
    clearance = task.get("minimum_clearance_m") if ok else None
    if ok and trial["task"]["scene_profile"] == "barrier":
        require(
            clearance is not None and task["blocked_direct_transition_count"] > 0,
            "invalid obstacle",
        )
    return dict(
        slot=i,
        case=key,
        scene=trial["task"]["scene_profile"],
        budget=trial["budget"],
        seed=trial["seed"],
        method=trial["method"],
        solved=ok,
        cost=task["conditioning_integrated_cost"] if ok else None,
        length=task["conditioning_joint_path_length_l2_rad"] if ok else None,
        clearance=clearance,
        reason=task["reason"].strip(),
        stages=stages,
        final_stages=final,
        interface_s=clocks,
        timeout="failed with error code TIMED_OUT" in log,
        fingerprint=hashlib.sha256(json.dumps(fp, sort_keys=True).encode()).hexdigest(),
        log_sha256=ablation.digest(folder / "launch.log"),
        receipt_sha256=ablation.digest(end),
        model_sha256=model,
    )


def replay(root):
    path = root / "study_manifest.json"
    plan = read(path)
    require(
        read(root / "registration.json") == dict(sha256=ablation.digest(path)),
        "registration changed",
    )
    current = {k: v for k, v in plan.items() if k not in ("run_id", "visibility")}
    require(current == design(root, plan["pilot"]), "runtime or software drift")
    receipts, pending = ablation.existing_slots(root, plan)
    if pending is not None:
        require(not ablation.slot_paths(root, pending)[2].exists(), "unclosed slot")
    identities = {}
    rows = [audit(root, plan, i, r, identities) for i, r in enumerate(receipts, 1)]
    return plan, rows, identities


def run(root, action, limit):
    if action in ("pilot", "register"):
        root.mkdir(parents=True, exist_ok=False)
        plan = dict(
            design(root, action == "pilot"),
            run_id=uuid4().hex,
            visibility=ablation.visibility_proof(),
        )
        write(root / "study_manifest.json", plan)
        write(
            root / "registration.json", dict(sha256=ablation.digest(root / "study_manifest.json"))
        )
        print("registered", plan["selected_trials"], read(root / "registration.json"), flush=True)
        if action == "register":
            return
        limit = 18
    plan, rows, ids = replay(root)
    total = plan["selected_trials"]
    if action != "review":
        with ablation.study_lease(root), ablation.ownership_scope(
            ablation.visibility_proof(plan["visibility"])
        ), ablation.PauseSignals() as signals:
            require(not ablation.owned_processes(plan["run_id"]), "active collector")
            for i in range(len(rows) + 1, min(total, len(rows) + limit) + 1):
                if signals.mode:
                    break
                receipt = collect_one(root, plan, i)
                row = audit(root, plan, i, receipt, ids)
                rows.append(row)
                print(
                    i,
                    row["case"],
                    row["budget"],
                    row["method"],
                    row["solved"],
                    row["cost"],
                    row["clearance"],
                    flush=True,
                )
    if len(rows) == total:
        path = root / "review.json"
        if action != "review" and not path.exists():
            write(path, dict(rows=rows, formal_credit=0))
        require(read(path) == dict(rows=rows, formal_credit=0), "review mismatch")
    print("verified", len(rows), "remaining", total - len(rows), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("action", choices=["register", "pilot", "next", "review"])
    cli.add_argument("directory", type=Path)
    cli.add_argument("--batch", type=int, default=18)
    args = cli.parse_args()
    path = args.directory.resolve()
    require(
        os.geteuid() != 0 and ROOT / "artifacts/runs" in path.parents and 1 <= args.batch <= 24,
        "expected unprivileged bounded run",
    )
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    with (ROOT / "artifacts/runs/plan.lock").open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run(path, args.action, args.batch)
