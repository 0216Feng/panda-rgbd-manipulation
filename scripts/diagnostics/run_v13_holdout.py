#!/usr/bin/env python3
"""Register once and run bounded batches of the v1.3 plan-only paired study."""
import argparse
import fcntl
import os
from pathlib import Path
import sys
from uuid import uuid4

ROOT = Path.cwd().resolve()
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics.run_feasibility_screen import (
    design,
    audit_rows,
    ablation,
    read,
    write,
    require,
    METHODS,
)
from panda_manipulation.conditioning_fixtures import v13_case, joint_fixture


def cases():
    rows = []
    modes = [METHODS[0], METHODS[1], METHODS[3]]
    for i in range(40):
        key, base, scene, seed = v13_case(i)
        task = dict(id=key, joint_fixture=key, scene_profile=scene)
        rotate = i % 3
        for mode, planner in modes[rotate:] + modes[:rotate]:
            rows.append(dict(task=task, seed=seed, mode=mode, planner=planner))
    return rows


def registration(folder):
    plan = design(folder, "forward")
    rows = cases()
    targets = {r["task"]["id"]: joint_fixture(r["task"]["id"]) for r in rows}
    require(len(targets) == 40 and len(rows) == 120, "wrong case count")
    return dict(
        plan,
        order="rotating",
        screen="v13_holdout_01",
        matrix=rows,
        targets=targets,
        selected_trials=len(rows),
        mode_order="upstream, accelerated, staged",
        holdout_driver_sha256=ablation.digest(Path(__file__)),
        criteria=dict(
            min_pairs=20,
            min_cost_gain=0.05,
            max_solve_loss=0.05,
            min_clearance_m=0.005,
            bootstrap_seed=13013,
            bootstrap_draws=10000,
        ),
    )


def verify(folder):
    plan = read(folder / "study_manifest.json")
    require(
        read(folder / "registration.json")
        == dict(sha256=ablation.digest(folder / "study_manifest.json")),
        "changed plan",
    )
    require(
        {k: v for k, v in plan.items() if k not in ("run_id", "visibility")}
        == registration(folder),
        "registration drift",
    )
    receipts, pending = ablation.existing_slots(folder, plan)
    require(pending is None or pending == len(receipts) + 1, "invalid slot order")
    if pending is not None:
        require(
            not ablation.slot_paths(folder, pending)[2].exists(),
            "open worker slot requires inspection",
        )
    return plan, receipts, audit_rows(folder, plan, receipts)


def advance(folder, limit):
    plan, receipts, items = verify(folder)
    with ablation.study_lease(folder), ablation.ownership_scope(
        ablation.visibility_proof(plan["visibility"])
    ), ablation.PauseSignals() as signals:
        require(not ablation.owned_processes(plan["run_id"]), "live worker")
        for idx in range(len(items) + 1, min(len(items) + limit, plan["selected_trials"]) + 1):
            if signals.mode:
                break
            trial = plan["matrix"][idx - 1]
            capture, log, startfile, endfile = ablation.slot_paths(folder, idx)
            start = ablation.slot_start(plan, idx)
            ablation.atomic(startfile, start)
            outcome = ablation.run_owned_trial(
                ablation.trial_command(trial, capture, plan["protocol"]),
                capture,
                log,
                start["worker_tag"],
                plan["protocol"]["worker_timeout_s"],
            )
            artifacts = ablation.slot_artifacts(capture, log)
            receipt = dict(start=start, artifacts=artifacts, **outcome)
            ablation.verify_terminal(receipt, start, artifacts)
            ablation.atomic(endfile, receipt)
            receipts.append(receipt)
            item = audit_rows(folder, plan, receipts)[-1]
            print(
                idx,
                item["task"],
                item["planner"],
                item["mode"],
                item["solved"],
                item["cost"],
                item["clearance"],
                flush=True,
            )
    _, _, items = verify(folder)
    if len(items) == 120:
        write(folder / "review.json", dict(entries=items, formal_credit=0))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("action", choices=["register", "next", "review"])
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--lock", type=Path)
    cli.add_argument("--batch-size", type=int, default=3)
    args = cli.parse_args()
    folder = args.directory.resolve()
    require(ROOT / "artifacts/runs" in folder.parents, "independent run directory required")
    if args.action == "review":
        _, _, items = verify(folder)
        if len(items) == 120:
            require(
                read(folder / "review.json") == dict(entries=items, formal_credit=0),
                "summary differs",
            )
        print("verified", len(items), "unrun", 120 - len(items))
        return
    require(
        args.lock and os.geteuid() != 0 and 1 <= args.batch_size <= 24,
        "ordinary user, lock and bounded batch required",
    )
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    with args.lock.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.action == "register":
            plan = dict(
                registration(folder), run_id=uuid4().hex, visibility=ablation.visibility_proof()
            )
            folder.mkdir(parents=True)
            write(folder / "study_manifest.json", plan)
            write(
                folder / "registration.json",
                dict(sha256=ablation.digest(folder / "study_manifest.json")),
            )
            print("registered", len(plan["matrix"]), read(folder / "registration.json"))
        else:
            advance(folder, args.batch_size)


if __name__ == "__main__":
    main()
