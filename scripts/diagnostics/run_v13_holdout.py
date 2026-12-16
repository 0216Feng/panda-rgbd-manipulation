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
    review as review_screen,
    audit_rows,
    ablation,
    read,
    write,
    require,
    METHODS,
    DUAL_METHODS,
)
from panda_manipulation.conditioning_fixtures import v13_case, joint_fixture, split_case, dual_case


def cases(generator=v13_case, offset=0):
    rows = []
    modes = DUAL_METHODS if generator is dual_case else [METHODS[0], METHODS[1], METHODS[3]]
    for i in range(40):
        key, base, scene, seed = generator(offset + i)
        task = dict(id=key, joint_fixture=key, scene_profile=scene)
        rotate = i % len(modes)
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


def screen_receipts(root):
    # Rebuild the two development screens from original files, not a hand-edited verdict.
    proofs = {}
    for order in ("forward", "reverse"):
        path = root / order
        report = review_screen(path)
        require(
            report == read(path / "review.json") and report["order"] == order,
            "unverified development screen",
        )
        staged = [
            r
            for r in report["entries"]
            if r["planner"] == METHODS[3][1] and r["mode"] == METHODS[3][0]
        ]
        require(
            len(staged) == 2
            and {r["task"] for r in staged} == {"baseline_free", "wide_barrier"}
            and all(r["solved"] and len(r["stages"]) == 3 for r in staged)
            and all(r["quality"] for r in staged if r["task"] == "wide_barrier"),
            "development counterexamples not closed",
        )
        proofs[order] = ablation.digest(path / "review.json")
    return proofs


def complete_split(folder):
    plan, _, rows = verify(folder)
    require(
        plan["screen"] == "v13_split_01"
        and len(rows) == 120
        and read(folder / "review.json") == dict(entries=rows, formal_credit=0),
        "incomplete or mismatched split evidence",
    )
    return rows


def split_registration(folder):
    from diagnostics.report_v13_split import CRITERIA, summarize_split

    require(folder.name in ("primary", "reserve"), "expected primary or reserve directory")
    proofs = screen_receipts(folder.parent)
    block = int(folder.name == "reserve")
    if block:
        primary = folder.parent / "primary"
        require(
            summarize_split(complete_split(primary))["overall"]["extension_eligible"],
            "reserve block not eligible",
        )
        proofs["primary"] = ablation.digest(primary / "review.json")
    rows = cases(split_case, 40 * block)
    targets = {r["task"]["id"]: joint_fixture(r["task"]["id"]) for r in rows}
    require(len(targets) == 40 and len(rows) == 120, "incomplete split design")
    return dict(
        design(folder, "forward"),
        order="rotating",
        screen="v13_split_01",
        block=block,
        prerequisites=proofs,
        matrix=rows,
        targets=targets,
        mode_order="upstream, accelerated, staged",
        selected_trials=len(rows),
        holdout_driver_sha256=ablation.digest(Path(__file__)),
        decision_sha256=ablation.digest(Path(__file__).with_name("report_v13_split.py")),
        statistics_sha256=ablation.digest(Path(__file__).with_name("report_v13_holdout.py")),
        criteria=CRITERIA,
    )


def complete_dual(folder):
    plan, _, rows = verify(folder)
    require(
        plan["screen"] == "v13_dual_01"
        and len(rows) == 160
        and read(folder / "review.json") == dict(entries=rows, formal_credit=0),
        "incomplete or mismatched dual evidence",
    )
    return rows


def dual_registration(folder):
    from diagnostics.report_v13_dual import CRITERIA, summarize_dual, NATIVE_MODEL

    require(folder.name in ("primary", "reserve"), "expected primary or reserve directory")
    proofs = screen_receipts(folder.parent)
    for order in ("forward", "reverse"):
        screen = folder.parent / order
        native = [r for r in read(screen / "review.json")["entries"] if "native_model_sha256" in r]
        require(
            len(native) == 2 and all(r["native_model_sha256"] == NATIVE_MODEL for r in native),
            "missing stock RRTConnect controls",
        )
    block = int(folder.name == "reserve")
    if block:
        primary = folder.parent / "primary"
        require(
            summarize_dual(complete_dual(primary))["overall"]["extension_eligible"],
            "reserve block not eligible",
        )
        proofs["primary"] = ablation.digest(primary / "review.json")
    rows = cases(dual_case, 40 * block)
    targets = {r["task"]["id"]: joint_fixture(r["task"]["id"]) for r in rows}
    require(len(targets) == 40 and len(rows) == 160, "incomplete dual design")
    return dict(
        design(folder, "forward", True),
        order="rotating",
        screen="v13_dual_01",
        block=block,
        prerequisites=proofs,
        matrix=rows,
        targets=targets,
        mode_order=", ".join(CRITERIA["ordered_methods"]),
        selected_trials=len(rows),
        holdout_driver_sha256=ablation.digest(Path(__file__)),
        decision_sha256=ablation.digest(Path(__file__).with_name("report_v13_dual.py")),
        scene_statistics_sha256=ablation.digest(Path(__file__).with_name("report_v13_split.py")),
        statistics_sha256=ablation.digest(Path(__file__).with_name("report_v13_holdout.py")),
        criteria=CRITERIA,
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
        == (
            dual_registration(folder)
            if plan["screen"] == "v13_dual_01"
            else (
                split_registration(folder)
                if plan["screen"] == "v13_split_01"
                else registration(folder)
            )
        ),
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
    if len(items) == plan["selected_trials"]:
        write(folder / "review.json", dict(entries=items, formal_credit=0))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("action", choices=["register", "next", "review"])
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--lock", type=Path)
    protocols = cli.add_mutually_exclusive_group()
    protocols.add_argument("--dual", action="store_true")
    protocols.add_argument(
        "--split", action="store_true", help="register the independent stratified protocol"
    )
    cli.add_argument("--batch-size", type=int, default=3)
    args = cli.parse_args()
    folder = args.directory.resolve()
    require(ROOT / "artifacts/runs" in folder.parents, "independent run directory required")
    if args.action == "review":
        plan, _, items = verify(folder)
        if len(items) == plan["selected_trials"]:
            require(
                read(folder / "review.json") == dict(entries=items, formal_credit=0),
                "summary differs",
            )
        print("verified", len(items), "unrun", plan["selected_trials"] - len(items))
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
                (
                    dual_registration(folder)
                    if args.dual
                    else split_registration(folder) if args.split else registration(folder)
                ),
                run_id=uuid4().hex,
                visibility=ablation.visibility_proof(),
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
