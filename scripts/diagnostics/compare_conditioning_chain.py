#!/usr/bin/env python3
"""Offline comparison of the paired seven-axis cost screen. No planner dispatch."""
import argparse
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
import re

SLOTS = [10, 11, 12, 76, 77, 78]
TRACE = re.compile(
    r"SOFT_COST_V1 accelerated=(\d+) checks=(\d+) mismatches=(\d+) max_relative_error=([^\s\x1b]+)"
)
TREE = re.compile(
    r"\[RRTstarkConfigDefault\]: Created (\d+) new states\. Checked \d+ rewire options\. (\d+) goal states in tree\."
)


def require(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def profile(log, reports, fast):
    markers = TRACE.findall(log)
    trees = TREE.findall(log)
    require(0 < len(reports) <= 3 and len(trees) == len(reports), "missing stage tree")
    require(
        log.count("SOFT_COST_V1") == len(markers) == (len(reports) if fast else 0),
        "kernel marker mismatch",
    )
    rows = []
    for i, r in enumerate(reports):
        calls = r["search_cost_evaluations"]
        ns = r["objective_elapsed_ns"]
        require(
            r["objective_enabled"] is True
            and r["hard_constraints"] is False
            and r["single_copy_evaluation"] is False
            and r["adaptive_cost_integration"] is False
            and r["metric_cache_capacity"] == 0
            and r["metric_invalid_inputs"] == 0
            and type(calls) is int
            and calls > 0
            and type(ns) is int
            and ns > 0,
            "different cost mode or incomplete timing",
        )
        accelerated = checks = 0
        error = None
        if fast:
            accelerated, checks, bad = map(int, markers[i][:3])
            error = float(markers[i][3])
            require(
                0 < accelerated <= calls
                and checks == 1 + accelerated // 256
                and bad == 0
                and isfinite(error)
                and 0 <= error <= 1e-8,
                "kernel parity or counters",
            )
        states, goals = map(int, trees[i])
        rows.append(
            dict(
                stage=i + 1,
                calls=calls,
                objective_ns=ns,
                ns_per_call=ns / calls,
                new_states=states,
                goal_states=goals,
                solve_s=r["solve_wall_time_s"],
                exact=r["success"] and not r["approximate_solution"],
                accelerated=accelerated,
                checks=checks,
                max_relative_error=error,
            )
        )
    return rows


def capture(folder, fast):
    plan = read(folder / "study_manifest.json")
    outcome = read(folder / "review.json")
    require(
        plan["original_indices"] == SLOTS
        and plan["development_subset"] is True
        and plan["protocol"]["planning_budget_s"] == 3.0
        and plan["selected_trials"] == 6
        and outcome["plan_only"] is True
        and outcome["formal_credit"] == 0
        and [r["original"] for r in outcome["outcomes"]] == SLOTS,
        "wrong screen",
    )
    root = folder.parents[2]
    cfg = (root / "build/panda_manipulation_cpp/CMakeCache.txt").read_text().splitlines()
    require(
        ("PANDA_FAST_SOFT_COST:BOOL=" + ("ON" if fast else "OFF")) in cfg
        and "CMAKE_BUILD_TYPE:STRING=Release" in cfg,
        "build mismatch",
    )
    plugin = root / "install/panda_manipulation_cpp/lib/libconditioned_ompl_planner.so"
    require(
        digest(plugin) == plan["runtime"]["installed"]["conditioned_ompl_planner"],
        "changed library",
    )
    entries = []
    for i, record in enumerate(outcome["outcomes"], 1):
        slot = folder / "slots" / f"{i:03d}.terminal.json"
        receipt = read(slot)
        base = folder / f"trial_{i:03d}"
        require(
            receipt["start"]["index"] == i
            and receipt["start"]["trial"] == plan["matrix"][i - 1]
            and all(
                receipt[k] is False for k in ("forced_cleanup", "interrupted", "worker_timeout")
            )
            and receipt["worker_exit"] == (0 if record["solved"] else 1),
            "incomplete worker",
        )
        hashes = receipt["artifacts"]["capture"]
        for file in (
            "manifest.json",
            "model_inputs.json",
            "launch.log",
            "result.json",
            "launch_owner.json",
        ):
            require(digest(base / file) == hashes[file], "changed " + file)
        data = read(base / "result.json")
        task = data["task_result"]
        manifest = read(base / "manifest.json")
        mode = ("objective", "upstream", "control")[(i - 1) % 3]
        require(
            data["passed"] is record["solved"]
            and hashes["launch.log"] == record["log_sha256"]
            and task["final_state"] == ("SUCCESS" if record["solved"] else "FAILED")
            and manifest["source_commit"] == plan["source_commit"]
            and manifest["seed"] == record["seed"] == (71 if i <= 3 else 42)
            and manifest["mode"] == record["mode"] == mode
            and task["planner_id"] == "RRTstarkConfigDefault",
            "different case",
        )
        entry = dict(record, slot_sha256=digest(slot), model_sha256=hashes["model_inputs.json"])
        if mode == "objective":
            entry["stages"] = profile((base / "launch.log").read_text(), data["reports"], fast)
            if record["solved"]:
                entry["path_quality"] = {
                    k: task[k]
                    for k in (
                        "conditioning_integrated_cost",
                        "conditioning_joint_path_length_l2_rad",
                        "conditioning_min_joint_margin",
                        "minimum_clearance_m",
                        "integrated_squared_acceleration_rad2_s3",
                    )
                }
        entries.append(entry)
    return plan, entries


def compare(default, fast):
    a, base = capture(default, False)
    b, candidate = capture(fast, True)
    for field in ("source_commit", "source_sha256", "protocol_sha256", "matrix", "driver_sha256"):
        require(a[field] == b[field], "unmatched " + field)
    require(a["runtime"]["dependencies"] == b["runtime"]["dependencies"], "dependencies")
    hashes = [p["runtime"]["installed"]["conditioned_ompl_planner"] for p in (a, b)]
    require(hashes[0] != hashes[1], "same plugin")
    pairs = []
    for left, right in zip(base, candidate, strict=True):
        require(left["model_sha256"] == right["model_sha256"], "model mismatch")
        if left["mode"] != "objective":
            continue
        stage = 3 if left["original"] == 10 else 2
        if min(len(left["stages"]), len(right["stages"])) < stage:
            pairs.append(dict(original=left["original"], stage=stage, comparison="not reached"))
            continue
        ref = left["stages"][stage - 1]
        new = right["stages"][stage - 1]
        pairs.append(
            dict(
                original=left["original"],
                stage=stage,
                call_time_reduction=1 - new["ns_per_call"] / ref["ns_per_call"],
                new_states=[ref["new_states"], new["new_states"]],
            )
        )
    return dict(
        commit=a["source_commit"],
        budget_s=3,
        formal_credit=0,
        plugin_sha256=hashes,
        paired_stages=pairs,
        default=base,
        fast=candidate,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("baseline", type=Path)
    cli.add_argument("experiment", type=Path)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    report = compare(args.baseline.resolve(), args.experiment.resolve())
    payload = json.dumps(report, sort_keys=True, indent=2, allow_nan=False)
    if args.output:
        with args.output.open("x", encoding="utf8") as stream:
            stream.write(payload + "\n")
    else:
        print(payload)
