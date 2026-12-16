#!/usr/bin/env python3
"""Matched plan-only diagnostic for the two historical RRT* failures."""
import argparse
import fcntl
from math import isfinite
import os
from pathlib import Path
import re
import sys
from uuid import uuid4

ROOT = Path.cwd().resolve()
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics.run_paired_planning_subset import snapshot, ablation, read, write, require
from diagnostics.compare_conditioning_chain import TRACE
from diagnostics.final_stage_metrics import final_stages, rrtstar_stages

CONNECT = "RRTConnectkConfigDefault"
STAR = "RRTstarkConfigDefault"
METHODS = [("upstream", STAR), ("objective", STAR), ("control", CONNECT), ("objective", CONNECT)]
STAGE = re.compile(
    r"FEASIBLE_FIRST_V1 refine=(\d) first_s=([\d.]+) total_s=([\d.]+) attempts=(\d+) accepted=(\d+) initial=([\deE+.-]+) final=([\deE+.-]+)"
)


DUAL_METHODS = [METHODS[0], METHODS[1], ("upstream", CONNECT), METHODS[3]]


def native_connect(log, task, manifest, reports):
    """Verify stock plugin selection and collect native search times."""
    import json

    command = manifest["command"]
    require(
        manifest["mode"] == "upstream"
        and not reports
        and all(
            command.count(f"{name}:={value}") == 1
            for name, value in (
                ("planner_id", CONNECT),
                ("conditioned_ompl", "false"),
                ("conditioning_objective", "false"),
                ("planner_range", "0.0"),
                ("planner_goal_bias", "-1.0"),
                ("planner_objective", "path_length"),
            )
        ),
        "nonstandard RRTConnect request",
    )
    require(
        not any(
            tag in log
            for tag in (
                "FEASIBLE_FIRST_V1",
                "SOFT_COST_V1",
                "BOUNDED_SEED_V1",
                "WORLD_MARGIN_V1",
                "RRTSTAR_CLOCK_V1",
                "STAGED_ARCH_V1",
                "STAGED_L2_V1",
            )
        ),
        "custom planner in reference",
    )
    calls = task["planner_interface_wall_time_s"]
    successes = task["planner_interface_call_success"]
    marker = "CONNECT_CLOCK_V1 "
    clocks = [
        json.loads(re.sub(r"\x1b\[[0-9;]*m", "", l.partition(marker)[2]))
        for l in log.splitlines()
        if marker in l
    ]
    require(
        1 <= len(calls) <= 3
        and len(calls)
        == len(clocks)
        == len(successes)
        == log.count(marker.strip())
        == log.count("will use planner 'geometric::RRTConnect'")
        and (task["final_state"] != "SUCCESS" or (len(calls) == 3 and all(successes))),
        "missing native RRTConnect evidence",
    )
    items = []
    for t, dt, ok in zip(clocks, calls, successes, strict=True):
        require(
            t.get("valid") is True
            and type(t["search_s"]) in (int, float)
            and 0 <= t["search_s"] <= dt + 1e-6
            and isfinite(dt)
            and type(ok) is bool
            and type(t["approximate"]) is bool
            and not (ok and t["approximate"]),
            "invalid native RRTConnect interval",
        )
        items.append(
            dict(
                first_s=t["search_s"] if ok else None,
                search_s=t["search_s"],
                approximate=t["approximate"],
                interface_success=ok,
            )
        )
    return items


def design(folder, order, dual=False):
    cfg = (ROOT / "build/panda_manipulation_cpp/CMakeCache.txt").read_text().splitlines()
    for flag in (
        "PANDA_FEASIBLE_FIRST:BOOL=ON",
        "PANDA_FAST_SOFT_COST:BOOL=ON",
        "CMAKE_BUILD_TYPE:STRING=Release",
    ):
        require(flag in cfg, "wrong build: " + flag)
    base = snapshot(folder)
    require(base["protocol"]["planning_budget_s"] == 3.0, "stage budget changed")
    trials = []
    for idx in [0, 3]:
        for mode, planner in DUAL_METHODS if dual else METHODS:
            if order == "pilot" and (idx != 3 or (mode, planner) != METHODS[-1]):
                continue
            trials.append(dict(base["matrix"][idx], planner=planner, mode=mode))
    if order == "reverse":
        trials.reverse()
    base.pop("original_indices")
    return dict(
        base,
        matrix=trials,
        selected_trials=len(trials),
        screen="feasible_dual_v1" if dual else "feasible_first_v1",
        order=order,
        screen_driver_sha256=ablation.digest(Path(__file__)),
        clock_sha256=ablation.digest(
            ROOT / "src/panda_manipulation_cpp/include/panda_manipulation_cpp/rrtstar_clock.hpp"
        ),
        stage_reader_sha256=ablation.digest(Path(__file__).with_name("final_stage_metrics.py")),
    )


def check_trace(text, reports, refine, solved):
    found = STAGE.findall(text)
    require(text.count("FEASIBLE_FIRST_V1") == len(found), "malformed stage marker")
    require(
        len(found) == len(reports) == 3 if solved else len(found) <= len(reports) <= 3,
        "missing planner diagnostics",
    )
    rows = []
    for fields, report in zip(found, reports):
        flag, first, total, attempts, accepted, initial, final = fields
        first, total, initial, final = map(float, (first, total, initial, final))
        attempts, accepted = map(int, (attempts, accepted))
        require(
            int(flag) == int(refine)
            and 0 <= first <= total <= 3.0
            and 0 <= accepted <= attempts <= 256
            and 0 <= final <= initial
            and isfinite(initial),
            "stage budget or cost",
        )
        require(
            (
                (initial > 0 and final > 0)
                if refine
                else (attempts == accepted == initial == final == 0)
            ),
            "wrong refinement mode",
        )
        if solved:
            require(
                report["success"]
                and report["solution_available"]
                and not report["approximate_solution"]
                and total <= report["solve_wall_time_s"] + 1e-6 <= 3.000001,
                "unverified exact result or stage overrun",
            )
        rows.append(
            dict(
                first_s=first,
                search_s=total,
                attempts=attempts,
                accepted=accepted,
                initial=initial,
                final=final,
            )
        )
    return rows


def review(folder):
    plan = read(folder / "study_manifest.json")
    require(
        {k: v for k, v in plan.items() if k not in ("visibility", "run_id")}
        == design(folder, plan["order"], plan["screen"] == "feasible_dual_v1"),
        "runtime or inputs changed",
    )
    receipts, pending = ablation.existing_slots(folder, plan)
    require(pending is None and len(receipts) == plan["selected_trials"], "incomplete screen")
    entries = audit_rows(folder, plan, receipts)
    return dict(
        commit=plan["source_commit"],
        order=plan["order"],
        formal_credit=0,
        plan_sha256=ablation.digest(folder / "study_manifest.json"),
        entries=entries,
    )


def audit_rows(folder, plan, receipts):
    rows = ablation.study_rows(folder, plan, receipts)
    entries = []
    identities = {}
    require(len(rows) == len(receipts) <= len(plan["matrix"]), "wrong prefix length")
    for n, (trial, row) in enumerate(zip(plan["matrix"][: len(rows)], rows, strict=True), 1):
        path = folder / f"trial_{n:03d}"
        require(
            not row["evidence_errors"] and not row["native_fault"] and not row["worker_timeout"],
            f"capture fault at {n}",
        )
        data = read(path / "result.json")
        manifest = read(path / "manifest.json")
        task = data["task_result"]
        fingerprint = ablation.paired_fingerprint(manifest, data)
        key = trial["task"]["id"]
        require(
            identities.setdefault(key, fingerprint) == fingerprint, "non-identical problem inputs"
        )
        solved = row["plan_passed"]
        require(
            task["final_state"] == ("SUCCESS" if solved else "FAILED")
            and task["planner_id"] == trial["planner"],
            "terminal or planner mismatch",
        )
        log = (path / "launch.log").read_text()
        reports = data["reports"]
        objective = trial["mode"] == "objective"
        connect = trial["planner"] == CONNECT
        if objective:
            markers = TRACE.findall(log)
            require(
                len(markers) == log.count("SOFT_COST_V1") == len(reports) > 0,
                "no acceleration witness",
            )
            for m, r in zip(markers, reports, strict=True):
                count, checks, failures = map(int, m[:3])
                require(
                    0 < count <= r["search_cost_evaluations"]
                    and checks == count // 256 + 1
                    and failures == 0
                    and 0 <= float(m[3]) <= 1e-8,
                    "numerical parity failure",
                )
        if not connect:
            require("FEASIBLE_FIRST_V1" not in log, "unexpected solver")
        entry = dict(
            planner=trial["planner"],
            mode=trial["mode"],
            task=key,
            seed=trial["seed"],
            solved=solved,
            reason=row["reason"].strip(),
            log_sha256=ablation.digest(path / "launch.log"),
            solve_s=[r["solve_wall_time_s"] for r in reports],
            planning_interface_s=row["planner_interface_total_s"],
            cost=row["conditioning_integrated_cost"],
            final_stages=final_stages(log, task),
            length=row["conditioning_joint_path_length_l2_rad"],
            clearance=row["minimum_clearance_m"],
            quality=row["quality_clearance_passed"],
        )
        if connect and trial["mode"] == "upstream":
            entry["stages"] = native_connect(log, task, manifest, reports)
            entry["native_model_sha256"] = data["model_inputs"]["sha256"]
        elif connect:
            require("RRTSTAR_CLOCK_V1" not in log, "unexpected RRT* events")
            entry["stages"] = check_trace(log, reports, objective, solved)
            # A failed call can return before the successful seed marker.
            # Retain its report without fabricating either timing endpoint.
            entry["untimed_calls"] = [
                dict(
                    approximate=r["approximate_solution"],
                    available=r["solution_available"],
                    solver_wall_s=r["solve_wall_time_s"],
                )
                for r in reports[len(entry["stages"]) :]
            ]
            ranges = re.findall(r"BOUNDED_SEED_V1 range=([\d.]+)", log)
            require(
                len(ranges) == len(reports) > 0 and all(float(v) == 0.35 for v in ranges),
                "unconfirmed RRTConnect range",
            )
            entry["extension_range"] = 0.35
            margins = re.findall(r"WORLD_MARGIN_V1 checks=(\d+) rejected=(\d+)", log)
            require(
                len(margins) == len(reports)
                and all(0 <= int(rejected) <= int(count) for count, rejected in margins),
                "missing clearance counters",
            )
            if solved and trial["task"]["scene_profile"] == "barrier":
                require(all(int(count) > 0 for count, _ in margins), "missing world checks")
            entry["clearance_checks"] = [int(count) for count, _ in margins]
        else:
            entry["stages"] = rrtstar_stages(log, task, reports)
        entry["timeout_codes"] = log.count("failed with error code TIMED_OUT")
        entry["margin"] = row["conditioning_min_joint_margin"]
        entry["squared_acceleration"] = row["integrated_squared_acceleration_rad2_s3"]
        entry["max_joint_step"] = row["conditioning_max_joint_step_rad"]
        entries.append(entry)
    return entries


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--execute", choices=["pilot", "forward", "reverse"])
    cli.add_argument("--lock", type=Path)
    cli.add_argument("--dual", action="store_true")
    args = cli.parse_args()
    folder = args.directory.resolve()
    require(
        (ROOT / "artifacts/runs") in folder.parents, "independent development directory required"
    )
    if args.execute:
        require(os.geteuid() != 0 and args.lock, "ordinary user and shared lock required")
        with args.lock.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
            plan = dict(
                design(folder, args.execute, args.dual),
                run_id=uuid4().hex,
                visibility=ablation.visibility_proof(),
            )
            folder.mkdir(parents=True)
            write(folder / "study_manifest.json", plan)
            ablation.execute_study(folder, plan, None)
            write(folder / "review.json", review(folder))
    result = review(folder)
    require(result == read(folder / "review.json"), "replay differs")
    for r in result["entries"]:
        print(r["task"], r["planner"], r["mode"], r["solved"], r["cost"], r["clearance"])


if __name__ == "__main__":
    main()
