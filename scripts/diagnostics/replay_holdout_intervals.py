#!/usr/bin/env python3
"""Read-only replay of the registered trios plus descriptive intervals."""
import csv
from hashlib import sha256
import json
from pathlib import Path

from report_v13_holdout import ARMS, require, paired, trial_intervals, first_solution_statistics

ARCHIVE = Path(__file__).resolve().parents[2] / "docs/releases/v1.3-holdout"
TRIAL_HASH = "32d743e3d5016bbfe01eaab49be13c9368abfb218e154c79e8bd49d434c1119b"
SUMMARY_HASH = "a35029e378c92853a8ba4d31ab032f7a8cd11d95ee26016cdd3f5465f12bcfbc"


def number(text):
    return float(text) if text else None


def restore(r):
    method = r["method"]
    planner, mode = next(key for key, name in ARMS.items() if name == method)
    first = r["first_exact_s"].split("|") if r["first_exact_s"] else []
    require(len(first) == (3 if method == "staged" else 0), "changed timing coverage")
    times = r["solver_s"].split("|") if first else []
    # RRT* solver totals from this run do not identify first solution times.
    return dict(
        planner=planner,
        mode=mode,
        task=r["case"],
        seed=int(r["seed"]),
        solved=r["solved"] == "True",
        reason=r["stage"],
        timeout_codes=int(r["timeout"] == "True"),
        log_sha256=r["log_sha256"],
        quality=r["clearance_pass"] == "True",
        length=number(r["length_rad"]),
        cost=number(r["cost"]),
        margin=number(r["min_joint_margin"]),
        clearance=number(r["clearance_m"]),
        squared_acceleration=number(r["squared_acceleration"]),
        planning_interface_s=number(r["interface_s"]),
        stages=[
            dict(first_s=float(a), search_s=float(b)) for a, b in zip(first, times, strict=True)
        ],
    )


def replay(directory=ARCHIVE):
    csv_path = directory / "trials.csv"
    original = (directory / "summary.json").read_bytes()
    require(
        sha256(csv_path.read_bytes()).hexdigest() == TRIAL_HASH
        and sha256(original).hexdigest() == SUMMARY_HASH,
        "changed original evidence",
    )
    reference = json.loads(original)
    with csv_path.open(encoding="utf-8") as f:
        entries = [restore(r) for r in csv.DictReader(f)]
    # Use the registered input order for paired resampling.
    by_case = {}
    for row in entries:
        key = (row["task"], row["seed"])
        trio = by_case.setdefault(key, {})
        method = ARMS[row["planner"], row["mode"]]
        require(method not in trio, "duplicate method")
        trio[method] = row
    trios = list(by_case.values())
    require(len(trios) == 40 and all(len(t) == 3 for t in trios), "incomplete trios")
    require(paired(trios) == reference["paired"], "original pairs changed")
    extra = trial_intervals(trios)
    for name in ARMS.values():
        rows = [t[name] for t in trios]
        stats = first_solution_statistics(rows)
        barriers = [r for r in rows if r["solved"] and r["clearance"] is not None]
        stats.update(
            solved=sum(r["solved"] for r in rows),
            attempts=len(rows),
            timeout_trials=sum(r["timeout_codes"] > 0 for r in rows),
            solved_barriers=len(barriers),
            low_clearance=sum(not r["quality"] for r in barriers),
        )
        original_arm = reference["arms"][name]
        for key in (
            "solved",
            "attempts",
            "timeout_trials",
            "solved_barriers",
            "low_clearance",
            "first_exact_s",
        ):
            require(stats[key] == original_arm[key], f"changed {key} for {name}")
        extra["arms"][name]["first_exact_s"] = stats["first_exact_s"]
        extra["arms"][name]["first_exact_median_task_bootstrap95"] = stats[
            "first_exact_median_task_bootstrap95"
        ]
    return dict(
        scope="Post-study descriptive intervals only. Frozen decision unchanged.",
        trial_sha256=TRIAL_HASH,
        summary_sha256=SUMMARY_HASH,
        registered_gates=reference["gates"],
        passed=reference["passed"],
        **extra,
    )


if __name__ == "__main__":
    print(json.dumps(replay(), sort_keys=True, allow_nan=False, indent=2))
