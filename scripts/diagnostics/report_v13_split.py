#!/usr/bin/env python3
"""Prospective, scene-stratified v1.3 decision. Keep the original pooled verdict intact."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.report_v13_holdout import (
    ARMS,
    first_solution_statistics,
    paired,
    require,
    score,
    trial_intervals,
)
from panda_manipulation.conditioning_fixtures import split_case

CRITERIA = dict(
    min_barrier_pairs=20,
    min_barrier_gain=0.05,
    min_free_gain=-0.01,
    max_solve_loss=0.05,
    min_clearance_m=0.005,
    stage_budget_s=3.0,
    bootstrap_seed=13013,
    bootstrap_draws=10000,
    extension="one independent 40-input block only when both medians, solve rate and clearance pass but precision or barrier count is insufficient",
)


def trios(records, block):
    require(block in (0, 1) and len(records) == 120, "incomplete split block")
    seen = set()
    result = []
    for i in range(40):
        key, _, scene, seed = split_case(40 * block + i)
        trio = {}
        for r in records[3 * i : 3 * i + 3]:
            name = ARMS[r["planner"], r["mode"]]
            require(
                r["task"] == key
                and r["seed"] == seed
                and name not in trio
                and type(r["solved"]) is bool
                and r["log_sha256"] not in seen,
                "duplicate or unregistered split trial",
            )
            seen.add(r["log_sha256"])
            if r["solved"]:
                require(
                    type(r["cost"]) in (float, int) and 0 < r["cost"] < float("inf"), "invalid cost"
                )
                if scene == "barrier":
                    require(
                        type(r["clearance"]) in (float, int)
                        and 0 <= r["clearance"] < float("inf")
                        and r["quality"] is (r["clearance"] >= CRITERIA["min_clearance_m"]),
                        "inconsistent clearance",
                    )
                if name == "staged":
                    require(
                        len(r["stages"]) == len(r["solve_s"]) == 3
                        and all(
                            0
                            <= s["first_s"]
                            <= s["search_s"]
                            <= t + 1e-6
                            <= CRITERIA["stage_budget_s"] + 1e-6
                            for s, t in zip(r["stages"], r["solve_s"], strict=True)
                        ),
                        "unverified stage budget",
                    )
            trio[name] = r
        result.append(trio)
    return result


def decide(rows):
    all_pairs = paired(rows)
    scenes = {
        name: paired([t for t in rows if t["upstream"]["task"].endswith("_" + suffix)])
        for name, suffix in (("barrier", "barrier"), ("free", "none"))
    }
    limits = {"barrier": CRITERIA["min_barrier_gain"], "free": CRITERIA["min_free_gain"]}
    gates = dict(
        solve_rate=all_pairs["solve_difference"] >= -CRITERIA["max_solve_loss"],
        clearance=all(
            t["staged"]["quality"]
            for t in rows
            if t["staged"]["solved"] and t["staged"]["task"].endswith("_barrier")
        ),
        barrier_pairs=scenes["barrier"]["gain"]["n"] >= CRITERIA["min_barrier_pairs"],
        solve_interval=all_pairs["paired_score95"][0] >= -CRITERIA["max_solve_loss"],
    )
    for scene, limit in limits.items():
        estimate = scenes[scene]["gain"]["median"]
        interval = scenes[scene]["paired_median_bootstrap95"]
        # Account only for float cancellation at the inclusive 1% and 5% boundaries.
        gates[scene + "_cost"] = estimate is not None and round(estimate, 15) >= limit
        gates[scene + "_interval"] = interval is not None and round(interval[0], 15) >= limit
    passed = all(gates.values())
    point = all(gates[k] for k in ("solve_rate", "clearance", "barrier_cost", "free_cost"))
    return dict(
        inputs=len(rows),
        passed=passed,
        gates=gates,
        paired_by_scene=scenes,
        solve_difference=all_pairs["solve_difference"],
        solve_score95=all_pairs["paired_score95"],
        extension_eligible=len(rows) == 40 and point and not passed,
    )


def summarize_split(primary, reserve=None):
    rows = trios(primary, 0)
    original = decide(rows)
    blocks = [original]
    if reserve is not None:
        require(original["extension_eligible"], "unregistered expansion")
        require(
            not {r["log_sha256"] for r in primary}.intersection(r["log_sha256"] for r in reserve),
            "reused evidence",
        )
        added = trios(reserve, 1)
        blocks.append(decide(added))
        rows += added
    result = decide(rows) if reserve is not None else original
    stats = trial_intervals(rows)
    for name, summary in stats["arms"].items():
        arm = [t[name] for t in rows]
        solved = sum(r["solved"] for r in arm)
        summary.update(
            solved=solved, solved_wilson95=score(solved, len(arm)), **first_solution_statistics(arm)
        )
    return dict(criteria=CRITERIA, blocks=blocks, overall=result, statistics=stats)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    from diagnostics.run_v13_holdout import complete_split, write

    root = args.directory.resolve()
    primary = complete_split(root / "primary")
    reserve = complete_split(root / "reserve") if (root / "reserve").exists() else None
    result = summarize_split(primary, reserve)
    if args.output:
        write(args.output, result)
    print(json.dumps(result["overall"], allow_nan=False, sort_keys=True))
