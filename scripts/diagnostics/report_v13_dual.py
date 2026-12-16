#!/usr/bin/env python3
"""Evaluate four matched planners with disjoint solve and cost references."""
from pathlib import Path
import argparse
import json
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.report_v13_holdout import (
    ARMS,
    paired,
    require,
    first_solution_statistics,
    score,
    trial_intervals,
)
from diagnostics.report_v13_split import CRITERIA as BASE, decide as cost_decision
from panda_manipulation.conditioning_fixtures import dual_case

STANDARD = ("RRTConnectkConfigDefault", "upstream")
LABELS = {**ARMS, STANDARD: "standard"}
ORDER = ("upstream", "accelerated", "standard", "staged")
NATIVE_MODEL = "5f1585c238c8950dea7c216544d749fef6b7d6e35c097fde4a7fb092a000de4c"
CRITERIA = dict(
    BASE,
    solve_reference="upstream",
    quality_reference="standard",
    reference_model=NATIVE_MODEL,
    ordered_methods=list(ORDER),
)


def groups(entries, block):
    require(block in (0, 1) and len(entries) == 160, "require complete independent quartets")
    rows = []
    for i in range(40):
        name, _, scene, seed = dual_case(block * 40 + i)
        quartet = {}
        for j, r in enumerate(entries[4 * i : 4 * i + 4]):
            label = LABELS[r["planner"], r["mode"]]
            require(
                r["task"] == name
                and r["seed"] == seed
                and label == ORDER[(i + j) % 4]
                and type(r["solved"]) is bool,
                "unexpected dual trial",
            )
            if label == "standard":
                require(
                    r["native_model_sha256"] == NATIVE_MODEL,
                    "different stock planner configuration",
                )
            if r["solved"]:
                require(
                    0 < r["cost"] < float("inf") and len(r["final_stages"]) == 3,
                    "missing final trajectory",
                )
                if scene == "barrier":
                    require(
                        0 <= r["clearance"] < float("inf")
                        and r["quality"] is (r["clearance"] >= 0.005),
                        "inconsistent clearance",
                    )
                if label == "staged":
                    require(
                        len(r["stages"]) == len(r["solve_s"]) == 3
                        and all(
                            0 <= s["first_s"] <= s["search_s"] <= t + 1e-6 <= 3.000001
                            for s, t in zip(r["stages"], r["solve_s"], strict=True)
                        ),
                        "stage overrun",
                    )
            quartet[label] = r
        rows.append(quartet)
    return rows


def quality_view(rows):
    # Reuse the frozen paired cost calculation, with only stock RRTConnect as reference.
    return [dict(t, upstream=t["standard"]) for t in rows]


def dual_decision(rows, allow_extension):
    solve = paired(rows)
    costs = cost_decision(quality_view(rows))
    gates = costs["gates"].copy()
    gates["solve_rate"] = solve["solve_difference"] >= -CRITERIA["max_solve_loss"]
    gates["solve_interval"] = solve["paired_score95"][0] >= -CRITERIA["max_solve_loss"]
    passed = all(gates.values())
    point = all(gates[k] for k in ("solve_rate", "clearance", "barrier_cost", "free_cost"))
    return dict(
        inputs=len(rows),
        passed=passed,
        gates=gates,
        solve_vs_rrtstar={
            k: solve[k] for k in ("wins", "losses", "solve_difference", "paired_score95")
        },
        cost_vs_rrtconnect=costs["paired_by_scene"],
        extension_eligible=allow_extension and point and not passed,
    )


def summarize_dual(primary, reserve=None):
    rows = groups(primary, 0)
    blocks = [dual_decision(rows, True)]
    if reserve is not None:
        require(blocks[0]["extension_eligible"], "unauthorized extension")
        extra = groups(reserve, 1)
        blocks.append(dual_decision(extra, False))
        rows += extra
    require(len({r["log_sha256"] for g in rows for r in g.values()}) == 4 * len(rows), "reused log")
    stats = trial_intervals(rows)["arms"]
    quality = trial_intervals(quality_view(rows))
    stats["standard"] = quality["arms"]["upstream"]
    for method in ORDER:
        arm = [g[method] for g in rows]
        solved = sum(r["solved"] for r in arm)
        barriers = [r for r in arm if r["task"].endswith("_barrier") and r["solved"]]
        stats[method].update(
            solved=solved,
            solved_wilson95=score(solved, len(arm)),
            solved_barriers=len(barriers),
            low_clearance=sum(not r["quality"] for r in barriers),
            **first_solution_statistics(arm)
        )
    return dict(
        criteria=CRITERIA,
        blocks=blocks,
        overall=dual_decision(rows, reserve is None),
        arms=stats,
        staged_minus_standard=quality["candidate_minus_upstream"]["staged"],
    )


if __name__ == "__main__":
    from diagnostics.run_v13_holdout import complete_dual, write

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory", type=Path)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    root = args.directory.resolve()
    result = summarize_dual(
        complete_dual(root / "primary"),
        complete_dual(root / "reserve") if (root / "reserve").exists() else None,
    )
    if args.output:
        write(args.output, result)
    print(json.dumps(result["overall"], allow_nan=False))
