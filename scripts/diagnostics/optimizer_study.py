"""Frozen matched-input design for the optimizer supplement. No ROS required."""

from pathlib import Path
import sys
import math
import re
from statistics import median

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
from diagnostics.report_v13_holdout import (
    paired,
    score,
    require,
    first_solution_statistics,
    median_interval,
)
from panda_manipulation.conditioning_fixtures import dual_case

METHODS = ("InformedRRTstar", "BITstar", "staged")
BUDGETS = (1, 2, 3)
PROTOCOL = dict(
    version="v13-optimizer-01",
    stage_budgets_s=list(BUDGETS),
    methods=list(METHODS),
    eligibility="supplement to the frozen dual-reference study, never replaces its decision",
    coverage="40 original layouts per budget, all three methods remeasured in rotating order",
    primary_budget=3,
    bitstar_pruning=False,
    # MoveIt adds optimization_objective to the requested planner's own config entry.
    model_hashes={
        "InformedRRTstar": "3ca5b6e4cd32fcda0226c4492c1cd156e88b1f86e5846e38c3bc6cbe343fe058",
        "BITstar": "8a6f2bd3bcde73968e312e7da10844a08aac03901a6148dbdde343d1403f8f1b",
        "staged": "22bb2a082a2e942580310b1f00ae56b7a415a71fbaa8333e5d0dca1473a8d507",
    },
    goal="exact task, final post-adapter cost and minimum clearance",
    resolution=0.0001,
    step_rad=0.01,
    min_clearance_m=0.005,
    minimum_barrier_pairs=20,
    bootstrap_seed=13013,
    bootstrap_draws=10000,
    solve_floor=-0.05,
    barrier_gain=0.05,
    free_gain=-0.01,
)


def matrix(pilot=False):
    cases = (
        [("baseline", "none", 71), ("wide", "barrier", 42)]
        if pilot
        else [(key, scene, seed) for key, _, scene, seed in map(dual_case, range(40))]
    )
    result = []
    for i, (key, scene, seed) in enumerate(cases):
        task = dict(id=key, joint_fixture=key, scene_profile=scene)
        for j in range(3):
            budget = BUDGETS[(i + j) % 3]
            for k in range(3):
                # Counterbalance method position within each budget in the main study.
                name = METHODS[((i if pilot else 2 * i) + j + k) % 3]
                planner = ("RRTConnect" if name == "staged" else name) + "kConfigDefault"
                result.append(
                    dict(
                        task=task,
                        seed=seed,
                        method=name,
                        planner=planner,
                        budget=budget,
                        mode="objective" if name == "staged" else "upstream",
                    )
                )
    return result


TRACE = re.compile(
    r"OPT_REF_V1 algorithm=(\w+) exact=([01]) approx=([01]) first=(-?[0-9.]+) elapsed=([0-9.]+) reports=(\d+) iterations=(\d+)"
)
CONTEXT = re.compile(r"OPT_CONTEXT_V1 name=(\w+) budget=([0-9.]+) resolution=([0-9.]+)")
GOAL = re.compile(r"OPT_GOAL_V1 wait=([0-9.]+) count=(\d+)")


def optimizer_trace(log, trial, task):
    algo = trial["method"]
    clocks = TRACE.findall(log)
    contexts = CONTEXT.findall(log)
    samples = GOAL.findall(log)
    calls = task["planner_interface_wall_time_s"]
    require(
        log.count("OPT_BIT_V1 pruning=0")
        == log.count("OPT_BIT_V1")
        == (len(calls) if algo == "BITstar" else 0)
        and (algo != "BITstar" or "Pruning disconnected" not in log),
        "unexpected graph pruning",
    )
    require(
        algo in METHODS[:2]
        and not any(
            key in log
            for key in (
                "FEASIBLE_FIRST_V1",
                "RRTSTAR_CLOCK_V1",
                "SOFT_COST_V1",
                "OPT_NO_GOAL_V1",
                "Exception caught:",
            )
        ),
        "planner exception, missing goal or implementation mismatch",
    )
    require(
        0 < len(calls) <= 3
        and len(calls)
        == len(clocks)
        == len(contexts)
        == len(samples)
        == log.count("OPT_REF_V1")
        == log.count("OPT_CONTEXT_V1")
        == log.count("OPT_GOAL_V1")
        == log.count("will use planner 'geometric::" + algo + "'"),
        "incomplete optimizer clocks",
    )
    stages = []
    for call, clock, context, goal in zip(calls, clocks, contexts, samples, strict=True):
        name, exact, approx, first, elapsed, reports, iterations = clock
        wait, n = goal
        first, elapsed, wait = map(float, (first, elapsed, wait))
        require(
            name == algo
            and context[0] == trial["planner"]
            and float(context[1]) == trial["budget"]
            and float(context[2]) == PROTOCOL["resolution"]
            and int(n) > 0,
            "unmatched planner configuration",
        )
        require(
            not (exact == approx == "1")
            and 0 <= wait <= elapsed <= call + 1e-6
            and (
                (int(reports) == 0 and first == -1.0)
                or (int(reports) > 0 and wait <= first <= elapsed)
            ),
            "inconsistent solution times",
        )
        stages.append(
            dict(
                exact=exact == "1",
                approximate=approx == "1",
                first_s=first if first >= 0 else None,
                search_s=elapsed,
                updates=int(reports),
                iterations=int(iterations),
                goal_wait_s=wait,
            )
        )
    if task["final_state"] == "SUCCESS":
        require(len(stages) == 3 and all(s["exact"] for s in stages), "non-exact reference")
    return stages


def validate_rows(rows):
    """Check complete balanced order and proof fields without replaying ROS."""
    design = matrix()
    require(len(rows) == len(design), "incomplete optimizer study")
    logs = set()
    receipts = set()
    inputs = {}
    for i, (row, expected) in enumerate(zip(rows, design, strict=True), 1):
        key = expected["task"]["id"]
        method = expected["method"]
        require(
            row["case"] == key
            and row["scene"] == expected["task"]["scene_profile"]
            and row["slot"] == i
            and row["seed"] == expected["seed"]
            and row["budget"] == expected["budget"]
            and row["method"] == method,
            "changed case, method, seed, order or budget",
        )
        require(
            inputs.setdefault(key, row["fingerprint"]) == row["fingerprint"]
            and row["model_sha256"] == PROTOCOL["model_hashes"][method],
            "mismatched problem",
        )
        for field, seen in (("log_sha256", logs), ("receipt_sha256", receipts)):
            require(
                re.fullmatch("[0-9a-f]{64}", row[field]) and row[field] not in seen,
                "duplicate capture",
            )
            seen.add(row[field])
        stages = row["stages"]
        require(
            type(row["solved"]) is bool and 0 < len(stages) == len(row["interface_s"]) <= 3,
            "stage count",
        )
        for stage, call in zip(stages, row["interface_s"], strict=True):
            first = stage["first_s"]
            wall = stage["search_s"]
            require(
                type(call) in (int, float)
                and math.isfinite(call)
                and call >= 0
                and type(stage["exact"]) is bool
                and type(stage["approximate"]) is bool
                and not (stage["exact"] and stage["approximate"]),
                "invalid stage state",
            )
            if wall is None:
                require(method == "staged" and first is None and not row["solved"], "missing clock")
            else:
                require(
                    0 <= wall <= call + 1e-6 and (first is None or 0 <= first <= wall),
                    "timing order",
                )
            if method != "staged":
                require(
                    0 <= stage["goal_wait_s"] <= wall
                    and (first is None or stage["goal_wait_s"] <= first)
                    and (first is None) == (stage["updates"] == 0),
                    "invalid incumbent callback",
                )
        if row["solved"]:
            final = row["final_stages"]
            require(
                len(stages) == len(final) == 3 and all(s["exact"] for s in stages),
                "approximation credited",
            )
            for field, total in (("cost", "cost"), ("length_rad", "length")):
                require(
                    row[total] > 0 and abs(row[total] - sum(s[field] for s in final)) < 0.500001e-6,
                    "wrong final score",
                )
            if row["scene"] == "barrier":
                require(
                    abs(row["clearance"] - min(s["clearance_m"] for s in final)) < 0.500001e-6,
                    "wrong clearance",
                )
            else:
                require(row["clearance"] is None, "unexpected clearance")
        else:
            require(
                row["cost"] is None and row["length"] is None and not row["final_stages"],
                "failed path credited",
            )
    require(len(set(inputs.values())) == 40, "duplicate inputs")


def arm_summary(rows):
    stages = [s for r in rows for s in r["stages"]]
    ok = [r for r in rows if r["solved"]]
    obstacles = [r for r in ok if r["scene"] == "barrier"]
    budget = rows[0]["budget"]

    def timed(stage):
        value = stage.get("solver_wall_s", stage["search_s"])
        return value is not None and value <= budget

    observed = [dict(stages=[s for s in r["stages"] if s["search_s"] is not None]) for r in rows]
    # Count actual solution reports and timeouts independently. A planner may
    # hit its first goal, then fail a post-adapter check.
    stats = first_solution_statistics(observed)
    return dict(
        tasks=len(rows),
        solved=len(ok),
        solved_wilson95=score(len(ok), len(rows)),
        solved_by_budget=sum(all(timed(s) for s in r["stages"]) for r in ok),
        barrier_solved=len(obstacles),
        above_clearance=sum(r["clearance"] >= 0.005 for r in obstacles),
        free_solved=len(ok) - len(obstacles),
        timeout_tasks=sum(r["timeout"] for r in rows),
        approximate_stages=sum(s["approximate"] for s in stages),
        attempted_stages=len(stages),
        budget_overruns=sum(not timed(s) for s in stages),
        exact_without_first_stamp=sum(s["exact"] and s["first_s"] is None for s in stages),
        stage_first_s=stats["first_exact_s"],
        stage_first_median95=stats["first_exact_median_task_bootstrap95"],
        total_interface_s=median_interval([sum(r["interface_s"]) for r in rows]),
        barrier_clearance_m=median_interval([r["clearance"] for r in obstacles]),
        barrier_cost=median_interval([r["cost"] for r in obstacles]),
        free_cost=median_interval([r["cost"] for r in ok if r["scene"] == "none"]),
    )


def comparison(rows, reference):
    pairs = []
    for case in [dual_case(i)[0] for i in range(40)]:
        pair = {r["method"]: r for r in rows if r["case"] == case}
        pairs.append(dict(upstream=pair[reference], staged=pair["staged"]))
    all_stats = paired(pairs)
    scenes = {}
    for scene in ("barrier", "none"):
        group = [p for p in pairs if p["staged"]["scene"] == scene]
        diff = paired(group)
        common = [p for p in group if all(r["solved"] for r in p.values())]
        limit = PROTOCOL["barrier_gain" if scene == "barrier" else "free_gain"]
        ci = diff["paired_median_bootstrap95"]
        quality = [
            p for p in common if scene == "none" or all(r["clearance"] >= 0.005 for r in p.values())
        ]
        eligible = scene != "barrier" or len(common) >= PROTOCOL["minimum_barrier_pairs"]
        scenes[scene] = dict(
            matched=len(common),
            gain=diff["gain"],
            gain_bootstrap95=ci,
            pair_count_sufficient=eligible,
            rate_meets_limit=ci is not None and round(ci[0], 15) >= limit,
            supported=bool(eligible and ci and round(ci[0], 15) >= limit),
            both_clear=median_interval(
                [1 - p["staged"]["cost"] / p["upstream"]["cost"] for p in quality]
            ),
            regressions=[
                p["staged"]["case"] for p in common if p["staged"]["cost"] > p["upstream"]["cost"]
            ],
        )
    return dict(
        solve_difference=all_stats["solve_difference"],
        solve_score95=all_stats["paired_score95"],
        solve_supported=all_stats["paired_score95"][0] >= PROTOCOL["solve_floor"],
        quality=scenes,
    )


def summarize(rows):
    validate_rows(rows)
    result = {}
    for budget in BUDGETS:
        sub = [r for r in rows if r["budget"] == budget]
        result[str(budget)] = dict(
            methods={m: arm_summary([r for r in sub if r["method"] == m]) for m in METHODS},
            against={m: comparison(sub, m) for m in METHODS[:2]},
        )
    return dict(protocol=PROTOCOL, attempts=len(rows), by_budget=result)
