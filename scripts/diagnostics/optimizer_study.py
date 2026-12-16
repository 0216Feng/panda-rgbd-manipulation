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
                name = METHODS[(i + j + k) % 3]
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
