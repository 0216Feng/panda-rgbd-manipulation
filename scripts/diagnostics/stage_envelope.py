"""A separate 3 s pipeline envelope. Do not relabel the original solver study."""

from pathlib import Path
import sys
import math

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/panda_manipulation"))
from diagnostics.report_v13_dual import NATIVE_MODEL, dual_decision, require
from diagnostics.report_v13_holdout import median_interval
from panda_manipulation.conditioning_fixtures import dual_case

ARMS = ("upstream", "standard", "staged")
MODELS = dict(
    upstream="9d4769f0bb37d84deba205975d167a2a2acf36a13f0061ba4f503ffd543b81c3",
    standard=NATIVE_MODEL,
    staged="22bb2a082a2e942580310b1f00ae56b7a415a71fbaa8333e5d0dca1473a8d507",
)
ENVELOPE = dict(
    solver_request_s=2.0,
    pipeline_limit_s=3.0,
    total_inputs=40,
    offset=40,
    trial_count=120,
    min_barrier_pairs=20,
    min_barrier_gain=0.05,
    min_free_gain=-0.01,
    min_solve_difference=-0.05,
    clearance_m=0.005,
    models=MODELS,
    scope="Independent pipeline check. No pooling with the previous studies.",
)


def inputs():
    result = []
    for i in range(40):
        fixture, _, scene, seed = dual_case(i + 40)
        task = dict(id=fixture, scene_profile=scene, joint_fixture=fixture)
        for j in range(3):
            role = ARMS[(i + j) % 3]
            result.append(
                dict(
                    task=task,
                    seed=seed,
                    method=role,
                    budget=2,
                    planner=("RRTstar" if role == "upstream" else "RRTConnect") + "kConfigDefault",
                    mode="objective" if role == "staged" else "upstream",
                )
            )
    return result


def admit(record):
    clocks = record["interface_s"]
    require(
        1 <= len(clocks) <= 3
        and all(type(t) in (int, float) and 0 < t and math.isfinite(t) for t in clocks),
        "missing pipeline clock",
    )
    require(not record["solved"] or len(clocks) == 3, "incomplete stage sequence")
    return record["solved"] and all(t <= ENVELOPE["pipeline_limit_s"] for t in clocks)


def summarize(rows):
    require(
        len(rows) == 120
        and len({r["log_sha256"] for r in rows}) == 120
        and len({r["receipt_sha256"] for r in rows}) == 120,
        "incomplete or reused evidence",
    )
    trios = []
    for i, (r, t) in enumerate(zip(rows, inputs(), strict=True)):
        if i % 3 == 0:
            trios.append({})
        require(
            r["slot"] == i + 1
            and r["case"] == t["task"]["id"]
            and r["seed"] == t["seed"]
            and r["method"] == t["method"]
            and r["scene"] == t["task"]["scene_profile"]
            and r["model_sha256"] == MODELS[t["method"]]
            and r["budget"] == 2
            and type(r["solved"]) is bool,
            "invalid envelope inputs",
        )
        require(
            all(q["fingerprint"] == r["fingerprint"] for q in trios[-1].values()),
            "unequal geometry",
        )
        quality = None
        if r["solved"]:
            require(
                len(r["final_stages"]) == len(r["stages"]) == 3
                and r["cost"] > 0
                and abs(sum(s["cost"] for s in r["final_stages"]) - r["cost"]) < 0.500001e-6,
                "incorrect cost or missing stages",
            )
            if r["scene"] == "barrier":
                require(
                    abs(min(s["clearance_m"] for s in r["final_stages"]) - r["clearance"])
                    < 0.500001e-6,
                    "clearance drift",
                )
                quality = r["clearance"] >= 0.005
        # Retain every raw success, including overruns, in paired comparisons.
        # A late candidate fails the separate stage deadline gate.
        trios[-1][r["method"]] = dict(r, task=r["case"], quality=quality)
    verdict = dual_decision(trios, False)
    stats = {}
    for name in ARMS:
        data = [r[name] for r in trios]
        durations = [t for r in data for t in r["interface_s"]]
        obstacles = [r for r in data if r["scene"] == "barrier" and r["solved"]]
        stats[name] = dict(
            solved=sum(r["solved"] for r in data),
            within_envelope=sum(admit(r) for r in data),
            calls=len(durations),
            overruns=sum(t > 3.0 for t in durations),
            maximum_s=max(durations),
            timeouts=sum(r["timeout"] for r in data),
            barrier_solved=len(obstacles),
            above_clearance=sum(r["quality"] for r in obstacles),
            minimum_clearance_m=min((r["clearance"] for r in obstacles), default=None),
            max_stage_s=median_interval([max(r["interface_s"]) for r in data]),
        )
    verdict["gates"]["all_candidate_pipeline_calls_within_3s"] = stats["staged"]["overruns"] == 0
    verdict["passed"] = all(verdict["gates"].values())
    return dict(envelope=ENVELOPE, methods=stats, decision=verdict)
