#!/usr/bin/env python3
"""Summarize complete matched trios. Preserve the denominator on failures."""
from collections import Counter
import argparse
import json
import math
from pathlib import Path
from random import Random
from statistics import NormalDist, mean, median, stdev

ARMS = {
    ("RRTstarkConfigDefault", "upstream"): "upstream",
    ("RRTstarkConfigDefault", "objective"): "accelerated",
    ("RRTConnectkConfigDefault", "objective"): "staged",
}


def require(ok, text):
    if not ok:
        raise ValueError(text)


def score(k, n, confidence=0.95):
    z = NormalDist().inv_cdf((1 + confidence) / 2)
    p = k / n
    radius = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    center = p + z * z / (2 * n)
    return [
        max(0, (center - radius) / (1 + z * z / n)),
        min(1, (center + radius) / (1 + z * z / n)),
    ]


def describe(values):
    require(all(type(x) in (float, int) and math.isfinite(x) for x in values), "non-finite metric")
    return dict(
        n=len(values),
        mean=mean(values) if values else None,
        sample_sd=stdev(values) if len(values) > 1 else None,
        median=median(values) if values else None,
    )


def paired(rows):
    wins = losses = 0
    gains = []
    for trio in rows:
        a, b = trio["upstream"], trio["staged"]
        wins += int(b["solved"] and not a["solved"])
        losses += int(a["solved"] and not b["solved"])
        if a["solved"] and b["solved"]:
            require(a["cost"] > 0 and b["cost"] > 0, "invalid integral")
            gains.append((a["cost"] - b["cost"]) / a["cost"])
    n = len(rows)
    # Conservative paired score bounds from the two disjoint discordance events.
    w, l = score(wins, n, 0.975), score(losses, n, 0.975)
    ci = [w[0] - l[1], w[1] - l[0]]
    bootstrap = None
    if gains:
        rng = Random(13013)
        draws = sorted(median(rng.choices(gains, k=len(gains))) for _ in range(10000))
        bootstrap = [draws[249], draws[9749]]
    return dict(
        wins=wins,
        losses=losses,
        solve_difference=(wins - losses) / n,
        paired_score95=ci,
        gain=describe(gains),
        paired_median_bootstrap95=bootstrap,
    )


def first_solution_statistics(rows):
    # Sample whole tasks. An unsolved stage contributes no artificial first time.
    clusters = []
    searches = []
    for row in rows:
        stages = row.get("stages", [])
        first = []
        for stage in stages:
            total = stage["search_s"]
            value = stage["first_s"]
            require(
                type(total) in (float, int) and 0 <= total and math.isfinite(total), "search time"
            )
            if value is not None:
                require(
                    type(value) in (float, int)
                    and 0 <= value <= total
                    and not stage.get("approximate", False),
                    "first exact time",
                )
                first.append(value)
            searches.append(stage)
        clusters.append(first)

    untimed = [u for r in rows for u in r.get("untimed_calls", [])]
    times = [t for group in clusters for t in group]
    interval = None
    # A bootstrap sample with no exact stages has no defined median.
    if sum(bool(group) for group in clusters) >= 2:
        rng = Random(13013)
        draws = []
        for _ in range(10000):
            sample = [t for group in rng.choices(clusters, k=len(clusters)) for t in group]
            if not sample:
                break
            draws.append(median(sample))
        if len(draws) == 10000:
            draws.sort()
            interval = [draws[249], draws[9749]]
    return dict(
        first_exact_s=describe(times),
        first_exact_median_task_bootstrap95=interval,
        observed_searches=len(searches),
        searches_without_exact=len(searches) - len(times),
        calls_without_clock=len(untimed),
        approximate_searches=sum(s.get("approximate", False) for s in searches + untimed),
        first_after_budget=sum(v > 3.0 for v in times),
        search_over_budget=sum(s["search_s"] > 3.0 for s in searches),
        search_s=describe([s["search_s"] for s in searches]),
    )


def median_interval(values):
    """Two-sided sign interval. Return no finite interval when n is too small."""
    require(
        all(type(x) in (float, int) and math.isfinite(x) for x in values), "invalid measurement"
    )
    ordered = sorted(values)
    n = len(ordered)
    tail = 0
    ci = None
    for j in range(n // 2):
        tail += math.comb(n, j)
        if 40 * tail > 2**n:
            break
        ci = [ordered[j], ordered[-1 - j]]
    return dict(n=n, median=median(ordered) if n else None, median_sign95=ci)


def trial_intervals(trios):
    """Additional descriptive intervals. No effect on the registered decision."""
    quality = ("cost", "length", "margin", "squared_acceleration", "clearance")
    methods = {}
    for name in ARMS.values():
        rows = [t[name] for t in trios]
        n = len(rows)
        k = sum(r["timeout_codes"] > 0 for r in rows)
        timeout_bounds = score(k, n)
        if k == 0:
            timeout_bounds[0] = 0.0
        if k == n:
            timeout_bounds[1] = 1.0
        methods[name] = dict(
            timeout_trials=k,
            attempts=n,
            timeout_wilson95=timeout_bounds,
            stage_first_exact_s={
                stage_name: median_interval(
                    [
                        r["stages"][i]["first_s"]
                        for r in rows
                        if i < len(r.get("stages", [])) and r["stages"][i]["first_s"] is not None
                    ]
                )
                for i, stage_name in enumerate(("pre_grasp", "transfer", "return_home"))
            },
            interface_s=median_interval(
                [r["planning_interface_s"] for r in rows if r["planning_interface_s"] is not None]
            ),
            solved_quality={
                key: median_interval([r[key] for r in rows if r["solved"] and r[key] is not None])
                for key in quality
            },
        )
    paired_deltas = {}
    for name in ("accelerated", "staged"):
        pairs = [
            (t["upstream"], t[name]) for t in trios if t["upstream"]["solved"] and t[name]["solved"]
        ]
        paired_deltas[name] = {
            key: median_interval(
                [b[key] - a[key] for a, b in pairs if a[key] is not None and b[key] is not None]
            )
            for key in (*quality, "planning_interface_s")
        }
    return dict(arms=methods, candidate_minus_upstream=paired_deltas)


def summarize(entries):
    require(len(entries) == 120, "40 complete trios required")
    seen = set()
    by_case = {}
    methods = {k: [] for k in ARMS.values()}
    for row in entries:
        method = ARMS[(row["planner"], row["mode"])]
        require(type(row["solved"]) is bool and row["log_sha256"] not in seen, "ambiguous attempt")
        seen.add(row["log_sha256"])
        key = (row["task"], row["seed"])
        trio = by_case.setdefault(key, {})
        require(method not in trio, "duplicate arm")
        trio[method] = row
        methods[method].append(row)
    require(
        len(by_case) == 40 and all(set(r) == set(methods) for r in by_case.values()),
        "unmatched inputs",
    )
    groups = {}
    for name, rows in methods.items():
        success = [r for r in rows if r["solved"]]
        completed_barriers = [r for r in success if r["task"].endswith("_barrier")]
        for r in completed_barriers:
            require(
                type(r["clearance"]) in (float, int)
                and math.isfinite(r["clearance"])
                and r["quality"] is (r["clearance"] >= 0.005),
                "inconsistent clearance",
            )
        groups[name] = dict(
            solved=len(success),
            attempts=len(rows),
            wilson95=score(len(success), len(rows)),
            timeout_trials=sum(r["timeout_codes"] > 0 for r in rows),
            failures=dict(Counter(r["reason"] for r in rows if not r["solved"])),
            solved_barriers=len(completed_barriers),
            low_clearance=sum(not r["quality"] for r in completed_barriers),
            **first_solution_statistics(rows),
            planning_interface_s=describe(
                [r["planning_interface_s"] for r in rows if r["planning_interface_s"] is not None]
            ),
            barrier_clearance_m=describe([r["clearance"] for r in completed_barriers]),
            quality={
                k: describe([r[k] for r in success])
                for k in ("cost", "length", "margin", "max_joint_step", "squared_acceleration")
            },
        )
    diff = paired(list(by_case.values()))
    gates = dict(
        solve_rate=diff["solve_difference"] >= -0.05,
        overlap=diff["gain"]["n"] >= 20,
        cost=diff["gain"]["median"] is not None and diff["gain"]["median"] >= 0.05,
        clearance=groups["staged"]["low_clearance"] == 0,
        intervals=diff["paired_score95"][0] >= -0.05
        and diff["paired_median_bootstrap95"] is not None
        and diff["paired_median_bootstrap95"][0] >= 0.05,
    )
    return dict(
        arms=groups,
        paired=diff,
        gates=gates,
        passed=all(gates.values()),
        descriptive_intervals=trial_intervals(list(by_case.values())),
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    from run_v13_holdout import verify, read, write, ablation

    folder = args.folder.resolve()
    _, _, records = verify(folder)
    require(
        read(folder / "review.json") == dict(entries=records, formal_credit=0), "changed summary"
    )
    result = dict(summarize(records), sha256=ablation.digest(folder / "study_manifest.json"))
    if args.output:
        write(args.output, result)
    print(json.dumps(result, sort_keys=True, allow_nan=False))
