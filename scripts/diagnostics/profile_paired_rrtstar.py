#!/usr/bin/env python3
"""Profile failed stages against matched controls in the retained v1.1 plan-only study."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.paired_planning_failures import DEFAULT, PROTOCOL, analyze, require, trial_matrix

TREE = re.compile(
    r"\[RRTstarkConfigDefault\]: Created (\d+) new states\. Checked \d+ rewire options\. "
    r"(\d+) goal states in tree\."
)
ERROR = re.compile(r"failed with error code ([A-Z_]+)")
FILES = {"launch.log", "launch_owner.json", "manifest.json", "model_inputs.json", "result.json"}


def read_capture(root, original, number, expected):
    slot = root / "slots" / f"{number:03d}"
    start = json.loads(slot.with_suffix(".started.json").read_bytes())
    receipt = json.loads(slot.with_suffix(".terminal.json").read_bytes())
    require(
        start == receipt["start"]
        and start["index"] == number
        and start["trial"] == expected
        and receipt["worker_exit"] == (0 if original["passed"] else 1)
        and all(receipt[k] is False for k in ("worker_timeout", "forced_cleanup", "interrupted")),
        f"slot {number} binding or lifecycle mismatch",
    )
    hashes = receipt["artifacts"]
    require(set(hashes["capture"]) == FILES, "capture set changed")
    worker = (root / f"worker_{number:03d}.log").read_bytes()
    require(sha256(worker).hexdigest() == hashes["worker_log_sha256"], "worker hash mismatch")
    files = {}
    for name, digest in hashes["capture"].items():
        data = (root / f"trial_{number:03d}" / name).read_bytes()
        require(sha256(data).hexdigest() == digest, f"slot {number} changed {name}")
        files[name] = data
    result = json.loads(files["result.json"])
    require(
        result["passed"] is original["passed"]
        and result["task_result"]["final_state"] == ("SUCCESS" if original["passed"] else "FAILED"),
        "conflicting task outcome",
    )
    return result, files["launch.log"].decode(), hashes["capture"]["launch.log"]


def stage_metrics(result, log, name, objective):
    stages = result["task_result"]["stage_names"]
    require(stages.count(name) == 1, "missing or ambiguous stage")
    index = stages.index(name)
    reports = result["reports"]
    trees = TREE.findall(log)
    require(
        len(trees) == len(reports) == (index + 1 if objective else len(stages)),
        "incomplete RRTstar stage history",
    )
    require(
        all(
            r["success"] is True and r["approximate_solution"] is False
            for r in (reports[:-1] if objective else reports)
        ),
        "unmatched failed stage",
    )
    states, goals = map(int, trees[index])
    r = reports[index]
    elapsed, objective_ns = r["solve_wall_time_s"], r["objective_elapsed_ns"]
    codes = ERROR.findall(log)
    require(
        r["objective_enabled"] is objective
        and r["success"] is (not objective)
        and r["solution_available"] is True
        and r["approximate_solution"] is objective
        and (goals == 0) == objective
        and states >= goals
        and states > 0
        and (len(codes) == 1 if objective else not codes),
        "solver and tree disagree",
    )
    require(
        type(elapsed) in (float, int)
        and isfinite(elapsed)
        and elapsed > 0
        and type(objective_ns) is int
        and 0 <= objective_ns <= elapsed * 1e9
        and (objective_ns > 0) == objective,
        "invalid callback timing",
    )
    return dict(
        new_states=states,
        goal_states=goals,
        approximate=r["approximate_solution"],
        planner_error=codes[0] if codes else None,
        solve_wall_s=elapsed,
        objective_s=objective_ns / 1e9,
        objective_share=objective_ns / 1e9 / elapsed,
        cost_calls=r["search_cost_evaluations"],
        invalid_metrics=r["metric_invalid_inputs"],
        rejected_states=r["rejected_states"],
    )


def profile(root):
    verified = analyze(DEFAULT, PROTOCOL)
    require(
        sha256((root / "measurements.csv").read_bytes()).hexdigest()
        == verified["measurements_sha256"],
        "wrong study",
    )
    protocol = json.loads(PROTOCOL.read_bytes())
    matrix = trial_matrix(protocol)
    manifest = json.loads((root / "study_manifest.json").read_bytes())
    require(
        manifest["matrix"] == matrix
        and manifest["source_commit"] == verified["source_commit"]
        and manifest["protocol_sha256"] == sha256(PROTOCOL.read_bytes()).hexdigest(),
        "wrong study registration",
    )
    rows = []
    for group in verified["blocks"]:
        if group["classification"] != "objective_only_failed":
            continue
        require(group["planner"] == "RRTstarkConfigDefault", "different planner")
        stage = group["results"]["objective"]["failed_stage"]
        row = dict(task=group["task"], seed=group["seed"], stage=stage)
        for mode, original in group["results"].items():
            number = original["trial"]
            result, log, digest = read_capture(root, original, number, matrix[number - 1])
            item = dict(trial=number, log_sha256=digest)
            if mode != "upstream":
                item.update(stage_metrics(result, log, stage, mode == "objective"))
            row[mode] = item
        rows.append(row)
    require(len(rows) == 7, "expected seven discordant trios")
    return dict(
        source_commit=verified["source_commit"],
        measurements_sha256=verified["measurements_sha256"],
        budget_s=protocol["planning_budget_s"],
        matched_trios=verified["matched_trios"],
        failed_stages=dict(Counter(x["stage"] for x in rows)),
        planner_errors=dict(Counter(x["objective"]["planner_error"] for x in rows)),
        comparisons=rows,
        new_trials=0,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("captures", type=Path)
    cli.add_argument("--output", type=Path)
    options = cli.parse_args()
    try:
        content = json.dumps(profile(options.captures), indent=2, sort_keys=True, allow_nan=False)
        if options.output:
            with options.output.open("x", encoding="utf8") as out:
                out.write(content + "\n")
        else:
            print(content)
    except (ValueError, TypeError, KeyError, IndexError, OSError) as error:
        sys.exit(f"Cannot verify paired captures: {error}")
