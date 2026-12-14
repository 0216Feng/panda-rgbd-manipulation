#!/usr/bin/env python3
"""Read-only, per-scenario summary of one registered Gazebo development series."""
import argparse
import json
from math import isfinite
from pathlib import Path
import re
from statistics import mean, stdev
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.append(str(ROOT / "src/panda_manipulation"))

import run_dynamic_series as series
from diagnostics.check_dynamic_evidence import audit, events
from panda_manipulation.physics_benchmark import wilson_interval


def stats(values):
    series.require(all(type(v) in (int, float) and isfinite(v) for v in values), "invalid metric")
    return dict(
        n=len(values),
        mean=mean(values) if values else None,
        sample_sd=stdev(values) if len(values) > 1 else None,
    )


def summarize(proof):
    slots = series.schedule({3: 1, 30: 10}[proof["planned"]])
    successes = proof["results"]
    failure = proof["refusal"]
    done = len(successes) + int(failure is not None)
    series.require(
        len(successes) == proof["passed"]
        and done + proof["unrun"] == len(slots)
        and proof["state"]
        == ("REFUSED" if failure is not None else "COMPLETED" if done == len(slots) else "READY")
        and all(row["scenario"] == slot["scenario"]["name"] for row, slot in zip(successes, slots)),
        "invalid outcome prefix",
    )
    if failure is not None:
        series.require(
            0 < done <= len(slots)
            and failure["slot"] == done
            and failure["scenario"] == slots[done - 1]["scenario"]["name"],
            "wrong refused slot",
        )
    groups = {}
    for scene in series.ORDER:
        rows = [r for r in successes if r["scenario"] == scene]
        n = len(rows)
        attempted = n + int(failure is not None and failure["scenario"] == scene)
        cycles = [c for r in rows for c in r["cycles"]]
        groups[scene] = dict(
            planned=len(slots) // 3,
            attempted=attempted,
            passed=n,
            unrun=len(slots) // 3 - attempted,
            observed_rate=n / attempted if attempted else None,
            # A stopped series is a diagnostic, not a fixed-sample reliability estimate.
            wilson95=list(wilson_interval(n, attempted)) if proof["state"] == "COMPLETED" else None,
            passed_trials={
                k: stats([r[k] for r in rows])
                for k in ("lift_mm", "placement_mm", "tilt_deg", "depth_error_mm")
            },
            passed_cycles={
                k: stats([r[k] for r in cycles])
                for k in (
                    "cancel_ack_wall_ms",
                    "cancel_ack_sim_ms",
                    "replan_sim_ms",
                    "observation_wall_s",
                    "stationary_tail_s",
                )
            },
        )
        if proof.get("policy") == series.POLICY:
            traces = [r["obstacle_witness"] for r in rows]
            series.require(
                all(
                    t["state"] == "CLEAR"
                    and t["covered"] == t["steps"] > 0
                    and t["missing"] == t["contact_steps"] == 0
                    for t in traces
                ),
                "incomplete obstacle coverage",
            )
            groups[scene]["obstacle_observation"] = dict(
                clear_trials=len(traces),
                verified_steps=sum(t["steps"] for t in traces),
                unknown_trials=attempted - len(traces),
                # Never infer clearance for an incomplete run from passing slots.
                clear_rate=(
                    len(traces) / attempted if attempted and len(traces) == attempted else None
                ),
            )
    return dict(
        state=proof["state"],
        inputs=proof["inputs"],
        plan_sha256=proof["plan_sha256"],
        head=proof["head"],
        scenarios=groups,
        refusal=failure,
        formal_credit=0,
    )


def failure_timeline(text):
    """Describe a refused launch, even if the pipeline never reached a terminal."""
    stages = re.findall(r"\[gazebo_pick_pipeline\]: Executing ([a-zA-Z0-9_]+)", text)
    ratios = re.findall(r"planning to intermediate recovery candidate (\d+/\d+)", text)
    switches = re.findall(
        r"Switching to cube-equivalent grasp orientation yaw_offset=([-.0-9]+)deg", text
    )
    exits = re.findall(
        r"\[ERROR\] \[([^\]]+)\]: process has died \[pid \d+, exit code (-?\d+),", text
    )
    return dict(
        last_execution_started=stages[-1] if stages else None,
        recovery_candidates=ratios,
        equivalent_yaw_deg=switches,
        planning_failures=text.count("Planner 'OMPL' failed with error code"),
        goal_sampling_errors=text.count("Unable to sample any valid states for goal tree"),
        abnormal_exits=[dict(node=name, return_code=int(code)) for name, code in exits],
    )


def refusal_observations(path):
    """Preserve distinct task, physics and shutdown signals without revising a refusal."""
    receipt = path.with_suffix(".receipt.json")
    if not receipt.is_file():
        return dict(issue="missing receipt")
    try:
        raw = series.read(receipt)
        row = raw["outcome"]
        lifecycle = raw["lifecycle"]
        cleanup = lifecycle["cleanup"]
        sdk = cleanup["gazebo_stop_service"]
        trace = path.with_suffix(".steps")
        return dict(
            reason=row["reason"],
            home=row.get("home_state"),
            task=row.get("pipeline_state"),
            placement=row.get("physical_state"),
            perception=row.get("perception_state"),
            launch_return_code=cleanup["launch_return_code"],
            sdk_stop_acknowledged=sdk["acknowledged"],
            sdk_clean_exit=sdk["clean_exit_observed"],
            strict_shutdown=lifecycle["strict_shutdown_verified"],
            sensor_runtime_verified=row.get("sensor_runtime", {}).get("verified"),
            obstacle_witness=row.get("obstacle_witness"),
            trace_sha256=series.digest(trace) if trace.is_file() else None,
        )
    except (OSError, ValueError, KeyError, AttributeError, TypeError) as error:
        return dict(issue="unreadable receipt", reason=str(error))


def report(folder):
    proof = series.review(folder)
    result = summarize(proof)
    if proof["refusal"] is not None:
        index = proof["refusal"]["slot"]
        path = folder / f"slot-{index:03d}" / "launch.log"
        if proof["policy"] == series.POLICY:
            result["refused_observations"] = refusal_observations(path)
        if path.is_file():
            scene = series.read(folder / "plan.json")["slots"][index - 1]["scenario"]
            data = path.read_bytes()
            check = audit(
                data,
                samples=scene["perception_samples"],
                min_span=scene["perception_span_m"],
                skip=5,
                require_owned=True,
            )
            result["refused_log"] = check
            result["failure_timeline"] = failure_timeline(data.decode("utf8", errors="replace"))
            if "terminal_states" in check:
                records, _ = events(data.decode("utf8").splitlines())
                pipe = records.get("pipeline", {})
                result["last_step"] = (pipe.get("steps") or [None])[-1]
                result["pipeline_reason"] = pipe.get("failure_reason") or pipe.get("reason")
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    try:
        output = report(cli.parse_args().folder.resolve())
        print(json.dumps(output, sort_keys=True, allow_nan=False, indent=2))
        sys.exit(0 if output["state"] == "COMPLETED" else 2)
    except (ValueError, OSError, RuntimeError, IndexError, TypeError, KeyError) as error:
        sys.exit(f"Invalid evidence: {error}")
