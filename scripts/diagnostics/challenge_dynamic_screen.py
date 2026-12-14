#!/usr/bin/env python3
"""Challenge the event auditor using only in-memory copies of a verified screen."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_dynamic_series as series
from diagnostics.check_dynamic_evidence import NODES, audit, events


def encode(records):
    return "".join(
        f"[{name}]: {json.dumps(item, allow_nan=False)}\n"
        for name, (kind, _) in NODES.items()
        for item in records[kind]
    ).encode()


def corruptions(original):
    # Each mutation starts from the clean log. Expect a specific refusal code,
    # so an unrelated missing field cannot satisfy the negative control.
    for kind in ("pipeline", "perception", "placement"):
        yield "missing_" + kind, "MISSING_TERMINAL", dict(original, **{kind: []})
        yield "duplicate_" + kind, "MULTIPLE_TERMINALS", dict(
            original, **{kind: original[kind] * 2}
        )
    yield "missing_alert", "EVENT_COUNT", dict(original, hazard=[])
    yield "duplicate_alert", "EVENT_COUNT", dict(original, hazard=original["hazard"] * 2)
    for name, code, path, value in (
        ("short_window", "INVALID_TRACKING_WINDOW", "perception.samples", 0),
        ("no_span", "INVALID_TRACKING_WINDOW", "perception.tracking_span_m", 0.0),
        ("depth_bias", "INVALID_TRACKING_WINDOW", "perception.mean_error_m", 0.04),
        ("no_lift", "INVALID_MEASUREMENTS", "placement.lift_delta_m", 0.0),
        ("misplaced", "INVALID_MEASUREMENTS", "placement.place_error_m", 0.1),
        ("tilted", "INVALID_MEASUREMENTS", "placement.final_tilt_deg", 30.0),
        ("empty_cluster", "TRACK_MISSING", "hazard.obstacle.cluster_points", 0),
        ("foreign_frame", "TRACK_MISSING", "hazard.obstacle.frame_id", "other"),
        ("trajectory_swap", "UNMATCHED_HAZARD", "event.execution.trajectory_sha256", "0" * 64),
        ("no_ack", "CANCEL_UNCONFIRMED", "event.cancel_accepted", False),
        ("early_ack", "INVALID_CHRONOLOGY", "event.cancel_response_time_ns", 1),
        ("wrong_latency", "TIMING_MISMATCH", "event.cancel_ack_latency_s", 999.0),
        ("late_trigger", "INVALID_STOP", "event.trigger.receipt_age_s", 5.0),
        ("foreign_cancel", "INVALID_STOP", "event.cancellation.goal_uuid", [0] * 16),
        ("wrong_terminal", "INVALID_STOP", "event.cancellation.terminal_error_code", 0),
        ("foreign_stop", "INVALID_STOP", "event.stop_feedback.cancellation_goal_uuid", [0] * 16),
        ("missing_feedback", "INVALID_STOP", "event.stop_feedback.samples", []),
        ("swapped_seed", "INVALID_STOP", "event.replan_start.positions", []),
        ("unready", "INCOMPLETE_STOP", "event.recovery_state", "REFUSED"),
    ):
        records = deepcopy(original)
        kind, *keys = path.split(".")
        node = (
            records["pipeline"][0]["dynamic_replan_events"][0]
            if kind == "event"
            else records[kind][0]
        )
        for key in keys[:-1]:
            node = node[key]
        node[keys[-1]] = value
        yield name, code, records


def challenge(folder):
    proof = series.review(folder)
    series.require(
        proof["state"] == "COMPLETED" and proof["planned"] == 3, "completed screen required"
    )
    results = []
    for slot, verdict in zip(series.schedule(1), proof["results"], strict=True):
        scene = slot["scenario"]
        path = folder / ("slot-%03d" % slot["slot"]) / "launch.log"
        series.require(series.digest(path) == verdict["log_sha256"], "changed log")
        terminals, alerts = events(path.read_text(encoding="utf8").splitlines())
        records = dict(hazard=alerts, **{key: [value] for key, value in terminals.items()})

        def check(data):
            return audit(
                encode(data),
                samples=scene["perception_samples"],
                min_span=scene["perception_span_m"],
                skip=5,
                require_owned=True,
            )["code"]

        series.require(check(records) == "OWNED_STOP_VERIFIED", "clean control did not pass")
        codes = {}
        for case, wanted, mutant in corruptions(records):
            actual = check(mutant)
            series.require(
                case not in codes and actual == wanted, f"{case}: expected {wanted}, got {actual}"
            )
            codes[case] = actual
        series.require(
            len(codes) == 27 and check(records) == "OWNED_STOP_VERIFIED", "control drift"
        )
        results.append(
            dict(scene=scene["name"], log_sha256=verdict["log_sha256"], rejections=codes)
        )
    series.require(proof == series.review(folder), "original evidence changed")
    return dict(
        head=proof["head"],
        cases=results,
        negative_checks=sum(len(x["rejections"]) for x in results),
        new_trials=0,
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("screen", type=Path)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    result = challenge(args.screen.resolve())
    if args.output:
        series.write(args.output, result)
    print(json.dumps(result, sort_keys=True))
