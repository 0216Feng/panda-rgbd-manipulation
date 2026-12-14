#!/usr/bin/env python3
"""Find matched counterexamples in a sealed planning study without launching ROS."""
from __future__ import annotations

import argparse
import csv
from collections import Counter, defaultdict
from hashlib import sha256
import io
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "src/panda_manipulation")]
from run_conditioning_ablation import trial_matrix

DEFAULT = ROOT / "artifacts/baselines/v1.1.0/planning"
PROTOCOL = ROOT / "docs/protocols/conditioning_ablation_v1.json"
MODES = ("upstream", "control", "objective")


def require(test, reason):
    if not test:
        raise ValueError(reason)


def classify(rows, matrix):
    groups = defaultdict(dict)
    require(len(matrix) == len(rows) == 90, "expected all 90 original attempts")
    for index, (r, expected) in enumerate(zip(rows, matrix), 1):
        block = (r["planner"], r["task_id"], int(r["seed"]))
        mode = r["mode"]
        require(
            int(r["trial"]) == index
            and mode == expected["mode"]
            and block == (expected["planner"], expected["task"]["id"], expected["seed"]),
            f"order or identity mismatch at trial {index}",
        )
        require(
            mode in MODES and mode not in groups[block], f"duplicate or unknown mode at {index}"
        )
        require(
            r["native_fault"] == r["worker_timeout"] == "False"
            and json.loads(r["evidence_errors"]) == [],
            f"incomplete planning evidence at {index}",
        )
        ok = r["plan_passed"] == "True"
        require(
            r["plan_passed"] in ("True", "False")
            and (r["task_state"], r["worker_exit"])
            == (("SUCCESS", "0") if ok else ("FAILED", "1")),
            f"inconsistent terminal at {index}",
        )
        step = None
        if not ok:
            require(r["reason"].strip(), f"unknown failure at {index}")
            match = re.search(r"(?m)^([^\n]+?)\s*\(0/\d+\):", r["reason"])
            step = match.group(1).strip() if match else "unclassified"
        groups[block][mode] = dict(trial=index, passed=ok, failed_stage=step)
    require(
        len(groups) == 30 and all(set(v) == set(MODES) for v in groups.values()),
        "expected 30 matched trios",
    )
    outcomes, failures = Counter(), Counter()
    blocks = []
    for (planner, task, seed), group in groups.items():
        a, b, c = (group[m]["passed"] for m in MODES)
        if a != b:
            label = "references_disagree"
        elif a and c:
            label = "all_solved"
        elif a:
            label = "objective_only_failed"
        elif c:
            label = "objective_only_solved"
        else:
            label = "all_failed"
        outcomes[label] += 1
        for item in group.values():
            if not item["passed"]:
                failures[item["failed_stage"]] += 1
        blocks.append(
            dict(planner=planner, task=task, seed=seed, classification=label, results=group)
        )
    return dict(
        attempts=len(rows),
        matched_trios=len(groups),
        outcomes=dict(outcomes),
        failures_by_stage=dict(failures),
        blocks=blocks,
    )


def analyze(folder, protocol_path):
    audit = json.loads((folder / "independent-audit.json").read_bytes())
    body = (folder / "measurements.csv").read_bytes()
    reg = (folder / "registration.json").read_bytes()
    registration = json.loads(reg)
    protocol = protocol_path.read_bytes()
    require(
        sha256(body).hexdigest() == audit["csv_sha256"]
        and sha256(reg).hexdigest() == audit["binding"]["registration_sha256"]
        and sha256(protocol).hexdigest() == registration["protocol_sha256"],
        "input checksum mismatch",
    )
    require(
        registration["source_commit"] == audit["source_commit"] == audit["binding"]["source_commit"]
        and registration["planned"]
        == audit["sealed_slots"]
        == audit["plan_only_launches_verified"]
        == 90
        and audit["physical_credits"] == audit["formal_slots_credited"] == 0,
        "inconsistent study scope",
    )
    matrix = trial_matrix(json.loads(protocol))
    report = classify(
        list(csv.DictReader(io.StringIO(body.decode("utf-8-sig"), newline=""))), matrix
    )
    failed = sum(report["failures_by_stage"].values())
    require(
        audit["plan_failures_retained"] == failed and audit["plan_successes"] == 90 - failed,
        "failure denominator changed",
    )
    return dict(
        source_commit=audit["source_commit"],
        measurements_sha256=audit["csv_sha256"],
        new_trials=0,
        physical_credits=0,
        **report,
    )


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--study", type=Path, default=DEFAULT)
    cli.add_argument("--protocol", type=Path, default=PROTOCOL)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args(argv)
    try:
        report = analyze(args.study, args.protocol)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("x", encoding="utf-8") as stream:
                json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
                stream.write("\n")
        print(json.dumps({k: v for k, v in report.items() if k != "blocks"}, sort_keys=True))
        for case in report["blocks"]:
            if case["classification"] == "objective_only_failed":
                print(
                    case["task"],
                    case["seed"],
                    case["planner"],
                    case["results"]["objective"]["failed_stage"],
                    ",".join(str(case["results"][m]["trial"]) for m in MODES),
                )
        return 0
    except (KeyError, OSError, TypeError, ValueError, csv.Error) as error:
        print(f"REFUSED: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
