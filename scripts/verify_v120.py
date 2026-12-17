#!/usr/bin/env python3
"""Recompute v1.2 public release statistics without a ROS installation."""
import ast
import csv
from hashlib import sha256
import json
from math import isclose, isfinite
from pathlib import Path
import re
from statistics import mean, stdev
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
RELEASE = ROOT / "docs/releases"
DATA = RELEASE / "v1.2-crossings"
SCENES = {
    "fast_crossing": (0.18, 0.1, 8, 80),
    "delayed_crossing": (0.18, 1.5, 8, 80),
    "slow_crossing": (0.10, 0.0, 12, 120),
}
METRICS = (
    "lift_mm",
    "placement_mm",
    "tilt_deg",
    "depth_mean_mm",
    "depth_peak_mm",
    "predicted_lead_s",
    "cancel_ack_wall_ms",
    "replan_sim_ms",
    "stop_window_wall_s",
    "elapsed_wall_s",
)


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def load(path):
    return json.loads(path.read_bytes())


def validate_rows(rows, stats):
    require(len(rows) == 30, "expected 30 separate trials")
    order = list(SCENES)
    hashes = set()
    for index, row in enumerate(rows):
        repeat, position = divmod(index, 3)
        name = order[(repeat + position) % 3]
        label = f"slot {index+1}"
        speed, delay, samples, span = SCENES[name]
        require(
            int(row["slot"]) == index + 1
            and int(row["repeat"]) == repeat + 1
            and row["scenario"] == name
            and row["status"] == "PASS"
            and float(row["speed_mps"]) == speed
            and float(row["trigger_delay_s"]) == delay,
            label + " identity",
        )
        for field in ("log_sha256", "trace_sha256", "slot_sha256"):
            value = row[field]
            require(re.fullmatch("[a-f0-9]{64}", value) and value not in hashes, label + " digest")
            hashes.add(value)
        values = {k: float(row[k]) for k in METRICS}
        require(all(isfinite(x) and x >= 0 for x in values.values()), label + " measurement")
        require(
            int(row["depth_samples"]) >= samples
            and span <= float(row["tracking_span_mm"]) <= 1100
            and values["depth_mean_mm"] <= min(30, values["depth_peak_mm"])
            and values["depth_peak_mm"] <= 60,
            label + " tracking",
        )
        require(
            1 <= values["stop_window_wall_s"] <= 2
            and int(row["stop_samples"]) >= 3
            and 0 <= int(row["excluded_boundary_samples"]) <= 32
            and values["lift_mm"] >= 50
            and values["placement_mm"] <= 80
            and values["tilt_deg"] <= 20
            and int(row["physics_steps"]) > 0
            and int(row["obstacle_contact_steps"]) == 0
            and int(row["clean_exits"]) == 26,
            label + " recovery",
        )
    require(stats["chain_head"] == rows[-1]["slot_sha256"], "chain head differs")
    require(set(stats["groups"]) == set(order) | {"all"}, "scenario inventory")
    require(stats["order"] == ["mean", "sample_sd", "minimum", "maximum"], "metric order")
    for name, group in stats["groups"].items():
        cases = [row for row in rows if name == "all" or row["scenario"] == name]
        n = len(cases)
        # Wilson score interval for n successes in n trials.
        lower = n / (n + 1.959963984540054**2)
        require(
            n == group["n"] == group["successes"]
            and len(group["wilson95"]) == 2
            and isclose(group["wilson95"][0], lower)
            and isclose(group["wilson95"][1], 1)
            and group["steps"] == sum(int(r["physics_steps"]) for r in cases)
            and group["excluded"] == sum(int(r["excluded_boundary_samples"]) for r in cases),
            name + " totals",
        )
        for field in METRICS:
            data = [float(r[field]) for r in cases]
            actual = [mean(data), stdev(data), min(data), max(data)]
            require(
                len(group[field]) == 4
                and all(
                    isclose(x, y, rel_tol=0, abs_tol=1e-7) for x, y in zip(actual, group[field])
                ),
                name + " " + field,
            )


def verify():
    record = load(RELEASE / "manifests/v1.2.0.json")
    version = record["version"]
    current = (ROOT / "VERSION").read_text().strip()
    require(
        version == "1.2.0"
        and record["status"] == "stable"
        and record["tag"] == "v1.2.0",
        "release identity",
    )
    manifests = list((ROOT / "src").glob("*/package.xml"))
    require(
        len(manifests) == 4 and all(ET.parse(p).findtext("version") == current for p in manifests),
        "ROS package versions",
    )
    tree = ast.parse((ROOT / "src/panda_manipulation/setup.py").read_text(encoding="utf8"))
    require(
        [
            ast.literal_eval(k.value)
            for k in ast.walk(tree)
            if isinstance(k, ast.keyword) and k.arg == "version"
        ]
        == [current],
        "Python version",
    )
    for path, expected in record["sha256"].items():
        file = (ROOT / path).resolve(strict=True)
        require(file.is_relative_to(ROOT) and digest(file) == expected, path)
    stats = load(DATA / "statistics.json")
    planning = load(DATA / "planning-trios.json")
    require(
        stats["policy"] == "dynamic_crossing_series_v2"
        and stats["formal_credit"] == 0
        and stats["commit"] == record["runtime_evidence_commit"] == planning["commit"]
        and stats["trial_csv_sha256"] == digest(DATA / "trials.csv")
        and stats["plan_sha256"] == record["validation"]["crossing_plan_sha256"],
        "crossing provenance",
    )
    with (DATA / "trials.csv").open(encoding="utf8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    validate_rows(rows, stats)
    status = load(RELEASE / "v1.2.0-status.json")
    faults = load(DATA / "negative-controls.json")
    screen = status["screen"]
    matrix = status["matrix"]
    require(
        status["version"] == version
        and status["runtime_evidence_commit"] == stats["commit"]
        and matrix["attempts"] == matrix["passed"] == len(rows)
        and matrix["unrun"] == matrix["obstacle_contact_steps"] == 0
        and matrix["chain_head"] == stats["chain_head"]
        and matrix["plan_sha256"] == stats["plan_sha256"]
        and matrix["observed_steps"] == stats["groups"]["all"]["steps"]
        and screen["plan_sha256"] == stats["screen_sha256"]
        and screen["chain_head"] == faults["head"]
        and screen["passed"] == screen["planned"] == 3
        and screen["credit_in_matrix"] == faults["new_trials"] == 0,
        "screen and matrix must be separate",
    )
    require(
        [case["scene"] for case in faults["cases"]] == list(SCENES)
        and faults["negative_checks"] == screen["negative_controls"] == 102
        and len({case["log_sha256"] for case in faults["cases"]}) == 3
        and all(
            len(case["rejections"]) == 27 and len(case["obstacle_checks"]) == 7
            and case["log_sha256"] not in {r["log_sha256"] for r in rows}
            and case["obstacle_checks"]["one_contact"] == "CONTACT"
            and case["obstacle_checks"]["missing_component"] == "UNOBSERVED"
            for case in faults["cases"]
        ),
        "fault coverage or reused qualification log",
    )
    require(
        planning["attempts"] == len(planning["outcomes"]) == 6
        and planning["plan_only"] is True
        and planning["solved"] == 4
        and planning["driver_sha256"]
        == digest(ROOT / "scripts/diagnostics/run_paired_planning_subset.py"),
        "planning study",
    )
    for i, item in enumerate(planning["outcomes"]):
        expected = [10, 11, 12, 76, 77, 78][i]
        require(
            item["original"] == expected
            and item["mode"] == ["objective", "upstream", "control"][i % 3]
            and item["solved"] is (i % 3 != 0)
            and item["seed"] == (71 if i < 3 else 42),
            f"planning input {expected}",
        )
    install = load(DATA / "installation.json")
    demo = install["demonstration"]
    require(
        install["inputs"]["commit"] == record["source_boundary_commit"]
        and install["state"] == "COMPLETED"
        and install["passed"] == install["planned"] == 3
        and install["negative_checks"] == 102
        and install["unrun"] == 0 and install["refusal"] is None
        and install["clean_shutdown_probes"] == 3
        and install["holdout_planned"] == install["holdout_detected"] == 16
        and install["contact_controls"] == ["CLEAR", "CONTACT", "UNOBSERVED"]
        and [r["scenario"] for r in install["results"]] == list(SCENES),
        "release installation evidence",
    )
    seen = {r["log_sha256"] for r in rows} | {c["log_sha256"] for c in faults["cases"]}
    for run in install["results"] + [demo]:
        obs = run["obstacle_witness"]
        require(
            run["state"] == "REPLAY_VERIFIED" and run["clean_exit_nodes"] == 26
            and run["log_sha256"] not in seen
            and obs["state"] == "CLEAR" and obs["steps"] == obs["covered"] > 0
            and obs["contact_steps"] == obs["missing"] == 0
            and run["lift_mm"] >= 50 and 0 <= run["placement_mm"] <= 80
            and 0 <= run["depth_error_mm"] <= 30 and 0 <= run["tilt_deg"] <= 20
            and len(run["cycles"]) == 1
            and 1 <= run["cycles"][0]["observation_wall_s"] <= 2,
            "release screen or recording",
        )
        seen.add(run["log_sha256"])
    clip = "docs/assets/demo/v1.2.0-crossing.mp4"
    preview = "docs/assets/demo/v1.2.0-crossing-preview.gif"
    require(
        set(demo["sha256"]) == {clip, preview}
        and all(record["sha256"][p] == digest(ROOT / p) == h for p, h in demo["sha256"].items())
        and (ROOT / preview).read_bytes()[:6] in (b"GIF87a", b"GIF89a")
        and (ROOT / clip).read_bytes()[4:8] == b"ftyp"
        and 0 < demo["cancel_frame_index"] < demo["replan_frame_index"]
        < demo["final_home_frame_index"] < demo["frame_count"],
        "demonstration",
    )
    for page in ("README.md", "README.zh-CN.md"):
        text = (ROOT / page).read_text(encoding="utf8")
        require(preview in text and clip + "?raw=1" in text, page)
    gates = record["validation"]
    require(
        gates["crossings_passed"] == len(rows)
        and gates["obstacle_contact_steps"] == 0
        and gates["observed_physics_steps"] == stats["groups"]["all"]["steps"]
        and gates["negative_controls"] == 102
        and gates["planning_only_attempts"] == 6,
        "release totals",
    )
    return dict(
        version=version,
        crossings=len(rows),
        physics_steps=gates["observed_physics_steps"],
        planning_only_solved=planning["solved"],
        scope="public records",
    )


if __name__ == "__main__":
    try:
        print(json.dumps(verify(), sort_keys=True))
    except (ValueError, KeyError, TypeError, IndexError, OSError, SyntaxError) as error:
        sys.exit(f"v1.2 evidence rejected: {error}")
