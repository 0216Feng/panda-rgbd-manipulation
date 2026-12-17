#!/usr/bin/env python3
"""Replay the v1.3 planning decision offline. This command never publishes a tag."""
from pathlib import Path
import json
import math
from statistics import mean
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
from diagnostics.archive_v13_split import read, digest, replay
from diagnostics.report_v13_dual import LABELS, ORDER, NATIVE_MODEL, require

DATA = ROOT / "docs/releases/v1.3-dual"
COST = ROOT / "docs/releases/v1.3-cost"
KERNEL = "2af96315bd064f4d164e3211fd59bd992505dec1"


def speed_gate(rounds):
    ref = []
    accelerated = []
    errors = []
    checks = 0
    logs = set()
    require(len(rounds) == 2, "two timing rounds required")
    for run in rounds:
        require(
            run["commit"] == KERNEL
            and run["budget_s"] == 3
            and len(set(run["plugin_sha256"])) == 2,
            "unmatched timing builds",
        )
        default, fast = run["default"], run["fast"]
        require(
            [r["original"] for r in default] == [10, 11, 12, 76, 77, 78], "changed timing cases"
        )
        for a, b in zip(default, fast, strict=True):
            require(
                all(a[k] == b[k] for k in ("task", "seed", "mode", "model_sha256", "original")),
                "unmatched timing input",
            )
            for r in (a, b):
                require(r["log_sha256"] not in logs, "duplicate timing capture")
                logs.add(r["log_sha256"])
            if a["original"] not in (10, 76):
                continue
            require(a["mode"] == "objective", "wrong timing method")
            index = 2 if a["original"] == 10 else 1
            for group, record in ((ref, a), (accelerated, b)):
                stage = record["stages"][index]
                require(
                    stage["stage"] == index + 1
                    and stage["calls"] > 0
                    and stage["objective_ns"] > 0,
                    "stage counters",
                )
                ns = stage["objective_ns"] / stage["calls"]
                require(math.isclose(ns, stage["ns_per_call"], rel_tol=1e-12), "timing mismatch")
                group.append(ns)
            for stage in b["stages"]:
                require(
                    0 < stage["accelerated"] <= stage["calls"]
                    and stage["checks"] == 1 + stage["accelerated"] // 256,
                    "spot check frequency",
                )
                checks += stage["checks"]
                errors.append(stage["max_relative_error"])
    require(
        len(ref) == len(accelerated) == 4 and all(0 <= x <= 1e-8 for x in errors), "cost parity"
    )
    reduction = 1 - mean(accelerated) / mean(ref)
    require(reduction >= 0.50, "cost evaluation speed")
    return dict(
        stage_pairs=len(ref),
        mean_ns=mean(ref),
        accelerated_mean_ns=mean(accelerated),
        reduction=reduction,
        spot_checks=checks,
        max_relative_error=max(errors),
    )


def check_screen(data, order, commit):
    require(data["order"] == order and data["commit"] == commit, "wrong counterexample build")
    expected = [(k, name) for k in ("baseline_free", "wide_barrier") for name in ORDER]
    if order == "reverse":
        expected.reverse()
    for row, (key, name) in zip(data["entries"], expected, strict=True):
        require(
            row["task"] == key
            and row["seed"] == (71 if key == "baseline_free" else 42)
            and LABELS[row["planner"], row["mode"]] == name,
            "counterexample order",
        )
        if name == "standard":
            require(row["native_model_sha256"] == NATIVE_MODEL, "stock configuration")
        if name == "staged":
            require(
                row["solved"]
                and len(row["stages"]) == len(row["solve_s"]) == 3
                and all(
                    0 <= s["first_s"] <= s["search_s"] <= dt + 1e-6 <= 3.000001
                    for s, dt in zip(row["stages"], row["solve_s"], strict=True)
                )
                and (key == "baseline_free" or row["clearance"] >= 0.005),
                "failed counterexample",
            )


def verify_runtime(name, item):
    trace = DATA / f"{name}-kernel.json"
    require(digest(trace) == item["kernel_sha256"], "changed kernel result")
    entries = read(DATA / f"{name}.json")["entries"]
    labels = [
        (i, stage, LABELS[r["planner"], r["mode"]])
        for i, r in enumerate(entries, 1)
        if r["mode"] == "objective"
        for stage in range(1, len(r["solve_s"]) + 1)
    ]
    records = read(trace)
    require(
        len(records) > 0 and labels == [(r["slot"], r["stage"], r["method"]) for r in records],
        "missing kernel evidence",
    )
    require(
        all(
            r["calls"] > 0
            and r["checks"] == 1 + r["calls"] // 256
            and 0 <= r["max_relative_error"] <= 1e-8
            for r in records
        ),
        "parity check failure",
    )
    return dict(
        stages=len(records),
        calls=sum(r["calls"] for r in records),
        checks=sum(r["checks"] for r in records),
        max_relative_error=max(r["max_relative_error"] for r in records),
    )


def check_readiness(data, result, receipt):
    require(
        data["version"] == "1.3.0"
        and data["status"] == "stable"
        and data["plan_only"] is True
        and data["public_release"] is True,
        "release scope",
    )
    from diagnostics.archive_v13_split import agrees

    manifest = read(DATA.parent / "manifests/v1.3.0.json")
    current = (ROOT / "VERSION").read_text(encoding="utf8").strip()
    require(
        current == data["version"] == manifest["version"]
        and manifest["status"] == data["status"]
        and manifest["tag"] == data["tag"] == "v" + current
        and manifest["runtime_evidence_commit"] == data["tested_commit"],
        "release identity",
    )
    require(
        set(manifest["sha256"]) == set(manifest["evidence"] + manifest["release_notes"])
        and "docs/releases/v1.3.0-status.json" in manifest["evidence"],
        "release inventory",
    )
    for name, expected in manifest["sha256"].items():
        path = (ROOT / name).resolve(strict=True)
        require(path.is_relative_to(ROOT) and digest(path) == expected, "release digest " + name)
    require(
        data["registration_sha256"] == receipt["registration_sha256"]
        and all(agrees(data[k], v) for k, v in result.items()),
        "acceptance record changed",
    )
    for path, value in data["sha256"].items():
        source = (ROOT / path).resolve(strict=True)
        require(
            source.is_relative_to(ROOT) and digest(source) == value, "changed evidence: " + path
        )
    require(len(data["sha256"]) >= 24, "incomplete evidence inventory")
    software = data["software"]
    pkg = software["colcon"]
    extra = software["private_replay"]
    require(
        software["primary"]["commit"] == result["tested_commit"]
        and pkg["errors"] == pkg["failures"] == extra["remaining"] == extra["skipped"] == 0
        and pkg["skipped_before_private_replay"]
        == extra["matched_skipped_cases"]
        == extra["passed"]
        > 0,
        "incomplete regression",
    )
    tests = manifest["validation"]
    require(
        tests["tests_total"] == data["software"]["colcon"]["total_records"]
        and tests["tests_failed"] == data["software"]["colcon"]["failures"] == 0
        and tests["tests_skipped"] == data["software"]["private_replay"]["remaining"] == 0,
        "release test accounting",
    )

    for name in ("primary", "defaults"):
        build = software[name]
        require(
            build["clean_exit_nodes"] == 6
            and build["commands_sent"] == 0
            and build["session_jobs"] == 3
            and build["gtest_files"] == 38
            and build["gtest_cases"] == 505,
            "installation checks",
        )
    require(
        pkg["total_records"]
        == pkg["python_cases"]
        + pkg["gazebo_sensor_tests"]
        + software["primary"]["gtest_files"]
        + software["primary"]["gtest_cases"],
        "test accounting",
    )


def verify():
    speed = speed_gate([read(COST / f"round-{i:02}.json") for i in (1, 2)])
    registration = read(DATA / "registration.json")
    first = registration["primary"]
    for item in registration.values():
        require(
            item["source_commit"] == first["source_commit"]
            and item["installed_sha256"] == first["installed_sha256"],
            "mixed builds",
        )
        for key, rel in (
            ("decision_sha256", "scripts/diagnostics/report_v13_dual.py"),
            ("scene_statistics_sha256", "scripts/diagnostics/report_v13_split.py"),
            ("statistics_sha256", "scripts/diagnostics/report_v13_holdout.py"),
            ("screen_driver_sha256", "scripts/diagnostics/run_feasibility_screen.py"),
            ("stage_reader_sha256", "scripts/diagnostics/final_stage_metrics.py"),
            ("holdout_driver_sha256", "scripts/diagnostics/run_v13_holdout.py"),
            (
                "clock_sha256",
                "src/panda_manipulation_cpp/include/panda_manipulation_cpp/rrtstar_clock.hpp",
            ),
        ):
            require(item[key] == digest(ROOT / rel), "changed study source " + rel)
    for order in ("forward", "reverse"):
        check_screen(read(DATA / (order + ".json")), order, first["source_commit"])
    decision = replay(DATA, dual=True)
    require(decision["passed"] and all(decision["gates"].values()), "planning gates failed")
    result = dict(
        tested_commit=first["source_commit"],
        cost_kernel=speed,
        counterexamples=4,
        live_parity={k: verify_runtime(k, v) for k, v in registration.items()},
        planning_decision=decision,
    )
    check_readiness(read(DATA.parent / "v1.3.0-status.json"), result, first)
    return result


if __name__ == "__main__":
    print(json.dumps(verify(), sort_keys=True, allow_nan=False))
