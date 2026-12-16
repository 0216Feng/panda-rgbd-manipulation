#!/usr/bin/env python3
"""Export verified independent study records, or replay their decision without ROS."""
import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics.report_v13_split import CRITERIA, summarize_split
from diagnostics.report_v13_holdout import ARMS, require
from panda_manipulation.conditioning_fixtures import joint_fixture, split_case


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def save(path, data):
    with path.open("x", encoding="utf8", newline="\n") as f:
        json.dump(data, f, sort_keys=True, indent=2, allow_nan=False)
        f.write("\n")


def write_table(path, rows, labels=ARMS):
    keys = [
        "slot",
        "case",
        "seed",
        "method",
        "solved",
        "timeout",
        "reason",
        "cost",
        "length_rad",
        "clearance_m",
        "margin",
        "squared_acceleration",
        "first_exact_s",
        "search_s",
        "approximate_count",
        "untimed_count",
        "interface_s",
        "log_sha256",
    ]
    with path.open("x", encoding="utf8", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(keys)
        for index, r in enumerate(rows, 1):
            stages = r["stages"]
            missing = r.get("untimed_calls", [])

            def vector(key):
                return "|".join("NA" if s[key] is None else str(s[key]) for s in stages)

            out.writerow(
                [
                    index,
                    r["task"],
                    r["seed"],
                    labels[r["planner"], r["mode"]],
                    r["solved"],
                    r["timeout_codes"] > 0,
                    " ".join(r["reason"].split()),
                    r["cost"],
                    r["length"],
                    r["clearance"],
                    r["margin"],
                    r["squared_acceleration"],
                    vector("first_s"),
                    vector("search_s"),
                    sum(s.get("approximate", False) for s in stages + missing),
                    len(missing),
                    r["planning_interface_s"],
                    r["log_sha256"],
                ]
            )


def check_block(data, block, dual=False):
    if dual:
        from diagnostics.report_v13_dual import LABELS as labels, ORDER as order, dual_case as case
    else:
        labels, order, case = ARMS, ("upstream", "accelerated", "staged"), split_case
    width = len(order)
    require(len(data) == 40 * width, "incorrect number of trials")
    for slot, row in enumerate(data):
        task, _, _, seed = case(40 * block + slot // width)
        expected = order[(slot // width + slot % width) % width]
        require(
            task == row["task"]
            and row["seed"] == seed
            and labels[row["planner"], row["mode"]] == expected,
            "trial order changed",
        )
        stages = row["final_stages"]
        require(len(stages) == (3 if row["solved"] else 0), "incomplete final scores")
        if row["solved"]:
            for field, key in (("cost", "cost"), ("length_rad", "length")):
                require(
                    abs(sum(s[field] for s in stages) - row[key]) < 0.500001e-6, "stage sum changed"
                )
            if task.endswith("_barrier"):
                require(
                    abs(min(s["clearance_m"] for s in stages) - row["clearance"]) < 0.500001e-6,
                    "stage clearance changed",
                )


def unused_registrations(source, name):
    """List attempts refused before slot creation, without exporting session identities."""

    def stable(path):
        doc = read(path / "study_manifest.json")
        return {k: v for k, v in doc.items() if k not in ("visibility", "run_id")}

    result = []
    for path in sorted(source.glob(name + "-unstarted-*")):
        key = digest(path / "study_manifest.json")
        require(read(path / "registration.json") == dict(sha256=key), "unstarted digest changed")
        require(
            {p.name for p in path.iterdir()}
            == {"study_manifest.json", "registration.json", "writer.lock"},
            "unstarted directory contains trials",
        )
        require(stable(path) == stable(source / name), "replacement matrix differs")
        result.append(
            dict(
                registration_sha256=key,
                attempted_slots=0,
                unchanged_except=["visibility", "run_id"],
            )
        )
    return result


def refinement(records):
    """Secondary within-solve diagnostic, never used by the release decision."""
    from statistics import median
    from diagnostics.report_v13_holdout import median_interval

    result = {}
    for scene in ("barrier", "none"):
        trials = [
            r
            for r in records
            if ARMS.get((r["planner"], r["mode"])) == "staged" and r["task"].endswith("_" + scene)
        ]
        measured = []
        for r in trials:
            if not r["solved"]:
                continue
            require(len(r["stages"]) == 3, "incomplete refinement")
            before = sum(s["initial"] for s in r["stages"])
            after = sum(s["final"] for s in r["stages"])
            require(
                all(
                    0 < s["final"] <= s["initial"] and math.isfinite(s["initial"])
                    for s in r["stages"]
                ),
                "invalid refinement",
            )
            measured.append(
                dict(
                    task=r["task"],
                    seed=r["seed"],
                    initial=before,
                    refined=after,
                    gain=(before - after) / before,
                    post_adapter_change=(r["cost"] - after) / after,
                    peak_search_s=max(s["search_s"] for s in r["stages"]),
                )
            )
        result[scene] = dict(
            attempted=len(trials),
            solved=len(measured),
            within_solve_gain=median_interval([r["gain"] for r in measured]),
            median_absolute_adapter_change=(
                median([abs(r["post_adapter_change"]) for r in measured]) if measured else None
            ),
            peak_search_s=max((r["peak_search_s"] for r in measured), default=None),
            measurements=measured,
        )
    return dict(
        scope="Post-study. Staged paths only, before adapters. No release credit.", scenes=result
    )


def schema(dual):
    if dual:
        from diagnostics.report_v13_dual import LABELS, summarize_dual, CRITERIA as criteria

        return LABELS, summarize_dual, criteria, "report_v13_dual.py"
    return ARMS, summarize_split, CRITERIA, "report_v13_split.py"


def dual_trace(source, rows):
    from diagnostics.compare_conditioning_chain import TRACE
    from diagnostics.report_v13_dual import LABELS

    checks = []
    for slot, r in enumerate(rows, 1):
        log = source / f"trial_{slot:03}" / "launch.log"
        require(digest(log) == r["log_sha256"], "raw log changed")
        text = log.read_text()
        samples = TRACE.findall(text)
        require(
            len(samples) == (len(r["solve_s"]) if r["mode"] == "objective" else 0),
            "kernel trace mismatch",
        )
        if not samples:
            continue
        for stage, match in enumerate(samples, 1):
            count, probes, mismatches = map(int, match[:3])
            error = float(match[3])
            require(
                count > 0 and probes == 1 + count // 256 and mismatches == 0 and 0 <= error <= 1e-8,
                "invalid fast-path result",
            )
            checks.append(
                dict(
                    slot=slot,
                    stage=stage,
                    method=LABELS[r["planner"], r["mode"]],
                    calls=count,
                    checks=probes,
                    max_relative_error=error,
                )
            )
    return checks


def export(source, dest, dual=False):
    # Run from the original, sourced, clean build to verify all receipts.
    sys.path.insert(0, str(Path.cwd() / "scripts"))
    from diagnostics.run_v13_holdout import complete_split, complete_dual

    labels, summarize, criteria, decision_file = schema(dual)
    complete = complete_dual if dual else complete_split

    names = ["primary"] + (["reserve"] if (source / "reserve").exists() else [])
    records = [complete(source / name) for name in names]
    calculated = summarize(*records)
    details = {}
    for i, (name, rows) in enumerate(zip(names, records, strict=True)):
        check_block(rows, i, dual)
        base = source / name
        raw = read(base / "study_manifest.json")
        require(raw["criteria"] == criteria, "decision constants changed")
        require(
            raw["decision_sha256"] == digest(ROOT / "scripts/diagnostics" / decision_file)
            and raw["statistics_sha256"]
            == digest(ROOT / "scripts/diagnostics/report_v13_holdout.py"),
            "summary software changed",
        )
        details[name] = dict(
            registration_sha256=digest(base / "study_manifest.json"),
            unstarted=unused_registrations(source, name),
            review_sha256=digest(base / "review.json"),
            **{
                k: raw[k]
                for k in (
                    "source_commit",
                    "targets",
                    "prerequisites",
                    "criteria",
                    "decision_sha256",
                    "statistics_sha256",
                    "clock_sha256",
                    "protocol_sha256",
                    "holdout_driver_sha256",
                    "stage_reader_sha256",
                )
            },
            installed_sha256=raw["runtime"]["installed"],
        )
        if dual:
            require(
                raw["scene_statistics_sha256"]
                == digest(ROOT / "scripts/diagnostics/report_v13_split.py"),
                "scene statistics changed",
            )
            details[name]["scene_statistics_sha256"] = raw["scene_statistics_sha256"]
            details[name]["screen_driver_sha256"] = raw["screen_driver_sha256"]
    dest.mkdir(parents=True, exist_ok=False)
    for name, rows in zip(names, records, strict=True):
        (dest / (name + ".json")).write_bytes((source / name / "review.json").read_bytes())
        write_table(dest / (name + ".csv"), rows, labels)
        details[name]["table_sha256"] = digest(dest / (name + ".csv"))
        if dual:
            trace = dest / (name + "-kernel.json")
            save(trace, dual_trace(source / name, rows))
            details[name]["kernel_sha256"] = digest(trace)
    for order in ("forward", "reverse"):
        (dest / (order + ".json")).write_bytes((source / order / "review.json").read_bytes())
    save(dest / "summary.json", calculated)
    save(dest / "refinement.json", refinement([r for rows in records for r in rows]))
    save(dest / "registration.json", details)


def agrees(a, b):
    if type(a) is dict:
        return (
            type(b) is dict and a.keys() == b.keys() and all(agrees(v, b[k]) for k, v in a.items())
        )
    if type(a) is list:
        return type(b) is list and len(a) == len(b) and all(agrees(x, y) for x, y in zip(a, b))
    if type(a) is float:
        return type(b) is float and math.isclose(a, b, abs_tol=1e-14, rel_tol=1e-12)
    return type(a) is type(b) and a == b


def replay(dest, dual=False):
    _, summarize, criteria, _ = schema(dual)
    metadata = read(dest / "registration.json")
    names = ["primary"] + (["reserve"] if "reserve" in metadata else [])
    require(set(metadata) == set(names), "unknown evidence")
    all_rows = []
    for i, name in enumerate(names):
        item = metadata[name]
        path = dest / (name + ".json")
        require(
            item["criteria"] == criteria
            and digest(path) == item["review_sha256"]
            and digest(dest / (name + ".csv")) == item["table_sha256"],
            "changed records",
        )
        for order in ("forward", "reverse"):
            require(
                digest(dest / (order + ".json")) == item["prerequisites"][order], "changed screen"
            )
        if i:
            require(
                item["prerequisites"]["primary"] == metadata["primary"]["review_sha256"],
                "wrong predecessor",
            )
        rows = read(path)["entries"]
        check_block(rows, i, dual)
        require(
            {r["task"]: joint_fixture(r["task"]) for r in rows} == item["targets"],
            "changed fixtures",
        )
        all_rows.append(rows)
    require(
        agrees(refinement([r for rows in all_rows for r in rows]), read(dest / "refinement.json")),
        "changed refinement analysis",
    )
    result = summarize(*all_rows)
    require(agrees(result, read(dest / "summary.json")), "decision drift")
    return result["overall"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--dual", action="store_true")
    args = parser.parse_args()
    if args.source:
        export(args.source.resolve(), args.archive.resolve(), args.dual)
    print(json.dumps(replay(args.archive, args.dual), sort_keys=True, allow_nan=False))
