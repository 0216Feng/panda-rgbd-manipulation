#!/usr/bin/env python3
"""Export audited solver evidence and replay the supplemental optimizer study offline."""
import argparse
import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics.optimizer_study import PROTOCOL, matrix, summarize, require
from diagnostics.archive_v13_split import digest, read, agrees, save
from panda_manipulation.conditioning_fixtures import joint_fixture

BASE = ROOT / "docs/releases/v1.3-optimizers"
ORIGINAL = ROOT / "docs/releases/v1.3-dual"


def compact(path, rows):
    with path.open("x", encoding="utf-8", newline="\n") as f:
        for row in rows:
            f.write(json.dumps(row, sort_keys=True, allow_nan=False, separators=(",", ":")) + "\n")


def write_csv(path, rows):
    with path.open("x", encoding="utf-8", newline="") as f:
        csvfile = csv.writer(f, lineterminator="\n")
        fields = [
            "slot",
            "case",
            "seed",
            "method",
            "budget",
            "scene",
            "solved",
            "timeout",
            "cost",
            "length",
            "clearance",
        ]
        csvfile.writerow(
            fields
            + [
                "approximate_stages",
                "first_s",
                "solver_s",
                "interface_s",
                "reason",
                "log_sha256",
                "receipt_sha256",
            ]
        )
        for r in rows:

            def times(items):
                return "|".join(str(x) if x is not None else "NA" for x in items)

            stages = r["stages"]
            csvfile.writerow(
                [r[k] for k in fields]
                + [
                    sum(s["approximate"] for s in stages),
                    times(s["first_s"] for s in stages),
                    times(s.get("solver_wall_s", s["search_s"]) for s in stages),
                    times(r["interface_s"]),
                    " ".join(r["reason"].split()),
                    r["log_sha256"],
                    r["receipt_sha256"],
                ]
            )


def export(source, dest):
    sys.path.insert(0, str(Path.cwd() / "scripts"))
    from diagnostics.run_optimizer_study import replay as check_raw

    plan, rows, _ = check_raw(source)
    require(
        not plan["pilot"] and read(source / "review.json") == dict(rows=rows, formal_credit=0),
        "not a complete registered study",
    )
    result = summarize(rows)
    require(
        plan["screen"] == PROTOCOL
        and plan["inputs"] == read(ORIGINAL / "registration.json")["primary"]["targets"],
        "protocol or layouts changed",
    )
    for rel, expected in plan["software"].items():
        require(expected == digest(ROOT / rel), "different source " + rel)
    dest.mkdir(exist_ok=True, parents=True)
    compact(dest / "trials.jsonl", rows)
    write_csv(dest / "trials.csv", rows)
    save(dest / "summary.json", result)
    data = {
        key: plan[key]
        for key in (
            "source_commit",
            "screen",
            "software",
            "plugin",
            "selected_trials",
            "original_acceptance",
            "protocol_sha256",
        )
    }
    data.update(
        registration_sha256=digest(source / "study_manifest.json"),
        installed=plan["runtime"]["installed"],
        raw_review_sha256=digest(source / "review.json"),
        public_digests={
            name: digest(dest / name) for name in ("trials.csv", "trials.jsonl", "summary.json")
        },
    )
    save(dest / "registration.json", data)


def verify(dest=BASE):
    data = read(dest / "registration.json")
    require(
        data["screen"] == PROTOCOL
        and data["selected_trials"] == len(matrix())
        and digest(ORIGINAL / "registration.json") == data["original_acceptance"],
        "registration drift",
    )
    require(
        set(data["public_digests"]) == {"trials.csv", "trials.jsonl", "summary.json"},
        "incomplete digest manifest",
    )
    for rel, expected in data["public_digests"].items():
        require(digest(dest / rel) == expected, "changed study output " + rel)
    for rel, expected in data["software"].items():
        path = (ROOT / rel).resolve(strict=True)
        require(
            path.is_relative_to(ROOT) and digest(path) == expected,
            "changed comparison source " + rel,
        )
    rows = [json.loads(l) for l in (dest / "trials.jsonl").read_text(encoding="utf8").splitlines()]
    original = read(ORIGINAL / "registration.json")["primary"]["targets"]
    require({r["case"]: joint_fixture(r["case"]) for r in rows} == original, "target drift")
    result = summarize(rows)
    require(agrees(result, read(dest / "summary.json")), "summary differs from trials")
    return result, rows


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--source", type=Path)
    cli.add_argument("--directory", type=Path, default=BASE)
    args = cli.parse_args()
    if args.source:
        export(args.source.resolve(), args.directory.resolve())
    result, rows = verify(args.directory)
    print(
        json.dumps(
            dict(
                attempts=len(rows),
                by_budget={
                    b: {k: v["solved"] for k, v in a["methods"].items()}
                    for b, a in result["by_budget"].items()
                },
            ),
            sort_keys=True,
        )
    )
