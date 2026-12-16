#!/usr/bin/env python3
"""Verify original acceptance and the complete pre-publication optimizer supplement."""
import argparse
import json
from pathlib import Path
import sys

from verify_v130_planning import verify as verify_original
from diagnostics.archive_optimizer_study import (
    BASE,
    verify,
    compact,
    write_csv,
    digest,
    read,
    save,
    agrees,
    ROOT,
)
from diagnostics.optimizer_study import require
from diagnostics.stage_envelope import summarize, ENVELOPE, inputs
from panda_manipulation.conditioning_fixtures import joint_fixture

TIMED = BASE / "envelope"


def export(source, dest=TIMED):
    sys.path.insert(0, str(Path.cwd() / "scripts"))
    from diagnostics.run_stage_envelope import replay

    plan, rows, _ = replay(source)
    report = summarize(rows)
    require(
        read(source / "review.json") == dict(rows=rows, summary=report),
        "raw envelope record changed",
    )
    require(
        plan["screen"] == ENVELOPE and plan["matrix"] == inputs(), "envelope definition changed"
    )
    for key, expected in plan["source_files"].items():
        require(digest(ROOT / "scripts/diagnostics" / key) == expected, "changed protocol code")
    dest.mkdir(parents=True, exist_ok=False)
    compact(dest / "trials.jsonl", rows)
    write_csv(dest / "trials.csv", rows)
    save(dest / "summary.json", report)
    save(
        dest / "registration.json",
        dict(
            source_commit=plan["source_commit"],
            screen=plan["screen"],
            source_files=plan["source_files"],
            installed=plan["runtime"]["installed"],
            registration_sha256=digest(source / "study_manifest.json"),
            raw_review_sha256=digest(source / "review.json"),
            targets={r["case"]: joint_fixture(r["case"]) for r in rows},
            public_digests={
                name: digest(dest / name) for name in ("trials.csv", "trials.jsonl", "summary.json")
            },
        ),
    )


def timed_replay(dest=TIMED):
    data = read(dest / "registration.json")
    require(
        data["screen"] == ENVELOPE
        and set(data["public_digests"]) == {"summary.json", "trials.csv", "trials.jsonl"},
        "envelope drift",
    )
    for k, expected in data["public_digests"].items():
        require(digest(dest / k) == expected, "changed envelope " + k)
    for k, expected in data["source_files"].items():
        require(
            Path(k).name == k and digest(ROOT / "scripts/diagnostics" / k) == expected,
            "changed protocol " + k,
        )
    rows = [json.loads(l) for l in (dest / "trials.jsonl").read_text(encoding="utf8").splitlines()]
    require(
        {r["case"]: joint_fixture(r["case"]) for r in rows} == data["targets"],
        "unmatched timed input",
    )
    report = summarize(rows)
    require(agrees(report, read(dest / "summary.json")), "timed profile verdict drift")
    return report, rows


def check():
    original = verify_original()
    study, rows = verify()
    timed, retest = timed_replay()
    plan = read(BASE / "registration.json")
    other = read(TIMED / "registration.json")
    require(plan["installed"] == other["installed"], "different installed application")
    require(
        digest(ROOT / "scripts/run_conditioned_ompl_smoke.py")
        == "2a9f6e4542690aaacee47746d18cdb9248e634663a2218a01b8a2acc97606a4c",
        "changed collection driver",
    )
    require(
        plan["registration_sha256"]
        == "2e0ab5964cf06364a490afee6fccc79141523097ad41eaabcbd20c97f7cb154d"
        and other["registration_sha256"]
        == "6b9e28a9a78d9150b2ad44d3d6bb134fa1b67cc82eb89f18c568747a8e8dd0cb",
        "wrong registration",
    )
    diagnostics = read(BASE / "diagnostics.json")["records"]
    checks = [r for r in diagnostics if r["group"] == "bit_pruning_off"]
    require(
        sum(r["solver_segfault"] for r in diagnostics) == 2
        and len(checks) == 8
        and all(r["terminal"] == "SUCCESS" and r["pruning_off_markers"] == 3 for r in checks),
        "missing BITstar diagnostics",
    )
    require(
        not {r["seed"] for r in rows}.intersection(r["seed"] for r in retest), "overlapping inputs"
    )
    require(
        not {r["log_sha256"] for r in rows}.intersection(r["log_sha256"] for r in retest),
        "reused trials",
    )
    require(
        timed["decision"]["passed"] and all(timed["decision"]["gates"].values()),
        "pipeline envelope not qualified",
    )
    final = study["by_budget"]["3"]
    staged = final["methods"]["staged"]
    require(
        staged["solved"] == staged["solved_by_budget"] == 40 and staged["above_clearance"] == 24,
        "candidate failed 3 s replication",
    )
    observed = [r for r in rows if r["method"] == "staged" and r["budget"] == 3]
    late = [r["case"] for r in observed if max(r["interface_s"]) > 3.0]
    require(
        all(
            r["solved"] and max(r["interface_s"]) <= 3
            for r in rows
            if r["case"] in late and r["method"] == "staged" and r["budget"] == 2
        ),
        "unresolved overrun diagnostic",
    )
    return dict(
        original_dual_passed=original["planning_decision"]["passed"],
        optimizer_supplement_complete=len(rows) == 360,
        raw_three_second_interface_overruns=late,
        timed_profile_passed=timed["decision"]["passed"],
        timed_profile_max_call_s=timed["methods"]["staged"]["maximum_s"],
        evidence_for_additional_claims={
            k: dict(
                solve_noninferiority=v["solve_supported"],
                barrier_reduction=v["quality"]["barrier"]["supported"],
                free_noninferiority=v["quality"]["none"]["supported"],
            )
            for k, v in final["against"].items()
        },
        qualification="Existing dual-reference gates, optimizer comparison and measured pipeline timing. No claim of superiority against every optimizer.",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export-envelope", type=Path)
    args = parser.parse_args()
    if args.export_envelope:
        export(args.export_envelope.resolve())
    print(json.dumps(check(), sort_keys=True, allow_nan=False))
