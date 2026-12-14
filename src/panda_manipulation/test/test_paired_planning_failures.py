"""The public v1.1.0 CSV is the fixture. No solver or robot runs here."""

import csv
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts/diagnostics"))
import paired_planning_failures as diagnostic


def test_public_study_reconciles_each_stage_and_matched_input():
    r = diagnostic.analyze(diagnostic.DEFAULT, diagnostic.PROTOCOL)
    assert (
        r["attempts"] == 90
        and r["matched_trios"] == 30
        and r["new_trials"] == r["physical_credits"] == 0
    )
    assert r["outcomes"] == dict(all_solved=17, all_failed=6, objective_only_failed=7)
    assert r["failures_by_stage"] == {"transfer above place": 21, "return home": 4}
    changed = [b for b in r["blocks"] if b["classification"] == "objective_only_failed"]
    assert {b["planner"] for b in changed} == {"RRTstarkConfigDefault"}
    assert [b["results"]["objective"]["trial"] for b in changed] == [10, 18, 64, 72, 76, 84, 89]
    assert sorted(v["trial"] for b in r["blocks"] for v in b["results"].values()) == list(
        range(1, 91)
    )


@pytest.mark.parametrize(
    "field,bad",
    [
        ("seed", "103"),
        ("task_id", "other"),
        ("planner", "foreign"),
        ("mode", "control"),
        ("trial", "2"),
        ("native_fault", "True"),
        ("worker_timeout", "True"),
        ("plan_passed", "yes"),
        ("task_state", "FAILED"),
        ("worker_exit", "1"),
        ("evidence_errors", '["missing"]'),
    ],
)
def test_rejects_invalid_or_mixed_rows(field, bad):
    with (diagnostic.DEFAULT / "measurements.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows[0][field] = bad
    with pytest.raises(ValueError):
        diagnostic.classify(
            rows, diagnostic.trial_matrix(json.loads(diagnostic.PROTOCOL.read_bytes()))
        )


def test_stripped_failure_does_not_improve_score():
    with (diagnostic.DEFAULT / "measurements.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows.pop(9)
    with pytest.raises(ValueError, match="90 original"):
        diagnostic.classify(
            rows, diagnostic.trial_matrix(json.loads(diagnostic.PROTOCOL.read_bytes()))
        )


def test_receipt_created_once_and_does_not_replace_input(tmp_path):
    dest = tmp_path / "report.json"
    assert diagnostic.main(["--output", str(dest)]) == 0
    old = dest.read_bytes()
    assert diagnostic.main(["--output", str(dest)]) == 2
    assert dest.read_bytes() == old
    bad = tmp_path / "protocol.json"
    bad.write_bytes(diagnostic.PROTOCOL.read_bytes() + b" ")
    with pytest.raises(ValueError, match="checksum"):
        diagnostic.analyze(diagnostic.DEFAULT, bad)
