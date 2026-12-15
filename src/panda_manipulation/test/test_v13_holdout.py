from collections import Counter
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.run_v13_holdout import cases, joint_fixture, v13_case


@pytest.mark.parametrize("count", [0, 1, 2, 3, 119, 120])
def test_only_the_retained_prefix_is_compared(count, monkeypatch, tmp_path):
    from diagnostics import run_feasibility_screen as screen

    plan = dict(matrix=cases())
    receipts = [{}] * count
    monkeypatch.setattr(screen.ablation, "study_rows", lambda folder, plan, items: list(items))
    if count == 0:
        assert screen.audit_rows(tmp_path, plan, receipts) == []
    else:
        # First incomplete row must be rejected even if there are unrun slots.
        with pytest.raises(KeyError, match="evidence_errors"):
            screen.audit_rows(tmp_path, plan, receipts)


def test_distinct_inputs_balanced_families_and_rotating_order():
    rows = cases()
    assert len(rows) == 120 and rows == cases()
    assert len({r["seed"] for r in rows}) == 40
    families = Counter()
    for i in range(40):
        key, base, scene, seed = v13_case(i)
        families[base, scene] += 1
        trio = rows[3 * i : 3 * i + 3]
        assert all(
            t["task"]["id"] == t["task"]["joint_fixture"] == key and t["seed"] == seed for t in trio
        )
        assert len({(t["planner"], t["mode"]) for t in trio}) == 3
        assert seed not in (42, 71, 103)
        for field, values in joint_fixture(key).items():
            assert all(abs(v - b) <= 0.08001 for v, b in zip(values, joint_fixture(base)[field]))
    assert len(families) == 5 and set(families.values()) == {8}
    assert len({(t["mode"], t["planner"]) for t in rows[:9:3]}) == 3


@pytest.mark.parametrize("index", [-1, 40, True, 0.0])
def test_no_unregistered_indices(index):
    with pytest.raises(ValueError):
        v13_case(index)
