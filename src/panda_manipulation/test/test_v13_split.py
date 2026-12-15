from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.run_v13_holdout import cases, split_case, joint_fixture
from diagnostics.report_v13_split import summarize_split


def fake(block=0, gain=0.1, free=0.0, count=24):
    rows = []
    barrier = 0
    for i, t in enumerate(cases(split_case, 40 * block)):
        name = t["task"]["id"]
        obstacle = name.endswith("_barrier")
        if obstacle and t["mode"] == "upstream":
            barrier += 1
        solved = not (obstacle and t["mode"] == "upstream" and barrier > count)
        proposed = t["planner"].startswith("RRTConnect")
        rows.append(
            dict(
                t,
                task=name,
                solved=solved,
                timeout_codes=int(not solved),
                log_sha256=f"{block*120+i:064x}",
                length=3.0,
                margin=0.2,
                squared_acceleration=5.0,
                clearance=0.007 if obstacle else None,
                quality=True,
                planning_interface_s=3.0,
                solve_s=[1.0] * 3,
                stages=[dict(first_s=0.01, search_s=0.99)] * 3,
                cost=(1 - (gain if obstacle else free)) if proposed else 1.0,
            )
        )
    return rows


def test_input_sets_disjoint():
    all_rows = cases() + cases(split_case) + cases(split_case, 40)
    assert len({r["seed"] for r in all_rows}) == 120
    assert len({tuple(joint_fixture(r["task"]["id"])["goal_positions"]) for r in all_rows}) == 120
    for i in (-1, 80, True, 0.5):
        with pytest.raises(ValueError):
            split_case(i)


def test_scene_specific_thresholds_do_not_pool():
    rows = fake(gain=0.05, free=-0.01, count=20)
    s = summarize_split(rows)["overall"]
    assert s["paired_by_scene"]["barrier"]["gain"]["n"] == 20
    assert s["paired_by_scene"]["free"]["gain"]["n"] == 16
    assert s["gates"]["free_cost"] and s["gates"]["barrier_cost"]
    assert not s["gates"]["solve_interval"] and s["extension_eligible"]
    # The rate interval is a separate gate, even with 20 common barrier paths.
    for r in rows:
        if r["mode"] == "upstream" and r["task"].endswith("_none") and r["seed"] < 1303300:
            r.update(solved=False, timeout_codes=1)
    qualified = summarize_split(rows)["overall"]
    assert qualified["passed"] and not qualified["extension_eligible"]
    for bad in (fake(gain=0.04, free=0.9, count=20), fake(free=-0.011, count=20)):
        verdict = summarize_split(bad)["overall"]
        assert not verdict["passed"] and not verdict["extension_eligible"]
        with pytest.raises(ValueError, match="expansion"):
            summarize_split(bad, fake(1))


def test_pairs_cannot_be_borrowed_from_free_cases():
    primary = fake(count=12)
    s = summarize_split(primary)["overall"]
    assert not s["passed"] and s["extension_eligible"]
    assert not s["gates"]["barrier_pairs"]
    total = summarize_split(primary, fake(1, count=12))
    assert total["overall"]["inputs"] == 80 and total["overall"]["passed"]
    assert len(total["blocks"]) == 2
    assert not summarize_split(fake(count=0))["overall"]["extension_eligible"]


def test_identity_budget_and_quality_evidence():
    for key, value in [("task", "v13_01_baseline_none"), ("seed", 71), ("solve_s", [3.1] * 3)]:
        rows = fake()
        rows[2][key] = value
        with pytest.raises(ValueError):
            summarize_split(rows)
    rows = fake(count=20)
    row = next(
        r for r in rows if r["planner"].startswith("RRTConnect") and r["task"].endswith("barrier")
    )
    row.update(clearance=0.004, quality=False)
    s = summarize_split(rows)["overall"]
    assert not s["passed"] and not s["extension_eligible"]
