from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.report_v13_holdout import ARMS, summarize, first_solution_statistics


def sample():
    rows = []
    for i in range(40):
        for (planner, mode), label in ARMS.items():
            ok = label == "staged" or i < 24
            rows.append(
                dict(
                    task=f"test_{i}_barrier",
                    seed=i,
                    planner=planner,
                    mode=mode,
                    solved=ok,
                    quality=ok,
                    reason="ok" if ok else "failed",
                    timeout_codes=int(not ok),
                    log_sha256=f"{len(rows):064x}",
                    clearance=0.02 if ok else None,
                    planning_interface_s=2.0,
                    cost=0.90 if label == "staged" else 1.0,
                    length=1.0,
                    margin=0.2,
                    max_joint_step=0.002,
                    squared_acceleration=7.0,
                )
            )
    return rows


def test_matched_gain_and_discordance_use_distinct_denominators():
    result = summarize(sample())
    assert result["passed"] and result["paired"]["wins"] == 16
    assert result["paired"]["gain"]["n"] == 24
    assert result["paired"]["paired_median_bootstrap95"] == pytest.approx([0.1, 0.1])
    assert result["arms"]["upstream"]["timeout_trials"] == 16
    assert result["arms"]["upstream"]["attempts"] == 40


@pytest.mark.parametrize(
    "fault", ["truncated", "mixed", "duplicate", "log", "invalid_cost", "inconsistent"]
)
def test_invalid_comparisons(fault):
    rows = sample()
    if fault == "truncated":
        rows.pop()
    if fault == "mixed":
        rows[0]["seed"] = 2033
    if fault == "duplicate":
        rows[0]["mode"] = "objective"
    if fault == "log":
        rows[0]["log_sha256"] = rows[-1]["log_sha256"]
    if fault == "invalid_cost":
        rows[0]["cost"] = 0.0
    if fault == "inconsistent":
        rows[-1]["clearance"] = 0.002
    with pytest.raises(ValueError):
        summarize(rows)


def test_low_clearance_and_no_matched_cases_cannot_pass():
    rows = sample()
    rows[-1].update(clearance=0.004, quality=False)
    for r in rows:
        if r["mode"] == "upstream":
            r["solved"] = False
    check = summarize(rows)
    assert not check["passed"] and not check["gates"]["clearance"]
    assert check["paired"]["gain"]["n"] == 0
    assert check["paired"]["paired_median_bootstrap95"] is None


def test_clock_statistics_are_conditional_and_resample_tasks():
    rows = [
        {
            "stages": [
                dict(first_s=0.1, search_s=3.2),
                dict(first_s=None, search_s=3.1, approximate=True),
            ]
        },
        {"stages": [dict(first_s=0.4, search_s=1), dict(first_s=0.5, search_s=2)]},
    ]
    result = first_solution_statistics(rows)
    assert result["first_exact_s"]["n"] == 3
    assert result["first_exact_s"]["median"] == 0.4
    assert result["first_exact_median_task_bootstrap95"] == pytest.approx([0.1, 0.45])
    assert result["searches_without_exact"] == result["approximate_searches"] == 1
    assert result["search_over_budget"] == 2
    assert result["first_after_budget"] == 0
    assert result["observed_searches"] == 4
    rows[1]["untimed_calls"] = [dict(approximate=True, available=True, solver_wall_s=3.0)]
    revised = first_solution_statistics(rows)
    assert revised["calls_without_clock"] == 1 and revised["approximate_searches"] == 2
    assert revised["first_exact_s"] == result["first_exact_s"]
    assert first_solution_statistics([{}])["first_exact_median_task_bootstrap95"] is None
    rows[0]["stages"][1]["first_s"] = 0.12
    with pytest.raises(ValueError):
        first_solution_statistics(rows)
