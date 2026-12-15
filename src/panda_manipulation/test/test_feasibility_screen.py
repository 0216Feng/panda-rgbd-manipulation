"""Reject substituted or incomplete evidence before a larger planning study."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.run_feasibility_screen import check_trace, METHODS, CONNECT, STAR

LINE = "FEASIBLE_FIRST_V1 refine=1 first_s=0.23 total_s=0.41 attempts=7 accepted=2 initial=3.5 final=2.1\n"


def result():
    return dict(
        success=True, solution_available=True, approximate_solution=False, solve_wall_time_s=0.45
    )


def test_search_and_refinement_are_separate():
    assert METHODS == [
        ("upstream", STAR),
        ("objective", STAR),
        ("control", CONNECT),
        ("objective", CONNECT),
    ]
    trace = check_trace(LINE * 3, [result() for _ in range(3)], True, True)
    assert all(row["final"] < row["initial"] for row in trace)


@pytest.mark.parametrize(
    "case",
    [
        "lost",
        "extra",
        "wrong_mode",
        "time_reversed",
        "over_budget",
        "late_audit",
        "worse",
        "approx",
        "no_seed",
        "invalid_counter",
    ],
)
def test_reject_contention_or_bad_receipt(case):
    reports = [result() for _ in range(3)]
    line = LINE
    if case == "lost":
        line = ""
    if case == "extra":
        line = LINE * 2
    if case == "wrong_mode":
        line = line.replace("refine=1", "refine=0")
    if case == "time_reversed":
        line = line.replace("0.23", "0.5")
    if case == "over_budget":
        line = line.replace("0.41", "3.01")
    if case == "late_audit":
        reports[1]["solve_wall_time_s"] = 3.01
    if case == "worse":
        line = line.replace("2.1", "4.7")
    if case == "approx":
        reports[0]["approximate_solution"] = True
    if case == "no_seed":
        reports[1]["solution_available"] = False
    if case == "invalid_counter":
        line = line.replace("accepted=2", "accepted=8")
    with pytest.raises(ValueError):
        check_trace(line + LINE * 2, reports, True, True)
