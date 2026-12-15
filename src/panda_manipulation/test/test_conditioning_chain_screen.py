"""An altered cost mode or failed parity check cannot be reported as a speedup."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.compare_conditioning_chain import profile

TREE = "[RRTstarkConfigDefault]: Created 42 new states. Checked 903 rewire options. 0 goal states in tree."
TRACE = "SOFT_COST_V1 accelerated=512 checks=3 mismatches=0 max_relative_error=2e-12"


def metric():
    return dict(
        search_cost_evaluations=514,
        objective_elapsed_ns=514000,
        objective_enabled=True,
        hard_constraints=False,
        single_copy_evaluation=False,
        adaptive_cost_integration=False,
        metric_cache_capacity=0,
        metric_invalid_inputs=0,
        solve_wall_time_s=3.0,
        success=False,
        approximate_solution=True,
    )


def test_unsolved_stage_retained():
    (row,) = profile(TREE + "\n" + TRACE, [metric()], True)
    assert row["new_states"] == 42 and row["goal_states"] == 0 and not row["exact"]
    assert row["ns_per_call"] == 1000 and row["accelerated"] == 512
    assert profile(TREE, [metric()], False)[0]["accelerated"] == 0


@pytest.mark.parametrize(
    "change",
    [
        "missing",
        "duplicate",
        "wrong_variant",
        "tolerance",
        "counter",
        "nan",
        "hard",
        "cache",
        "mismatch",
        "lost_tree",
        "no_cost",
    ],
)
def test_refuse_inconsistent_runs(change):
    log = TREE + "\n" + TRACE
    row = metric()
    if change == "missing":
        log = TREE
    if change == "duplicate":
        log += TRACE
    if change == "tolerance":
        log = log.replace("2e-12", "2e-8")
    if change == "counter":
        log = log.replace("checks=3", "checks=2")
    if change == "nan":
        log = log.replace("2e-12", "nan")
    if change == "hard":
        row["hard_constraints"] = True
    if change == "cache":
        row["metric_cache_capacity"] = 32
    if change == "mismatch":
        log = log.replace("mismatches=0", "mismatches=1")
    if change == "lost_tree":
        log = TRACE
    if change == "no_cost":
        row["search_cost_evaluations"] = 0
    with pytest.raises(ValueError):
        profile(log, [row], change != "wrong_variant")
