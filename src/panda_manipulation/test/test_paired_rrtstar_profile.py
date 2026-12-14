"""Reject mixed solver logs, missing stage reports and modified captures."""

from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.profile_paired_rrtstar import stage_metrics, read_capture, FILES


def stage(failed):
    return dict(
        success=not failed,
        objective_enabled=True,
        approximate_solution=failed,
        solution_available=True,
        solve_wall_time_s=3.0,
        objective_elapsed_ns=2400000000,
        search_cost_evaluations=101,
        metric_invalid_inputs=0,
        rejected_states=0,
    )


def tree(states, goals):
    return f"[RRTstarkConfigDefault]: Created {states} new states. Checked 60 rewire options. {goals} goal states in tree.\n"


@pytest.mark.parametrize(
    "fault",
    (
        "none",
        "truncated",
        "duplicate",
        "wrong_tree",
        "prior_error",
        "clock",
        "missing_error",
        "missing_report",
    ),
)
def test_bind_failed_stage_to_its_tree_and_timer(fault):
    data = dict(
        task_result=dict(stage_names=["pre", "transfer", "home"]),
        reports=[stage(False), stage(True)],
    )
    log = tree(44, 3) + tree(30, 1 if fault == "wrong_tree" else 0)
    if fault == "truncated":
        log = log.splitlines()[0]
    if fault == "duplicate":
        log += tree(30, 0)
    if fault == "prior_error":
        data["reports"][0]["success"] = False
    if fault == "clock":
        data["reports"][1]["objective_elapsed_ns"] = 3100000000
    if fault == "missing_report":
        data["reports"].pop()
    if fault != "missing_error":
        log += "failed with error code PLANNING_FAILED"
    if fault == "none":
        out = stage_metrics(data, log, "transfer", True)
        assert out["planner_error"] == "PLANNING_FAILED"
        assert out["objective_share"] == pytest.approx(0.8)
        assert out["new_states"] == 30 and out["goal_states"] == 0
        return
    with pytest.raises(ValueError):
        stage_metrics(data, log, "transfer", True)


def test_control_uses_same_stage_even_if_it_continued_to_home():
    rows = [
        dict(
            stage(False), objective_enabled=False, objective_elapsed_ns=0, search_cost_evaluations=0
        )
        for _ in range(3)
    ]
    data = dict(task_result=dict(stage_names=["pre", "transfer", "home"]), reports=rows)
    result = stage_metrics(data, tree(100, 4) + tree(150, 8) + tree(170, 10), "transfer", False)
    assert result["new_states"] == 150 and result["goal_states"] == 8


@pytest.mark.parametrize("change", ("none", "worker", "mixed", "result", "interrupted", "missing"))
def test_capture_binding(tmp_path, change):
    folder = tmp_path / "trial_010"
    folder.mkdir()
    slots = tmp_path / "slots"
    slots.mkdir()
    (tmp_path / "worker_010.log").write_bytes(b"worker")
    start = dict(index=10, trial={"mode": "objective"})
    record = dict(passed=False, task_result=dict(final_state="FAILED"))
    hashes = {}
    for name in FILES:
        blob = json.dumps(record).encode() if name == "result.json" else b"capture"
        hashes[name] = sha256(blob).hexdigest()
        (folder / name).write_bytes(blob)
    if change == "missing":
        hashes.pop("manifest.json")
    if change == "worker":
        (tmp_path / "worker_010.log").write_bytes(b"modified")
    if change == "result":
        (folder / "result.json").write_bytes(b"{}")
    receipt = dict(
        start=start,
        worker_exit=1,
        worker_timeout=False,
        forced_cleanup=False,
        interrupted=change == "interrupted",
        artifacts=dict(capture=hashes, worker_log_sha256=sha256(b"worker").hexdigest()),
    )
    (slots / "010.started.json").write_text(json.dumps(start))
    (slots / "010.terminal.json").write_text(json.dumps(receipt))
    args = (
        tmp_path,
        dict(passed=False),
        10,
        {"mode": "control"} if change == "mixed" else start["trial"],
    )
    if change == "none":
        assert read_capture(*args)[0] == record
    else:
        with pytest.raises(ValueError):
            read_capture(*args)
