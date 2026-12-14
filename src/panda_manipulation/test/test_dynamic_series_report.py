"""A stopped screen cannot turn into an apparently successful benchmark."""

import json
from math import sqrt
from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.report_dynamic_series import summarize, series


def dataset(n=3, fail=False, rounds=1):
    slots = series.schedule(rounds)
    rows = []
    for slot in slots[:n]:
        sample = dict(
            cancel_ack_wall_ms=1,
            cancel_ack_sim_ms=2,
            replan_sim_ms=1050,
            observation_wall_s=1.01,
            stationary_tail_s=0.20,
        )
        rows.append(
            dict(
                scenario=slot["scenario"]["name"],
                lift_mm=120,
                placement_mm=slot["repeat"],
                tilt_deg=0.1,
                depth_error_mm=2.0,
                cycles=[sample],
            )
        )
    return dict(
        state="REFUSED" if fail else "COMPLETED" if n == len(slots) else "READY",
        planned=len(slots),
        unrun=len(slots) - n - int(fail),
        passed=n,
        results=rows,
        inputs={},
        plan_sha256="a" * 64,
        head="b" * 64,
        refusal=dict(slot=n + 1, scenario=slots[n]["scenario"]["name"]) if fail else None,
    )


def test_obstacle_rate_requires_coverage_and_excludes_legacy():
    proof = dataset(1, True)
    first, second, third = series.ORDER
    assert "obstacle_observation" not in summarize(proof)["scenarios"][first]
    proof["policy"] = series.POLICY
    row = proof["results"][0]
    row["obstacle_witness"] = dict(
        state="CLEAR", steps=900, covered=900, missing=0, contact_steps=0
    )
    groups = summarize(proof)["scenarios"]
    assert groups[first]["obstacle_observation"]["verified_steps"] == 900
    assert groups[first]["obstacle_observation"]["clear_rate"] == 1
    assert groups[second]["obstacle_observation"]["clear_rate"] is None
    assert groups[third]["obstacle_observation"]["clear_rate"] is None
    row["obstacle_witness"]["covered"] = 899
    with pytest.raises(ValueError):
        summarize(proof)


def test_refusal_counts_only_attempts_and_hides_fixed_sample_interval():
    groups = summarize(dataset(1, True))["scenarios"]
    first, second, third = [groups[name] for name in series.ORDER]
    assert first["passed"] == 1 and first["wilson95"] is None
    assert second["attempted"] == 1 and second["observed_rate"] == 0
    assert third["observed_rate"] is None and third["unrun"] == 1
    assert third["passed_trials"]["placement_mm"] == dict(n=0, mean=None, sample_sd=None)


def test_trial_and_event_statistics_have_independent_denominators():
    d = dataset(30, rounds=10)
    d["results"][0]["cycles"] *= 2
    table = summarize(d)
    assert json.loads(json.dumps(table, allow_nan=False)) == table
    first = table["scenarios"][series.ORDER[0]]
    assert first["attempted"] == first["passed"] == 10
    assert first["wilson95"][0] == pytest.approx(0.7224672)
    assert first["passed_trials"]["placement_mm"] == dict(
        n=10, mean=5.5, sample_sd=pytest.approx(sqrt(55 / 6))
    )
    assert first["passed_cycles"]["cancel_ack_wall_ms"]["n"] == 11
    assert (
        summarize(dataset())["scenarios"][series.ORDER[0]]["passed_trials"]["tilt_deg"]["sample_sd"]
        is None
    )


@pytest.mark.parametrize("fault", ("count", "order", "invalid", "slot"))
def test_reject_bad_report_inputs(fault):
    d = dataset(1, True)
    if fault == "count":
        d["unrun"] = 0
    elif fault == "order":
        d["results"][0]["scenario"] = series.ORDER[2]
    elif fault == "invalid":
        d["results"][0]["lift_mm"] = float("inf")
    else:
        d["refusal"]["slot"] = 3
    with pytest.raises(ValueError):
        summarize(d)


def test_missing_terminal_preserves_runtime_failure_and_planning_context():
    from diagnostics.report_dynamic_series import failure_timeline

    raw = """[gazebo_pick_pipeline]: Executing cartesian_pre_grasp_alignment.
[gazebo_pick_pipeline]: Executing ompl_to_strict_pre_grasp.
[gazebo_pick_pipeline]: Cartesian approach failed; planning to intermediate recovery candidate 1/4
[move_group]: Planner 'OMPL' failed with error code FAILURE
[move_group]: Unable to sample any valid states for goal tree
[gazebo_pick_pipeline]: Switching to cube-equivalent grasp orientation yaw_offset=-90.0deg.
[ERROR] [move_group_lifecycle-8]: process has died [pid 4025, exit code -11, cmd 'example']
"""
    summary = failure_timeline(raw)
    assert summary["last_execution_started"] == "ompl_to_strict_pre_grasp"
    assert summary["recovery_candidates"] == ["1/4"]
    assert summary["equivalent_yaw_deg"] == ["-90.0"]
    assert summary["planning_failures"] == summary["goal_sampling_errors"] == 1
    assert summary["abnormal_exits"] == [dict(node="move_group_lifecycle-8", return_code=-11)]


def test_refusal_reports_shutdown_and_trace_separately(tmp_path):
    from diagnostics.report_dynamic_series import refusal_observations

    log = tmp_path / "launch.log"
    assert refusal_observations(log)["issue"] == "missing receipt"
    sdk = dict(acknowledged=True, clean_exit_observed=False)
    cleanup = dict(gazebo_stop_service=sdk, launch_return_code=0)
    row = dict(
        reason="unclean shutdown",
        home_state="SUCCESS",
        pipeline_state="SUCCESS",
        obstacle_witness=dict(state="INVALID", reason="truncated stream"),
    )
    receipt = log.with_suffix(".receipt.json")
    series.write(
        receipt, dict(lifecycle=dict(cleanup=cleanup, strict_shutdown_verified=False), outcome=row)
    )
    log.with_suffix(".steps").write_bytes(b"12 1200")
    observed = refusal_observations(log)
    assert observed["task"] == observed["home"] == "SUCCESS"
    assert observed["sdk_stop_acknowledged"] and not observed["sdk_clean_exit"]
    assert observed["obstacle_witness"]["state"] == "INVALID" and observed["trace_sha256"]
    receipt.write_text("not json")
    assert refusal_observations(log)["issue"] == "unreadable receipt"
