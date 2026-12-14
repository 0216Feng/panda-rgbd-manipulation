"""Bound the development screen and its independent regrade with no ROS dispatch."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
import run_dynamic_series as series
from diagnostics.replay_dynamic_trial import check_placement, check_startup, prove_exit


@pytest.fixture
def folder(tmp_path, monkeypatch):
    monkeypatch.setattr(series, "inputs", lambda: {"commit": "a" * 40})
    monkeypatch.setattr(
        series, "check_outputs", lambda directory, slot, policy: dict(trial=slot["slot"])
    )
    target = tmp_path / "screen"
    series.register(target, 1)
    return target


def seal(folder, proof, success=True):
    slot = series.read(folder / "plan.json")["slots"][proof["passed"]]
    path = folder / f"slot-{slot['slot']:03d}"
    path.mkdir()
    series.write(
        path / "request.json",
        dict(previous=proof["head"], slot=slot, argv=series.command(slot, path)),
    )
    value = dict(previous=proof["head"], slot=slot["slot"], artifacts=series.artifacts(path))
    value.update(
        dict(state="PASSED", result=dict(trial=slot["slot"]))
        if success
        else dict(state="REFUSED", reason="no motion cancellation")
    )
    series.write(path / "terminal.json", value)
    return series.review(folder)


def test_matrix_requires_fresh_same_input_screen(folder, tmp_path):
    with pytest.raises(ValueError):
        series.register(tmp_path / "premature", 10, folder)
    proof = series.review(folder)
    for _ in range(3):
        proof = seal(folder, proof)
    assert proof["state"] == "COMPLETED"
    target = tmp_path / "matrix"
    series.register(target, 10, folder)
    assert series.review(target)["unrun"] == 30
    assert series.read(target / "plan.json")["prerequisite"]["chain"] == proof["head"]
    (folder / "slot-001/request.json").write_text("{}")
    with pytest.raises(ValueError):
        series.review(target)


def test_keep_original_refusal_and_denominator(folder):
    proof = seal(folder, series.review(folder), False)
    assert proof["state"] == "REFUSED" and proof["passed"] == 0 and proof["unrun"] == 2
    with pytest.raises(ValueError):
        series.register(folder, 1)
    with pytest.raises(ValueError):
        series.next_slot(folder, proof)


@pytest.mark.parametrize("change", ["unsealed", "plan", "foreign", "gap", "receipt"])
def test_invalid_or_open_prefix_does_not_resume(folder, change):
    if change == "unsealed":
        (folder / "slot-001").mkdir()
    if change == "plan":
        (folder / "plan.json").write_text("{}")
    if change == "foreign":
        (folder / "registration.json").write_text("{}")
    if change == "gap":
        (folder / "slot-002").mkdir()
    if change == "receipt":
        seal(folder, series.review(folder))
        (folder / "slot-001/request.json").write_text("{}")
    with pytest.raises(ValueError):
        series.review(folder)


def test_all_cases_retain_sampling_and_prediction_settings(tmp_path):
    rows = series.schedule(10)
    for name in series.ORDER:
        group = [x for x in rows if x["scenario"]["name"] == name]
        assert [x["repeat"] for x in group] == list(range(1, 11))
        for slot in group:
            command = series.command(slot, tmp_path)
            assert "--enable-motion-prediction" in command
            assert command[command.index("--perception-skip-initial-samples") + 1] == "5"
            assert command[command.index("--perception-required-samples") + 1] == (
                "12" if name == "slow_crossing" else "8"
            )


def test_stop_evidence_and_geometry_are_mandatory():
    payload = dict(
        initial_pose=[0.52, 0, 0.76],
        max_z=0.88,
        final_pose=[0.50, 0.12, 0.76],
        lift_delta_m=0.12,
        place_error_m=0.0,
        final_tilt_deg=0.01,
    )
    assert check_placement(payload)["placement_mm"] == 0
    with pytest.raises(ValueError):
        check_placement(dict(payload, final_pose=[0.52, 0.12, 0.76]))
    with pytest.raises(ValueError):
        prove_exit("", dict(cleanup=dict(gazebo_stop_service={}, graceful_launch_exit=False)))


@pytest.mark.parametrize("fault", ["none", "stale", "wrong", "pending", "mixed"])
def test_controller_admission_is_rechecked(fault):
    from panda_manipulation.gazebo_gripper_smoke_test import controller_observation

    names = ["panda_arm_controller", "panda_hand_controller"]
    response = NS(controller=[NS(name=n, state="active") for n in names])
    states = [controller_observation(response, n, 1.0, 1.1) for n in names]
    record = dict(state="READY", controllers=states, queries=1, checked_at=1.12)
    if fault == "stale":
        record["checked_at"] = 2.0
    if fault == "wrong":
        states[0]["controller"] = "other"
    if fault == "pending":
        states[0]["state"] = "inactive"
    if fault == "mixed":
        states[0]["query_received_monotonic_s"] = 1.05
    if fault == "none":
        check_startup(record)
    else:
        with pytest.raises(ValueError):
            check_startup(record)


def test_review_import_keeps_active_overlay(tmp_path):
    import subprocess

    overlay = tmp_path / "overlay"
    overlay.mkdir()
    (overlay / "panda_manipulation").symlink_to(
        ROOT / "src/panda_manipulation/panda_manipulation", target_is_directory=True
    )
    subprocess.run(
        [
            sys.executable,
            "-B",
            "-c",
            """import sys, importlib.util
sys.path[:0] = sys.argv[1:]
import run_dynamic_series
before = importlib.util.find_spec("panda_manipulation").origin
assert before.startswith(sys.argv[1])
import diagnostics.replay_dynamic_trial
assert importlib.util.find_spec("panda_manipulation").origin == before
""",
            str(overlay),
            str(ROOT / "scripts"),
        ],
        check=True,
        cwd=tmp_path,
    )
