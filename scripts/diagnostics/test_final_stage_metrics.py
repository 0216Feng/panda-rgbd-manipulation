import json

import pytest

from final_stage_metrics import MARKER, ORDER, final_stages


def make_case():
    task = dict(
        final_state="SUCCESS",
        validated_motion_stage_count=3,
        stage_names=ORDER.copy(),
        trajectory_validation_passed=True,
        conditioning_metrics_valid=True,
        scene_object_count=1,
        conditioning_joint_path_length_l2_rad=3.0,
        conditioning_integrated_cost=6.0,
        minimum_clearance_m=0.007,
    )
    rows = [
        dict(name=name, length_rad=1.0, cost=2.0, clearance_m=0.00700045 + i / 1000)
        for i, name in enumerate(ORDER)
    ]
    return task, rows


def test_logging_and_roundoff():
    task, rows = make_case()
    assert final_stages("[INFO] " + MARKER + json.dumps(rows) + "\x1b[0m\nother", task) == rows
    task["scene_object_count"] = 0
    task["minimum_clearance_m"] = None
    for r in rows:
        r["clearance_m"] = None
    assert final_stages(MARKER + json.dumps(rows), task) == rows


def test_failed_trials_have_no_final_path():
    task, rows = make_case()
    task["final_state"] = "FAILED"
    assert final_stages("timeout", task) == []
    with pytest.raises(ValueError):
        final_stages(MARKER + json.dumps(rows), task)


@pytest.mark.parametrize(
    "key,wrong",
    [
        ("cost", 2.000001),
        ("length_rad", 0.99),
        ("cost", float("nan")),
        ("clearance_m", None),
        ("clearance_m", 0.003),
        ("length_rad", True),
        ("name", ORDER[1]),
    ],
)
def test_tampered_stage(key, wrong):
    task, rows = make_case()
    rows[0][key] = wrong
    with pytest.raises(ValueError):
        final_stages(MARKER + json.dumps(rows), task)


def test_missing_or_duplicate_record():
    task, rows = make_case()
    for count in [0, 2]:
        with pytest.raises(ValueError):
            final_stages((MARKER + json.dumps(rows) + "\n") * count, task)
