"""No-motion counterexamples for dynamic demo event accounting."""

from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts/diagnostics"))
from check_dynamic_evidence import audit, main


def fixture():
    alert = dict(
        event="trajectory_invalidated",
        step="ompl_to_pre_grasp",
        trajectory_index=3,
        check_latency_s=0.002,
        collision_lead_time_s=0.25,
        obstacle=dict(
            state="TRACKING", frame_id="panda_link0", cluster_points=50, center=[0.5, -0.12, 0.15]
        ),
    )
    event = deepcopy(alert)
    event.update(
        received_time_ns=1000000000,
        cancel_accepted=True,
        cancel_response_time_ns=1010000000,
        cancel_ack_latency_s=0.01,
        replan_started_time_ns=1200000000,
        replan_trigger_latency_s=0.2,
    )
    return dict(
        trajectory_safety_monitor=alert,
        dynamic_obstacle_perception_validator=dict(
            final_state="SUCCESS",
            samples=8,
            skipped_initial_samples=5,
            mean_error_m=0.01,
            max_error_m=0.02,
            tracking_span_m=0.09,
        ),
        gazebo_pick_pipeline=dict(
            final_state="SUCCESS", dynamic_replan_count=1, dynamic_replan_events=[event]
        ),
        gazebo_pick_validator=dict(
            final_state="SUCCESS",
            pipeline_state="SUCCESS",
            lift_delta_m=0.12,
            place_error_m=0.002,
            final_tilt_deg=0.01,
        ),
    )


def render(items):
    return "".join(
        f"[proc-1] [INFO] [99.20] [{node}]: {json.dumps(value)}\n" for node, value in items
    ).encode()


def check(raw):
    return audit(raw, samples=8, min_span=0.08, skip=5)


def test_supported_events_do_not_claim_measured_stop_or_formal_credit(tmp_path, capsys):
    raw = render(fixture().items())
    path = tmp_path / "capture.log"
    path.write_bytes(raw)
    assert (
        main([str(path), "--required-samples", "8", "--minimum-span-m", ".08", "--skip", "5"]) == 0
    )
    result = json.loads(capsys.readouterr().out)
    assert result == check(raw) and result["state"] == "CONSISTENT"
    assert result["physical_credit"] == result["motion_commands"] == 0
    assert result["standstill_independently_verified"] is False
    assert path.read_bytes() == raw


@pytest.mark.parametrize(
    "fault,code",
    [
        ("lost_pipeline", "MISSING_TERMINAL"),
        ("lost_placement", "MISSING_TERMINAL"),
        ("lost_perception", "MISSING_TERMINAL"),
        ("duplicate", "MULTIPLE_TERMINALS"),
        ("unknown", "INVALID_HAZARD"),
        ("wrong_step", "UNMATCHED_HAZARD"),
        ("unrelated", "UNMATCHED_HAZARD"),
        ("wrong_frame", "TRACK_MISSING"),
        ("no_cluster", "TRACK_MISSING"),
        ("missing", "EVENT_COUNT"),
        ("zero", "EVENT_COUNT"),
        ("fractional_count", "EVENT_COUNT"),
        ("repeat", "EVENT_COUNT"),
        ("no_ack", "CANCEL_UNCONFIRMED"),
        ("denied", "CANCEL_UNCONFIRMED"),
        ("numeric_ack", "CANCEL_UNCONFIRMED"),
        ("early_ack", "INVALID_CHRONOLOGY"),
        ("late_ack", "INVALID_CHRONOLOGY"),
        ("stale", "TIMING_MISMATCH"),
        ("negative", "TIMING_MISMATCH"),
        ("nan", "NONFINITE"),
        ("few", "INVALID_TRACKING_WINDOW"),
        ("short", "INVALID_TRACKING_WINDOW"),
        ("imprecise", "INVALID_TRACKING_WINDOW"),
        ("bad_lift", "INVALID_MEASUREMENTS"),
        ("bad_place", "INVALID_MEASUREMENTS"),
        ("bad_tilt", "INVALID_MEASUREMENTS"),
        ("failed", "FAILED_TERMINAL"),
        ("malformed", "TRUNCATED_JSON"),
        ("duplicate_key", "DUPLICATE_KEY"),
    ],
)
def test_missing_invalid_or_contradictory_records(fault, code):
    d = fixture()
    a = d["trajectory_safety_monitor"]
    t = d["gazebo_pick_pipeline"]
    b = t["dynamic_replan_events"][0]
    p = d["dynamic_obstacle_perception_validator"]
    g = d["gazebo_pick_validator"]
    if fault == "lost_pipeline":
        del d["gazebo_pick_pipeline"]
    if fault == "lost_placement":
        del d["gazebo_pick_validator"]
    if fault == "lost_perception":
        del d["dynamic_obstacle_perception_validator"]
    if fault == "unknown":
        a["event"] = "unrelated"
    if fault == "wrong_step":
        b["step"] = "ompl_other"
    if fault == "unrelated":
        b["obstacle"]["center"][1] = 0.55
    if fault == "wrong_frame":
        a["obstacle"]["frame_id"] = "other"
    if fault == "no_cluster":
        a["obstacle"]["cluster_points"] = 0
    if fault == "missing":
        del d["trajectory_safety_monitor"]
    if fault == "zero":
        t["dynamic_replan_count"] = 0
    if fault == "fractional_count":
        t["dynamic_replan_count"] = 1.0
    if fault == "no_ack":
        del b["cancel_accepted"]
    if fault == "denied":
        b["cancel_accepted"] = False
    if fault == "numeric_ack":
        b["cancel_accepted"] = 1
    if fault == "early_ack":
        b["cancel_response_time_ns"] = 900000000
    if fault == "late_ack":
        b["cancel_response_time_ns"] = 1300000000
    if fault == "stale":
        b["replan_trigger_latency_s"] = 4
    if fault == "negative":
        b["cancel_ack_latency_s"] = -0.1
    if fault == "nan":
        a["check_latency_s"] = float("nan")
    if fault == "few":
        p["samples"] = 7
    if fault == "short":
        p["tracking_span_m"] = 0.079
    if fault == "imprecise":
        p["mean_error_m"] = 0.03
        p["max_error_m"] = 0.08
    if fault == "bad_lift":
        g["lift_delta_m"] = 0.01
    if fault == "bad_place":
        g["place_error_m"] = 0.081
    if fault == "bad_tilt":
        g["final_tilt_deg"] = True
    if fault == "failed":
        t.update(final_state="FAILED", failure_reason="pre-grasp rejected")
    raw = render(d.items())
    if fault == "duplicate":
        raw += render([("gazebo_pick_pipeline", t)])
    if fault == "repeat":
        raw += render([("trajectory_safety_monitor", a)])
    if fault == "malformed":
        raw += b'[gazebo_pick_validator]: {"final_state":'
    if fault == "duplicate_key":
        raw = raw.replace(
            b'"cancel_accepted": true', b'"cancel_accepted": false,"cancel_accepted": true'
        )
    value = check(raw)
    assert value["state"] == "REFUSED" and value["code"] == code
    if fault == "failed":
        assert value["reason"] == "pre-grasp rejected"


def test_two_acknowledgements_must_belong_to_ordered_events():
    d = fixture()
    t = d["gazebo_pick_pipeline"]
    t["dynamic_replan_count"] = 2
    second = deepcopy(t["dynamic_replan_events"][0])
    t["dynamic_replan_events"].append(second)

    def result():
        return check(
            render([("trajectory_safety_monitor", d["trajectory_safety_monitor"]), *d.items()])
        )

    assert result()["code"] == "INVALID_CHRONOLOGY"
    for k in ("received_time_ns", "cancel_response_time_ns", "replan_started_time_ns"):
        second[k] += 300000000
    assert result()["state"] == "CONSISTENT"


def test_controller_waiting_is_not_a_second_terminal():
    waiting = dict(dynamic_replan_count=0, final_state="WAITING")
    before = render([("gazebo_pick_pipeline", waiting)] * 3)
    assert check(before + render(fixture().items()))["state"] == "CONSISTENT"
    assert check(before)["code"] == "MISSING_TERMINAL"


def test_counter_without_terminal_or_feedback_is_not_owned_evidence():
    raw = render(fixture().items())
    result = audit(raw, samples=8, min_span=0.08, skip=5, require_owned=True)
    assert result["state"] == "REFUSED" and result["code"] == "INCOMPLETE_STOP"
