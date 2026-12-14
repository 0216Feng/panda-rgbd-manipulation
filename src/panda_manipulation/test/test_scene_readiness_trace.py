import json
from types import SimpleNamespace

import pytest

from panda_manipulation.scene_readiness_trace import (
    INITIAL_TRANSITIONS, MAX_DETAIL_LENGTH, MAX_MISSING_IDS, MAX_TRANSITIONS, SceneReadinessTrace,
)
from panda_manipulation.start_scene_admission import DISCOVERY_ENDPOINTS, DISCOVERY_READINESS_POLICY


def test_truncation_keeps_early_and_recent_causes_in_order():
    trace = SceneReadinessTrace(5.0)
    for index in range(50):
        trace.record("waiting", 5.0 - index * 0.1, detail=f"reason-{index}")
    trace.record("deadline", -0.001, detail="before scene read")
    report = trace.snapshot()
    early = report["transitions"][:INITIAL_TRANSITIONS]
    assert [item["detail"] for item in early] == [f"reason-{i}" for i in range(INITIAL_TRANSITIONS)]
    assert len(report["transitions"]) == MAX_TRANSITIONS
    assert report["omitted_transitions"] == 51 - MAX_TRANSITIONS
    assert report["transitions"][-2]["detail"] == "reason-49"
    assert report["latest"] == report["transitions"][-1]
    assert report["latest"]["last_elapsed_s"] == 5.001


def test_repetition_is_compressed_and_snapshots_are_independent():
    trace = SceneReadinessTrace(5.0)
    for index in range(30):
        trace.record("waiting", 5.0 - index * 0.1,
                     detail="x" * (MAX_DETAIL_LENGTH + 1), missing=map(str, range(100)))
    snapshot = trace.snapshot()
    assert len(snapshot["transitions"]) == 1
    event = snapshot["latest"]
    assert event["observations"] == 30
    assert event["first_elapsed_s"] == 0.0
    assert event["last_elapsed_s"] == 2.9
    assert len(event["detail"]) == MAX_DETAIL_LENGTH
    assert len(event["missing"]) == MAX_MISSING_IDS
    event["detail"] = "changed"
    assert trace.snapshot()["latest"]["detail"] == "x" * MAX_DETAIL_LENGTH


def reply(missing, success):
    return SimpleNamespace(success=success,message=json.dumps({
        "policy": DISCOVERY_READINESS_POLICY, "missing": missing,
        "authority_reads_started": False, "motion_commanded": False,
    }))


@pytest.mark.parametrize("missing", [[], ["/compute_fk"], ["/panda_static_scene_ready", "/compute_fk"]])
def test_provider_report_keeps_exact_known_missing_dependencies(missing):
    trace = SceneReadinessTrace(5.0)
    trace.record_discovery_reply(reply(missing, not missing), 4.5,
                                 policy=DISCOVERY_READINESS_POLICY, endpoints=DISCOVERY_ENDPOINTS)
    assert trace.snapshot()["latest"]["missing"] == missing
    assert trace.snapshot()["latest"]["detail"] == (
        "provider missing dependencies" if missing else "provider ready"
    )


@pytest.mark.parametrize("bad_reply", [
    SimpleNamespace(success=True,message="{"),
    SimpleNamespace(success=True,message="x" * 1025),
    reply(["/unknown_provider"], False),
    reply(["/compute_fk"], True),
])
def test_invalid_provider_report_does_not_launder_missing_or_ready_information(bad_reply):
    trace = SceneReadinessTrace(5.0)
    trace.record_discovery_reply(bad_reply, 4.0, policy=DISCOVERY_READINESS_POLICY, endpoints=DISCOVERY_ENDPOINTS)
    event = trace.snapshot()["latest"]
    assert event["detail"].startswith("unrecognized") and event["missing"] == []
