"""The release checks must fail closed when evidence is altered."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import verify_v130_planning as gate


def screens():
    return [gate.read(gate.COST / f"round-{i:02}.json") for i in (1, 2)]


def test_speed_is_recomputed_from_call_counts():
    stats = gate.speed_gate(screens())
    assert stats["reduction"] == pytest.approx(0.7255761060069535)
    assert stats["spot_checks"] == 167798
    assert 0 < stats["max_relative_error"] < 1e-8


@pytest.mark.parametrize("mutation", ["speed", "identity", "error", "coverage", "reused"])
def test_broken_kernel_evidence(mutation):
    runs = screens()
    trial = runs[0]["fast"][0]
    target = trial["stages"][2]
    if mutation == "speed":
        target["objective_ns"] *= 8
        target["ns_per_call"] = target["objective_ns"] / target["calls"]
    if mutation == "identity":
        trial["seed"] += 1
    if mutation == "error":
        target["max_relative_error"] = 1.01e-8
    if mutation == "coverage":
        target["checks"] -= 1
    if mutation == "reused":
        runs[1] = runs[0]
    with pytest.raises(ValueError):
        gate.speed_gate(runs)


def test_wrong_planner_and_order_never_pass_as_native_screens():
    old = gate.read(gate.ROOT / "docs/releases/v1.3-split/forward.json")
    with pytest.raises((KeyError, ValueError)):
        gate.check_screen(old, "forward", old["commit"])


def test_summary_change_is_detected():
    from diagnostics.archive_v13_split import agrees

    assert not agrees(dict(passed=True), dict(passed=False))
    assert not agrees(dict(pairs=20), dict(pairs=19))


def test_release_record_includes_exact_replay_and_both_builds():
    data = gate.read(gate.DATA.parent / "v1.3.0-status.json")
    registration = gate.read(gate.DATA / "registration.json")["primary"]
    result = gate.verify()
    assert result["planning_decision"]["passed"]
    data["software"]["private_replay"]["remaining"] = 1
    with pytest.raises(ValueError, match="incomplete regression"):
        gate.check_readiness(data, result, registration)
    data["software"]["private_replay"]["remaining"] = 0
    data["software"]["defaults"]["commands_sent"] = 1
    with pytest.raises(ValueError, match="installation checks"):
        gate.check_readiness(data, result, registration)
