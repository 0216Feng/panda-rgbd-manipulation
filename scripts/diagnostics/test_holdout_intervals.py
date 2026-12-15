import json
import pytest

from replay_holdout_intervals import ARCHIVE, replay
from report_v13_holdout import median_interval


def test_signed_intervals_use_outward_integer_ranks():
    assert median_interval([]) == dict(n=0, median=None, median_sign95=None)
    assert median_interval([1, 2, 3, 4, 5])["median_sign95"] is None
    assert median_interval([4, 6, 1, 3, 5, 2])["median_sign95"] == [1, 6]
    assert median_interval(list(range(1, 21)))["median_sign95"] == [6, 15]
    assert median_interval([0] * 40)["median_sign95"] == [0, 0]
    with pytest.raises(ValueError):
        median_interval([float("inf")])


def test_original_decision_and_different_denominators():
    data = replay()
    assert not data["passed"] and not data["registered_gates"]["cost"]
    staged = data["arms"]["staged"]
    assert staged["timeout_trials"] == 0 and staged["timeout_wilson95"][0] == 0
    assert staged["timeout_wilson95"][1] == pytest.approx(0.0876216012)
    assert staged["first_exact_s"]["n"] == 120
    assert staged["stage_first_exact_s"]["transfer"]["n"] == 40
    assert staged["first_exact_median_task_bootstrap95"] == pytest.approx(
        [0.0094164795, 0.0715927515]
    )
    assert staged["solved_quality"]["clearance"]["n"] == 24
    for name in ("accelerated", "upstream"):
        arm = data["arms"][name]
        assert arm["first_exact_s"]["n"] == 0
        assert arm["first_exact_median_task_bootstrap95"] is None
        assert all(s["n"] == 0 for s in arm["stage_first_exact_s"].values())
    matched = data["candidate_minus_upstream"]["staged"]
    assert matched["clearance"]["n"] == 4 and matched["clearance"]["median_sign95"] is None
    assert matched["planning_interface_s"]["n"] == 20
    assert matched["planning_interface_s"]["median"] == pytest.approx(-8.900687)


def test_different_evidence_cannot_replace_original(tmp_path):
    for name in ("trials.csv", "summary.json"):
        (tmp_path / name).write_bytes((ARCHIVE / name).read_bytes())
    (tmp_path / "trials.csv").write_bytes((tmp_path / "trials.csv").read_bytes()[:-1])
    with pytest.raises(ValueError, match="changed original"):
        replay(tmp_path)


def test_published_numbers_reproducible():
    def compare(actual, expected):
        if isinstance(expected, dict):
            assert actual.keys() == expected.keys()
            for k, v in expected.items():
                compare(actual[k], v)
        elif isinstance(expected, (float, list)):
            assert actual == pytest.approx(expected, rel=1e-12, abs=1e-14)
        else:
            assert actual == expected

    compare(replay(), json.loads((ARCHIVE / "intervals.json").read_bytes()))
