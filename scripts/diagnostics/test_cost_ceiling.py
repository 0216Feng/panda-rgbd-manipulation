"""Cross-check the fixed Panda bound without ROS, planning or access to raw trials."""

from fractions import Fraction
import json
from math import cos, sin, pi

import numpy as np
import pytest

import check_cost_ceiling as bound


def test_frozen_result():
    actual = bound.analyze()
    published = json.loads(bound.TRIALS.with_name("ceiling.json").read_bytes())
    cert = actual.pop("certificate")
    ref = published.pop("certificate")
    # LAPACK implementations can propose different valid witnesses.
    for info in (cert, ref):
        assert 0 < info.pop("corner_max") < 0.075
    assert cert == ref and actual == published
    assert len(actual["cases"]) == 20
    assert actual["median_upper_ppm"] == 38660.5
    assert sum(r["case"].endswith("_none") for r in actual["cases"]) == 16
    for r in actual["cases"]:
        assert (r["reduction_upper_ppm"] < 50000) == r["case"].endswith("_none")


def test_changed_matrix_rejected(monkeypatch, tmp_path):
    changed = tmp_path / "trials.csv"
    changed.write_bytes(bound.TRIALS.read_bytes().replace(b"4.382757", b"4.382758"))
    monkeypatch.setattr(bound, "TRIALS", changed)
    with pytest.raises(ValueError, match="holdout"):
        bound.analyze()
    with pytest.raises(ValueError, match="targets"):
        bound.target_digest({})


def test_constants_are_outward():
    k = max(Fraction(20000, hi - lo) for lo, hi in zip(bound.LOW, bound.HIGH))
    assert k < Fraction(648, 1000)
    assert k**2 < 12 * Fraction(188, 1000) ** 2
    assert 1 + Fraction(100, 50 + 285) > Fraction(1298500, 1000000)
    for index, (lo, hi) in enumerate(bound.BOXES, 3):
        assert lo * 1000 <= bound.LOW[index] < bound.HIGH[index] <= hi * 1000
    for d, limit in zip([59, 20, 20], [7, 2, 2]):
        assert 2 * (5 * d**2 + d * sum([100, 68, 59, 20, 20])) < limit * 100**2


def test_unsafe_inputs_rejected():
    with pytest.raises(ValueError, match="coincident"):
        bound.stage_lower([0] * 7, [0] * 7, False)
    with pytest.raises(ValueError, match="endpoints"):
        bound.units([1e-9] * 7)
    with pytest.raises(ValueError, match="angle"):
        bound.trig(Fraction(41, 10), 0)


def independent_jacobian(q):
    # All 7 axes in world coordinates, including the non-ideal URDF rolls.
    origins, axes = [], []
    r, p = np.eye(3), np.zeros(3)
    offsets = [
        (0, 0, 0.333),
        (0, 0, 0),
        (0, -0.316, 0),
        (0.0825, 0, 0),
        (-0.0825, 0.384, 0),
        (0, 0, 0),
        (0.088, 0, 0),
    ]
    for i, (offset, sign, angle) in enumerate(zip(offsets, [0, -1, 1, 1, -1, 1, 1], q)):
        p = p + r @ offset
        roll = sign * 1.57079632679
        r = r @ [[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]]
        origins.append(p)
        axes.append(r[:, 2])
        r = r @ [[cos(angle), -sin(angle), 0], [sin(angle), cos(angle), 0], [0, 0, 1]]
        if i == 2:
            basis = r
    tip = p + r @ [0, 0, 0.107]
    columns = np.cross(axes, tip - origins).T
    return basis.T @ columns


def test_fixed_point_dominates_full_jacobian_at_vertices():
    rng = np.random.default_rng(13013)
    idx = rng.integers(0, 65, (256, 3))
    proxy = bound.gram(idx, bound.table()) / bound.S
    for choice, m in zip(idx, proxy):
        q = rng.uniform(-pi, pi, 7)
        q[3:6] = [(lo + (hi - lo) * j / 64) / 10 for (lo, hi), j in zip(bound.BOXES, choice)]
        j = independent_jacobian(q)
        assert np.linalg.eigvalsh(m - j @ j.T)[0] >= -1e-6


@pytest.mark.parametrize("first", [True, False])
def test_nearby_endpoints_and_curved_paths(first):
    rng = np.random.default_rng(313)
    targets = bound.joint_fixture("v13_01_baseline_none")
    a, b = targets["start_positions"], targets["goal_positions"]
    lower = bound.stage_lower(a, b, first) / bound.UNIT
    lo, hi = np.array(bound.LOW) / 10000, np.array(bound.HIGH) / 10000
    for _ in range(8):
        start = a + rng.choice([-1, 1], 7) * (0.001 if first else 0.002)
        end = b + rng.choice([-1, 1], 7) * 0.001
        t = np.linspace(0, 1, 101)[:, None]
        path = (1 - t) * start + t * end + np.sin(pi * t) * rng.normal(0, 0.009, 7)
        sigma = np.linalg.svd([independent_jacobian(q) for q in path], compute_uv=False)[:, -1]
        margin = np.max(np.abs((2 * path - lo - hi) / (hi - lo)), axis=1)
        density = 1 + 0.1 / (0.05 + sigma) + margin
        length = np.linalg.norm(np.diff(path, axis=0), axis=1)
        assert lower < length @ ((density[1:] + density[:-1]) / 2)
