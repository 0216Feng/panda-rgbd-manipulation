#!/usr/bin/env python3
"""Bound attainable improvement on the frozen 40-input Panda study, without replanning."""
import argparse
import csv
from fractions import Fraction
from hashlib import sha256
import json
from math import ceil, factorial, isqrt
from pathlib import Path
from statistics import median
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/panda_manipulation"))
from panda_manipulation.conditioning_fixtures import v13_case, joint_fixture

S = 100_000_000
UNIT = 1_000_000
BOXES = ((-32, 1), (-30, 30), (-1, 39))  # tenths of a radian
LOW = (-28973, -17628, -28973, -30718, -28973, -175, -28973)
HIGH = (28973, 17628, 28973, 175, 28973, 37525, 28973)
TRIALS = ROOT / "docs/releases/v1.3-holdout/trials.csv"
ORIGINAL = "32d743e3d5016bbfe01eaab49be13c9368abfb218e154c79e8bd49d434c1119b"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def trig(q, offset):
    # |q| <= 4. Taylor up to degree 63 has remainder below 4^64/64!.
    require(abs(q) <= 4 and offset in (0, 1), "invalid angle")
    value = sum((-1) ** i * q ** (2 * i + offset) / factorial(2 * i + offset) for i in range(32))
    return value.numerator * S // value.denominator


def table():
    return [
        np.array(
            [
                (trig(x, 0), trig(x, 1))
                for x in [Fraction(64 * l + i * (h - l), 640) for i in range(65)]
            ],
            dtype=np.int64,
        )
        for l, h in BOXES
    ]


def gram(indices, lookup):
    # Frame 3 at joint 1. First two axes are orthogonal in the idealized model.
    count = len(indices)
    eye = np.eye(3, dtype=np.int64)
    R = np.tile(S * eye, (count, 1, 1))
    p = np.tile(np.array([0, 0, 3160], dtype=np.int64) * (S // 10000), (count, 1))
    origins = [p]
    axes = [R[:, :, 2]]
    for i, (offset, sign) in enumerate(
        [
            ([825, 0, 0], 1),
            ([-825, 3840, 0], -1),
            ([0, 0, 0], 1),
            ([880, 0, 0], 1),
            ([0, 0, 1070], 0),
        ]
    ):
        p = p + R @ np.array(offset, dtype=np.int64) // 10000
        if not sign:
            break
        # Local Rx(+/-pi/2) then Rz(q). Flange offset is along axis 7.
        R = R @ np.array([[1, 0, 0], [0, 0, -sign], [0, sign, 0]], dtype=np.int64)
        if i == 3:
            continue
        origins.append(p)
        axes.append(R[:, :, 2].copy())
        c, s = lookup[i][indices[:, i]].T
        a, b = R[:, :, 0].copy(), R[:, :, 1].copy()
        R[:, :, 0] = (c[:, None] * a + s[:, None] * b) // S
        R[:, :, 1] = (c[:, None] * b - s[:, None] * a) // S
    columns = np.cross(np.stack(axes, axis=1), p[:, None, :] - np.stack(origins, axis=1)) // S
    # Upper matrix: replace J1 J1^T + J2 J2^T by |p|^2 I - p p^T.
    return (
        np.sum(p * p, axis=1)[:, None, None] * eye
        - p[:, :, None] * p[:, None, :]
        + columns.transpose(0, 2, 1) @ columns
    ) // S


def sigma_bound():
    lookup = table()
    worst = 0
    corners = np.array(list(np.ndindex(2, 2, 2)))
    grid = np.indices((65, 65, 65)).reshape(3, -1).T
    G = np.concatenate([gram(g, lookup) for g in np.array_split(grid, 32)]).reshape(
        65, 65, 65, 3, 3
    )
    require(np.max(np.abs(G)) < 4 * S, "unexpected Gram range")
    for i in range(64):
        cell = np.indices((1, 64, 64)).reshape(3, -1).T
        cell[:, 0] = i
        nodes = cell[:, None, :] + corners
        g = G[tuple(nodes.transpose(2, 0, 1))]
        # Float eigenvectors are only proposals. Verify each rational witness
        # against all eight vertices using signed 64-bit fixed point arithmetic.
        u = np.linalg.eigh(g.mean(axis=1))[1][:, :, 0]
        require(np.isfinite(u).all() and np.max(abs(u)) <= 1.01, "invalid witness")
        u = np.rint(u * S).astype(np.int64)
        require(
            np.max(np.abs(np.sum(u * u, axis=1) - S * S)) <= S * S // 1000000, "nonunit witness"
        )
        gu = (g @ u[:, None, :, None])[:, :, :, 0] // S
        worst = max(worst, int(np.max(np.sum(gu * u[:, None, :], axis=2))))
    # Vertex allowance includes fixed-point roundoff and nominal URDF rotations.
    require(worst * 1000 < 75 * S * S, "corner bound failed")
    curvature = sum(
        Fraction(k * (hi - lo) ** 2, 800 * 64**2) for (lo, hi), k in zip(BOXES, (7, 2, 2))
    )
    ceiling = Fraction(75, 1000) + Fraction(2, 10000) + curvature
    require(ceiling < Fraction(285, 1000) ** 2, "interior bound failed")
    return dict(
        cells=64**3,
        corner_max=worst / (S * S),
        allowance=0.0002,
        curvature=float(curvature),
        sigma_upper=0.285,
    )


def units(values):
    scaled = [Fraction(str(v)) * UNIT for v in values]
    require(len(scaled) == 7 and all(v.denominator == 1 for v in scaled), "unsupported endpoints")
    return list(map(int, scaled))


def stage_lower(a, b, first):
    # All lengths and density lower bounds are rounded down in millionths.
    a, b = units(a), units(b)
    d = isqrt(sum((x - y) ** 2 for x, y in zip(a, b))) - (6000 if first else 9000)
    require(d > 0, "coincident endpoints")
    c = 1298500
    blocks = 128
    p = 0
    for j in range(1, 2 * blocks, 2):
        # Jensen lower sum for max normalized deviation along the nominal chord.
        p += max(
            abs((2 * blocks - j) * x + j * y - blocks * (lo + hi) * 100)
            * UNIT
            // (blocks * (hi - lo) * 100)
            for x, y, lo, hi in zip(a, b, LOW, HIGH)
        )
    # Lipschitz constant <= .648. Average endpoint drift <= .003 or .0045.
    f = c + p // blocks - (1944 if first else 2916)
    require(c <= f <= 2 * c, "invalid margin")
    best = 2 * d * c
    bins = 4096
    for j in range(bins):
        left = d + d * j // bins
        right = d + (d * (j + 1) + bins - 1) // bins
        slack = isqrt(right * right - d * d) + 1
        best = min(best, left * max(c, f - (188 * slack + 999) // 1000))
    return best // UNIT


def target_digest(targets=None):
    if targets is None:
        names = [v13_case(i)[0] for i in range(40)]
        targets = {name: joint_fixture(name) for name in names}
    digest = sha256(json.dumps(targets, sort_keys=True).encode()).hexdigest()
    require(
        digest == "907a56738ea89328dbe0b1d06989e6411c7ff45c2cfa4649ef1828c8405adb03",
        "changed targets",
    )
    return digest


def analyze():
    digest = target_digest()
    require(sha256(TRIALS.read_bytes()).hexdigest() == ORIGINAL, "unrecognized holdout")
    certificate = sigma_bound()
    rows = []
    with TRIALS.open() as f:
        for r in csv.DictReader(f):
            if r["method"] != "upstream" or r["solved"] != "True":
                continue
            case = r["case"]
            name, _, _, seed = v13_case(int(case.split("_")[1]) - 1)
            require(case == name and int(r["seed"]) == seed, "case identity mismatch")
            fixture = joint_fixture(case)
            a, b, c = [
                fixture[k] for k in ("start_positions", "goal_positions", "transfer_positions")
            ]
            lower = sum(
                stage_lower(x, y, i == 0) for i, (x, y) in enumerate(((a, b), (b, c), (c, a)))
            )
            nominal = Fraction(r["cost"]) * UNIT
            require(nominal.denominator == 1 and 0 < lower <= nominal + 1, "invalid reference")
            # Allow one extra reported micro-unit in favor of the candidate.
            extra = int(nominal) + 1
            upper = Fraction(extra - lower, extra)
            rows.append(
                dict(
                    case=case,
                    upstream=r["cost"],
                    lower_micro=lower,
                    reduction_upper_ppm=ceil(upper * UNIT),
                )
            )
    require(
        len(rows) == 20 and len({r["case"] for r in rows}) == 20, "original denominator changed"
    )
    caps = [r["reduction_upper_ppm"] for r in rows]
    return dict(
        scope="fixed upstream costs and nominal Panda kinematics only",
        original_sha256=ORIGINAL,
        targets_sha256=digest,
        certificate=certificate,
        cases=rows,
        below_five_percent=sum(x < 50000 for x in caps),
        median_upper_ppm=median(caps),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = analyze()
    data = json.dumps(report, indent=2, sort_keys=True, allow_nan=False)
    if args.output:
        with args.output.open("x") as out:
            out.write(data + "\n")
    print(report["certificate"], report["below_five_percent"], report["median_upper_ppm"])
