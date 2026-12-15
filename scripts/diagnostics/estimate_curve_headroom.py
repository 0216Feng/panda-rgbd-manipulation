#!/usr/bin/env python3
"""Estimate local integral-cost headroom on named training templates. No motion or collision claims."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from panda_manipulation.conditioning_fixtures import joint_fixture


def vector(node, name):
    return np.fromstring(node.get(name, "0 0 0"), sep=" ")


class Model:
    def __init__(self, file):
        robot = ET.parse(file).getroot()
        self.chain = []
        bounds = []
        for i in range(1, 9):
            joint = robot.find(f"joint[@name='panda_joint{i}']")
            if joint is None or joint.find("child").get("link") != f"panda_link{i}":
                raise ValueError("unexpected Panda chain")
            origin = joint.find("origin")
            self.chain.append(
                (
                    vector(origin, "xyz"),
                    Rotation.from_euler("xyz", vector(origin, "rpy")).as_matrix(),
                )
            )
            if i == 8:
                if joint.get("type") != "fixed":
                    raise ValueError("wrong tip")
                continue
            if not np.array_equal(vector(joint.find("axis"), "xyz"), [0, 0, 1]):
                raise ValueError("expected Z revolute joint")
            limits = joint.find("safety_controller")
            bounds.append([float(limits.get(k)) for k in ("soft_lower_limit", "soft_upper_limit")])
        self.lo, self.hi = np.asarray(bounds).T

    def density(self, q):
        if not np.isfinite(q).all() or np.any(q < self.lo) or np.any(q > self.hi):
            raise ValueError("out of bounds")
        count = len(q)
        p = np.zeros((count, 3))
        R = np.broadcast_to(np.eye(3), (count, 3, 3))
        origins, axes = [], []
        for i, (offset, rot) in enumerate(self.chain):
            p = p + R @ offset
            if i == 7:
                break
            R = R @ rot
            origins.append(p)
            axes.append(R[:, :, 2].copy())
            a, b = R[:, :, 0].copy(), R[:, :, 1].copy()
            c, s = np.cos(q[:, i : i + 1]), np.sin(q[:, i : i + 1])
            R[:, :, 0], R[:, :, 1] = c * a + s * b, c * b - s * a
        jac = np.cross(np.stack(axes, axis=1), p[:, None, :] - np.stack(origins, axis=1))
        sigma = np.linalg.svd(jac, compute_uv=False)[:, -1]
        margin = np.min(np.minimum(q - self.lo, self.hi - q) / (self.hi - self.lo), axis=1)
        return 1 + 2 * 0.05 / (0.05 + sigma) + 1 - 2 * margin


def cost(model, points):
    length = np.linalg.norm(np.diff(points, axis=0), axis=1)
    rho = model.density(points)
    return float(np.dot(length, (rho[:-1] + rho[1:]) / 2))


def fit(model, a, b):
    def curve(v, n):
        t = np.linspace(0, 1, n + 1)[:, None]
        q = a + t * (b - a) + np.sin(t * np.arange(1, 3) * np.pi) @ v.reshape(2, 7)
        q[0], q[-1] = a, b
        return q

    zero = np.zeros(14)

    def loss(v):
        try:
            return cost(model, curve(v, 36))
        except ValueError:
            return 1e6

    result = minimize(
        loss,
        zero,
        bounds=[(-0.25, 0.25)] * 14,
        method="L-BFGS-B",
        options=dict(maxiter=65, ftol=1e-10),
    )
    proposed = curve(result.x, 500)
    if np.max(np.abs(np.diff(proposed, axis=0))) > 0.01:
        raise ValueError("insufficient sampling")
    return dict(
        straight=cost(model, curve(zero, 500)),
        curve=cost(model, proposed),
        coarse=cost(model, curve(result.x, 250)),
        converged=bool(result.success),
        iterations=int(result.nit),
        weights=result.x.tolist(),
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", required=True, type=Path)
    options = cli.parse_args()
    from ament_index_python.packages import get_package_share_directory

    urdf = (
        Path(get_package_share_directory("moveit_resources_panda_description")) / "urdf/panda.urdf"
    )
    model = Model(urdf)
    runs = {}
    for name in ("baseline", "wide"):
        f = joint_fixture(name)
        a, b, c = [
            np.asarray(f[key])
            for key in ("start_positions", "goal_positions", "transfer_positions")
        ]
        rows = [fit(model, x, y) for x, y in [(a, b), (b, c), (c, a)]]
        base = sum(x["straight"] for x in rows)
        curved = sum(x["curve"] for x in rows)
        runs[name] = dict(stages=rows, straight=base, curve=curved, gain=1 - curved / base)
        print(name, base, curved, 1 - curved / base, [r["converged"] for r in rows])
    with options.output.open("x") as stream:
        json.dump(
            dict(
                urdf_sha256=sha256(urdf.read_bytes()).hexdigest(),
                runs=runs,
                collision_checked=False,
                planning_credit=0,
            ),
            stream,
            indent=2,
            allow_nan=False,
        )


if __name__ == "__main__":
    main()
