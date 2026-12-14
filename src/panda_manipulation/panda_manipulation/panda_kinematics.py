"""Lightweight Franka Panda kinematics used by grasp-candidate diagnostics."""

from __future__ import annotations

from math import cos, pi, sin
from typing import Dict, Iterable, Sequence, Tuple

import numpy as np


PANDA_ARM_JOINTS = tuple(f"panda_joint{index}" for index in range(1, 8))

# Modified Denavit-Hartenberg parameters for the seven Panda revolute joints.
# The final fixed row places the tool point at the nominal flange offset.
PANDA_MDH = (
    (0.0, 0.0, 0.333),
    (0.0, -pi / 2.0, 0.0),
    (0.0, pi / 2.0, 0.316),
    (0.0825, pi / 2.0, 0.0),
    (-0.0825, -pi / 2.0, 0.384),
    (0.0, pi / 2.0, 0.0),
    (0.088, pi / 2.0, 0.0),
)
PANDA_FLANGE_OFFSET_M = 0.107


def _modified_dh_transform(a: float, alpha: float, d: float, theta: float):
    ca, sa = cos(alpha), sin(alpha)
    ct, st = cos(theta), sin(theta)
    return np.array(
        (
            (ct, -st, 0.0, a),
            (st * ca, ct * ca, -sa, -d * sa),
            (st * sa, ct * sa, ca, d * ca),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=float,
    )


def ordered_panda_positions(
    joint_names: Sequence[str],
    joint_positions: Sequence[float],
) -> Tuple[float, ...]:
    """Return seven Panda arm positions in canonical joint order."""
    position_by_name: Dict[str, float] = {
        str(name): float(value)
        for name, value in zip(joint_names, joint_positions)
    }
    missing = [name for name in PANDA_ARM_JOINTS if name not in position_by_name]
    if missing:
        raise ValueError("missing Panda arm joints: " + ", ".join(missing))
    return tuple(position_by_name[name] for name in PANDA_ARM_JOINTS)


def panda_tool_position(joint_positions: Iterable[float]) -> np.ndarray:
    """Compute the nominal Panda flange position from seven joint angles."""
    positions = tuple(float(value) for value in joint_positions)
    if len(positions) != len(PANDA_MDH):
        raise ValueError("expected seven Panda arm joint positions")
    transform = np.eye(4, dtype=float)
    for position, (a, alpha, d) in zip(positions, PANDA_MDH):
        transform = transform @ _modified_dh_transform(a, alpha, d, position)
    flange = np.eye(4, dtype=float)
    flange[2, 3] = PANDA_FLANGE_OFFSET_M
    transform = transform @ flange
    return transform[:3, 3].copy()


def panda_translational_jacobian(
    joint_positions: Iterable[float],
    epsilon: float = 1e-5,
) -> np.ndarray:
    """Estimate the 3x7 translational Jacobian with central differences."""
    positions = np.asarray(tuple(joint_positions), dtype=float)
    if positions.shape != (7,):
        raise ValueError("expected seven Panda arm joint positions")
    step = float(epsilon)
    if step <= 0.0:
        raise ValueError("epsilon must be positive")
    jacobian = np.zeros((3, 7), dtype=float)
    for index in range(7):
        upper = positions.copy()
        lower = positions.copy()
        upper[index] += step
        lower[index] -= step
        jacobian[:, index] = (
            panda_tool_position(upper) - panda_tool_position(lower)
        ) / (2.0 * step)
    return jacobian


def panda_translational_manipulability(
    joint_names: Sequence[str],
    joint_positions: Sequence[float],
) -> Dict[str, float]:
    """Return translational manipulability volume and isotropy in [0, 1]."""
    ordered = ordered_panda_positions(joint_names, joint_positions)
    singular_values = np.linalg.svd(
        panda_translational_jacobian(ordered), compute_uv=False
    )
    largest = float(singular_values[0]) if singular_values.size else 0.0
    smallest = float(singular_values[-1]) if singular_values.size else 0.0
    isotropy = smallest / largest if largest > 1e-12 else 0.0
    volume = float(np.prod(singular_values))
    return {
        "translational_manipulability": max(0.0, volume),
        "translational_isotropy": max(0.0, min(1.0, isotropy)),
        "minimum_singular_value": max(0.0, smallest),
    }
