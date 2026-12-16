"""Named, fixed Panda joint tasks for source-bound conditioning comparisons."""

from copy import deepcopy
import math


JOINT_FIXTURES = {
    'baseline': {
        'start_positions': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
        'goal_positions': [0.20, -0.60, 0.10, -2.10, 0.10, 1.70, 0.90],
        'transfer_positions': [-0.75, -0.55, 0.25, -2.05, -0.10, 1.75, 0.50],
    },
    'mirrored': {
        'start_positions': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
        'goal_positions': [-0.20, -0.60, -0.10, -2.10, -0.10, 1.70, 0.67],
        'transfer_positions': [0.75, -0.55, -0.25, -2.05, 0.10, 1.75, 1.07],
    },
    'wide': {
        'start_positions': [0.35, -0.65, 0.10, -2.15, -0.10, 1.60, 0.70],
        'goal_positions': [0.60, -0.40, -0.15, -1.70, 0.20, 1.40, 1.20],
        'transfer_positions': [-0.80, -0.90, 0.35, -2.15, -0.30, 1.90, 0.30],
    },
}


# The first 40 held-out problems vary all three joint vectors independently.
# Keep the named v1 fixtures and the original matrix/seed order unchanged.
V13_FAMILIES = (
    ("baseline", "none"), ("wide", "barrier"), ("mirrored", "barrier"),
    ("wide", "none"), ("baseline", "barrier"),
)


def v13_case(index):
    if type(index) is not int or not 0 <= index < 40:
        raise ValueError("v1.3 held-out case index")
    base, scene = V13_FAMILIES[index % len(V13_FAMILIES)]
    name = f"v13_{index + 1:02d}_{base}_{scene}"
    return name, base, scene, 1301001 + 37 * index


def split_case(index):
    """Two disjoint blocks of 40. Only the first is initially eligible."""
    if type(index) is not int or not 0 <= index < 80:
        raise ValueError("v1.3 stratified case index")
    base, scene = V13_FAMILIES[index % len(V13_FAMILIES)]
    name = f"v13s_{index + 1:02d}_{base}_{scene}"
    return name, base, scene, 1303001 + 41 * index


def dual_case(index):
    if type(index) is not int or not 0 <= index < 80:
        raise ValueError("v1.3 dual-reference case index")
    base, scene = V13_FAMILIES[index % len(V13_FAMILIES)]
    return f"v13q_{index + 1:02d}_{base}_{scene}", base, scene, 1309001 + index * 43


def _held_out_fixture(index, split=False, dual=False):
    from hashlib import sha256
    if dual:
        name, base, _, _ = dual_case(index)
        domain = "v13-layout-dual-01"
    else:
        name, base, _, _ = split_case(index) if split else v13_case(index)
        domain = "v13-layout-split-01" if split else "v13-layout-01"
    result = deepcopy(JOINT_FIXTURES[base])
    for key, values in result.items():
        for joint, angle in enumerate(values):
            identity = f"{domain}/{name}/{key}/{joint}"
            draw = int.from_bytes(sha256(identity.encode("ascii")).digest()[:4], "big")
            values[joint] = round(angle + 0.08 * (draw / 2**31 - 1.0), 5)
    return name, result


JOINT_FIXTURES.update(_held_out_fixture(index) for index in range(40))
JOINT_FIXTURES.update(_held_out_fixture(index, split=True) for index in range(80))
JOINT_FIXTURES.update(_held_out_fixture(index, dual=True) for index in range(80))


def joint_fixture(name):
    """Return a defensive copy; actual bounds/collision checks use the robot model."""
    if name not in JOINT_FIXTURES:
        raise ValueError(f'unknown Panda joint fixture: {name}')
    fixture = deepcopy(JOINT_FIXTURES[name])
    if any(len(values) != 7 or any(type(v) not in (int, float) or not math.isfinite(v)
                                 for v in values) for values in fixture.values()):
        raise ValueError('Panda joint fixtures require seven finite numeric positions')
    return fixture


def fixture_result_errors(result, fixture):
    """Require effective native start/goal vectors, including on failed planning."""
    errors = []
    for key, expected in fixture.items():
        values = result.get(key)
        if not isinstance(values, list) or len(values) != 7 or any(
            type(v) not in (int, float) or not math.isfinite(v) or abs(v - e) > 1e-6
            for v, e in zip(values, expected)
        ):
            errors.append(f'effective {key} differs from the requested joint fixture')
    return errors
