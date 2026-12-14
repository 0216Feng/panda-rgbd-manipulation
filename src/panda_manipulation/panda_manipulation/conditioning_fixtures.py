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
