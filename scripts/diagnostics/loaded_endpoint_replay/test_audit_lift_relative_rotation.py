from math import pi

import pytest

from audit_lift_relative_rotation import rotation_bounds


def test_relative_angle_bounds_from_rotation_metric():
    assert rotation_bounds(.5, 0.) == [.5, .5]
    assert rotation_bounds(.5, .03) == pytest.approx([.47, .53])
    assert rotation_bounds(.03, .5) == pytest.approx([.47, .53])
    assert rotation_bounds(pi, .5) == [pi-.5, pi]


@pytest.mark.parametrize('invalid', [float('nan'), float('inf'), -1., pi+.01])
def test_rejects_invalid_rotation_magnitudes(invalid):
    with pytest.raises(ValueError, match='invalid rotation'):
        rotation_bounds(invalid, 0.)
