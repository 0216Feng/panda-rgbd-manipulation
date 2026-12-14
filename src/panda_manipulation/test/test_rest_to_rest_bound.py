import pytest

from panda_manipulation.rest_to_rest_bound import minimum_duration, reach


@pytest.mark.parametrize('duration', [0., .25, 2., 5., 40.])
def test_inverse_at_both_speed_regimes(duration):
    distance = reach(duration, .5, .5)
    assert minimum_duration(0., distance, 0., 0., .5, .5) == pytest.approx(duration)


def test_asymmetric_interval_uses_near_face():
    assert minimum_duration(4., 1., .2, 1., 1., 1.) == 3.
    assert minimum_duration(0., 1., .75, .1, 1., 1.) == 1.
    assert minimum_duration(.8, 1., .75, .1, 1., 1.) == 0.


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 0., -1.])
def test_invalid_caps(bad):
    with pytest.raises(ValueError):
        reach(40., bad, .5)
