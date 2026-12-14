import pytest

from audit_reference_geometry import bound_clearance


def test_lower_bound_keeps_full_translation_not_only_one_axis():
    result = bound_clearance([0.,0.,0.],[.003,.004,0.],.011)
    assert result['translation_m']==pytest.approx(.005)
    assert result['sampled_lower_bound_m']==pytest.approx(.006)
    assert result['sampled_clearance_floor_preserved']
    assert result['remaining_above_floor_m']==pytest.approx(.001)
    assert result['sampled_lower_bound_with_extra_translation_m']==pytest.approx(.004)
    assert not result['extra_translation_is_verified_error_bound']
    assert not bound_clearance([0.,0.,0.],[.003,.004,0.],.009)['sampled_clearance_floor_preserved']


def test_invalid_clearance_and_nan_fail_closed():
    with pytest.raises(ValueError,match='invalid'):
        bound_clearance([0.,0.,0.],[0.,float('nan'),0.],.01)
    with pytest.raises(ValueError,match='invalid'):
        bound_clearance([0.,0.,0.],[0.,0.,0.],.003)
