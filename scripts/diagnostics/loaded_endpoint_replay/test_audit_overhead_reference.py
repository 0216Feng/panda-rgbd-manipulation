import pytest

from audit_overhead_reference import score


def row(x, y, residual):
    return dict(nominal_center_m=[x,y,.04], rgb_seed_xy_residual_m=residual)


def test_offset_uses_fit_only_and_preserves_held_out_failure():
    fit = [row(.5,0,[0.,.003]),row(.52,.08,[0.,.004])]
    held_out = [row(.54,-.1,[0.,-.001]),row(.54,.1,[0.,.0035])]
    result = score(fit,held_out)
    assert result['fit_median_xy_residual_m'] == pytest.approx([0.,.0035])
    assert result['stages']['fit']['offset_within_2mm'] == 2
    assert result['stages']['held_out']['offset_within_2mm'] == 1
    assert result['stages']['held_out']['offset_max_m'] == pytest.approx(.0045)


def test_repeated_targets_do_not_count_as_independent_poses():
    repeated = row(.5,0,[0.,.003])
    with pytest.raises(ValueError,match='disjoint'):
        score([repeated],[repeated])
