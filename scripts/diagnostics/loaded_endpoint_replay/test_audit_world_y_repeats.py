import pytest

from audit_world_y_repeats import tally


def test_missing_evidence_in_a_fixed_slot_counts_as_no_pass():
    rows = [dict(repeat=i,lift_passed=i!=2) for i in (1,2,3)]
    assert tally(rows)==dict(total=3,lift_passes=2,all_lifts_passed=False)
    with pytest.raises(ValueError,match='fixed repeat slots'):
        tally([rows[0],rows[2]])
    with pytest.raises(ValueError,match='fixed repeat slots'):
        tally([rows[0],rows[0],rows[2]])
