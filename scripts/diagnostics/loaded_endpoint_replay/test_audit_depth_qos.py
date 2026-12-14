import pytest

from audit_depth_qos import delivery, exact_depth_timing


def test_delivery_includes_window_edges_and_rejects_empty_denominator():
    result = delivery({100_000_000,200_000_000,300_000_000},{200_000_000,250_000_000},0,500_000_000)
    assert result['matched_count']==1 and result['delivery_fraction']==pytest.approx(1/3)
    assert result['max_gap_s']==pytest.approx(.3)
    assert result['extra_observed_ns']==[250_000_000]
    with pytest.raises(ValueError,match='empty'):
        delivery(set(),set(),0,500_000_000)


def test_exact_depth_timing_keeps_lease_bounds():
    dense = {100_000_000,200_000_000,300_000_000}
    assert exact_depth_timing(dense,dense,0)['exact_pairs_meet_acquisition_timing']
    sparse = {100_000_000,700_000_000,800_000_000}
    assert not exact_depth_timing(sparse,sparse,0)['exact_pairs_meet_acquisition_timing']
