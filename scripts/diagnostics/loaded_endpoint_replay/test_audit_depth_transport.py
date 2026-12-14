import pytest

from audit_depth_transport import stream


def callback(stamp, receipt, wall, eligible=True):
    return dict(stamp_ns=stamp, ros_receipt_ns=receipt, monotonic_receipt_ns=wall, eligible=eligible)


def test_transport_distinguishes_callbacks_from_eligible_frames():
    rows = [callback(90,100,1,False),callback(110,120,2),callback(210,230,3)]
    result = stream(rows,100)
    assert result['total_callbacks']==3
    assert result['eligible_stamps_ns']==[110,210]
    assert result['median_acquisition_gap_ns']==100
    assert result['max_acquisition_to_callback_ns']==20


def test_transport_refuses_changed_order_and_prephase_eligibility():
    with pytest.raises(ValueError,match='monotonic callback'):
        stream([callback(110,120,2),callback(120,130,1)],100)
    with pytest.raises(ValueError,match='stale or repeated'):
        stream([callback(100,120,2)],100)
