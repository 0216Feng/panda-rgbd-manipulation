import pytest

from check_timed_splice import clock


def test_clock_has_rest_boundaries_and_matching_ramp_derivatives():
    assert clock(0.,30.,1.,26.)==(0.,0.,0.)
    assert clock(30.,30.,1.,26.)==(26.,0.,0.)
    assert clock(1.-1e-8,30.,1.,26.)==pytest.approx(clock(1.,30.,1.,26.))
    assert clock(29.+1e-8,30.,1.,26.)==pytest.approx(clock(29.,30.,1.,26.))


def test_clock_preserves_forward_order_and_symmetric_acceleration():
    times = [clock(i/10,30.,1.,26.) for i in range(301)]
    assert all(b[0]>a[0] for a,b in zip(times,times[1:]))
    assert times[5][2]==pytest.approx(-times[-6][2])
