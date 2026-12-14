import numpy as np
import pytest
from audit_contact_lift_spline import stopped_lift
from panda_manipulation.carry_time_law import time_ns


def test_lift_profile_stops_at_both_ends_and_preserves_joint_line():
    a=np.linspace(-.2,.2,7);delta=np.linspace(-.08,.08,7)
    pts=stopped_lift(a,a+delta).points
    assert [time_ns(p) for p in pts]==list(range(0,4_000_000_001,20_000_000))
    for p in [pts[0],pts[-1]]:assert not any(p.velocities) and not any(p.accelerations)
    for p in pts:
        u=time_ns(p)/4e9
        np.testing.assert_allclose(p.positions,a+delta*(10*u**3-15*u**4+6*u**5),atol=1e-14)
        np.testing.assert_allclose(p.velocities,delta*(30*u**2-60*u**3+30*u**4)/4,atol=1e-14)
        np.testing.assert_allclose(p.accelerations,delta*(60*u-180*u**2+120*u**3)/16,atol=1e-14)


@pytest.mark.parametrize('end',[np.ones(7)*.2,np.zeros(7),np.ones(6),np.ones(7)*float('nan')])
def test_out_of_scope_lift_rejected(end):
    with pytest.raises(ValueError):stopped_lift(np.zeros(7),end)
