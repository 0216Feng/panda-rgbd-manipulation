from itertools import product
import numpy as np
import pytest
from scipy.interpolate import CubicSpline
from audit_descent_envelope import validate_grid
from panda_manipulation.placement_timing import progress,make_stage
from panda_manipulation.carry_time_law import time_ns


@pytest.mark.parametrize('cruise',[False,True])
def test_progress_derivatives_and_stationary_endpoints(cruise):
    u=np.linspace(0,1,10001);h,v,a,j=progress(u,cruise)
    assert h[0]==0 and h[-1]==1 and np.all(np.diff(h)>0)
    assert np.all(v[[0,-1]]==0) and np.all(a[[0,-1]]==0)
    keep=(u>.001)&(u<.999)&(abs(u-.15)>.001)&(abs(u-.85)>.001)
    for y,dy in [(h,v),(v,a),(a,j)]:
        np.testing.assert_allclose(np.gradient(y,u)[keep],dy[keep],atol=2e-5)


def test_joined_stages_and_cap():
    curve=CubicSpline([0,1],np.array([np.zeros(7),np.ones(7)*.2]),axis=0)
    caps=np.ones((7,3))
    p,_=make_stage(curve,0,.5,caps,True);n,_=make_stage(curve,.5,1,caps,True)
    assert p.points[-1].positions==n.points[0].positions and time_ns(n.points[0])==0
    assert not any(p.points[-1].accelerations) and not any(n.points[0].velocities)
    with pytest.raises(ValueError):make_stage(curve,0,1,caps*.001,False)


def test_missed_extreme_never_certifies_envelope():
    lo=np.array([1.,2.,3.]);hi=lo+.001
    pts=list(product(*zip(lo,(hi+lo)/2,hi)))
    validate_grid(pts,lo,hi)
    with pytest.raises(ValueError):validate_grid(pts[:-1]+pts[:1],lo,hi)
