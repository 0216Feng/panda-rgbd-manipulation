import numpy as np
import pytest
from scipy.interpolate import CubicSpline
from panda_manipulation.placement_timing import TravelCoordinate,rate_stage
from panda_manipulation.carry_time_law import time_ns


def test_rate_coordinate_preserves_geometry_and_composed_derivatives():
    x=np.linspace(0.,1.,41)
    points=np.column_stack([.03*np.sin(x*(i+1))+.02*x for i in range(7)])
    curve=CubicSpline(x,points,axis=0);f=TravelCoordinate(curve,0.,1.,np.ones(7));u=np.linspace(.02,.98,19);h=1e-6
    assert f.inv(0)==pytest.approx(0) and f.inv(1)==pytest.approx(1)
    assert np.min(f.inv(np.linspace(0,1,4097),1))>0
    np.testing.assert_allclose(f(u),curve(f.inv(u)))
    for k in (1,2,3):
        np.testing.assert_allclose(f(u,k),(f(u+h,k-1)-f(u-h,k-1))/(2*h),rtol=1e-5,atol=1e-6)
    traj,duration=rate_stage(curve,0.,1.,np.ones((7,3)))
    np.testing.assert_allclose(traj.points[0].positions,points[0],atol=1e-12)
    np.testing.assert_allclose(traj.points[-1].positions,points[-1],atol=1e-12)
    for p in (traj.points[0],traj.points[-1]):assert not any(p.velocities) and not any(p.accelerations)
    assert time_ns(traj.points[-1])*1e-9==pytest.approx(duration)


def test_rate_coordinate_rejects_zero_motion_and_invalid_caps():
    curve=CubicSpline([0.,1.],np.zeros((2,7)),axis=0)
    for caps in (np.zeros(7),np.ones(7)):
        with pytest.raises(ValueError):TravelCoordinate(curve,0.,1.,caps)
