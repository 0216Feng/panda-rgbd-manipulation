import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from preview_open_outside import vertical_line,open_axis


@pytest.mark.parametrize('fault',[None,'tilt','side','short','away','nonfinite','backtrack'])
def test_requires_full_vertical_segment_and_fixed_attitude(fault):
    goal=np.array([.5,-.3,.14,1.,0.,0.,0.])
    poses=np.tile(goal,(21,1));poses[:,2]+=np.linspace(.08,0.,21)
    if fault=='tilt':poses[10,3:]=Rotation.from_euler('x',3.11).as_quat()
    if fault=='side':poses[10,0]+=.0011
    if fault=='short':poses[-1,2]+=.001
    if fault=='away':poses[0,2]+=.001
    if fault=='nonfinite':poses[10,1]=np.nan
    if fault=='backtrack':poses[11,2]=poses[10,2]+.0002
    if fault:
        with pytest.raises((ValueError,RuntimeError)):vertical_line(poses,goal)
    else:
        assert vertical_line(poses,goal)['sampled_knots']==21


def test_bisector_preserves_stroke_and_is_not_vertical():
    quat=Rotation.from_euler('xyz',[180,-45,0],degrees=True).as_quat()
    goal=np.r_[[.5,-.3,.14],quat];axis=open_axis(goal,True)
    poses=np.tile(goal,(21,1));poses[:,:3]+=np.outer(np.linspace(.08,0.,21),axis)
    assert np.arccos(axis[2])==pytest.approx(np.deg2rad(22.5))
    assert vertical_line(poses,goal,bisector=True)['sampled_knots']==21
    with pytest.raises((ValueError,RuntimeError)):vertical_line(poses,goal)
