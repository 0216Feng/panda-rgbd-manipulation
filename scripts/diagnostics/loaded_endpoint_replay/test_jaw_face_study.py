import numpy as np
import pytest
from jaw_face_study import measure


def face(x,y,z,wx,wz):
    return np.array([[x+a,y,z+b] for a in np.linspace(-wx,wx,17) for b in np.linspace(-wz,wz,19)])


@pytest.mark.parametrize('move',[-.004,0.,.004])
def test_static_fixture_removes_common_y_bias_without_hiding_motion(move):
    obstacle=dict(pose_xyz=[.37,-.08,.17],size=[.12,.2,.34]);bias=.0012
    red=face(.54,.125+move+bias,.04,.020,.030);green=face(.37,.020+bias,.17,.045,.100)
    r=measure(red,green,[.54,.10,.04],obstacle)
    assert r['valid'] and r['center_y_m']==pytest.approx(.10+move)
    assert r['lower_y_m']<=.10+move<=r['upper_y_m']


@pytest.mark.parametrize('fault',['red_line','fixture_line','wrong_mount','empty'])
def test_no_plane_or_bad_mount_refuses(fault):
    red=face(.54,.125,.04,.020,.030);green=face(.37,.020,.17,.045,.100)
    if fault=='red_line':red[:,0]=.54
    if fault=='fixture_line':green[:,2]=.17
    if fault=='wrong_mount':green[:,1]+=.004
    if fault=='empty':red=red[:0]
    assert not measure(red,green,[.54,.10,.04],dict(pose_xyz=[.37,-.08,.17],size=[.12,.20,.34]))['valid']
