import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from fused_lift_trial import payload_inside
from generate_fused_placement import continuation
from panda_manipulation.ik_consistency import ARM


class SimpleFk:
    def pose(self,q):
        return [*q[:3],*Rotation.from_rotvec(q[3:6]).as_quat()]


def test_guided_projection_starts_at_measured_joints_and_tracks_tool():
    q=np.zeros(7);release=np.array([0,0,-.18,0,0,0,.3])
    t,joints=continuation(SimpleFk(),np.array(SimpleFk().pose(q)),release[:3],q,release,-np.ones(7),np.ones(7))
    np.testing.assert_allclose(joints[:,2],-.18*t,atol=1e-9)
    np.testing.assert_array_equal(joints[0],q)
    np.testing.assert_allclose(joints[-1],release,atol=1e-8)


def test_unachievable_descent_refuses_joint_limit():
    q=np.zeros(7);release=np.array([0,0,-.18,0,0,0,.3])
    with pytest.raises(ValueError):continuation(SimpleFk(),np.array(SimpleFk().pose(q)),release[:3],q,release,-.05*np.ones(7),np.ones(7))


@pytest.mark.parametrize('x,turn,ok',[(0,0,True),(.0009,0,True),(.0011,0,False),(0,.1,False)])
def test_actual_payload_must_fit_checked_translation_envelope(x,turn,ok):
    pose=dict(position=dict(x=x,y=0.,z=.72),orientation=dict(zip('xyzw',Rotation.from_rotvec([0,turn,0]).as_quat())))
    q=dict.fromkeys(ARM,0.);fk=SimpleFk()
    assert payload_inside(q,fk,pose,[0,0,.72],fk.pose(list(q.values())),dict(lower_m=[-.001]*3,upper_m=[.001]*3))==ok
