import pytest
from preview_fused_recenter import contained,freshness,stopped_proposal,checked_command
from panda_manipulation.carry_time_law import time_ns
import numpy as np


@pytest.mark.parametrize('ros,wall,ok',[(.5,.5,True),(.501,.4,False),(.4,.501,False),(-.1,.2,False),(.1,-.2,False)])
def test_both_clocks_must_be_fresh(ros,wall,ok):
    assert freshness(dict(last_sensor_ns=10**9,receipt=1.),10**9+round(ros*1e9),1+wall)['fresh']==ok


@pytest.mark.parametrize('lo,hi,ok',[(0.,1.,True),(.1,.9,True),(-.000001,1.,False),(.1,1.000001,False),
                                      (.6,.5,False),(float('nan'),1.,False)])
def test_refresh_cannot_enlarge_or_invert_checked_box(lo,hi,ok):
    assert contained([0,lo,0],[1,hi,1],dict(lower_m=[0,0,0],upper_m=[1,1,1]))==ok


def test_command_is_the_same_joint_line_at_rest_at_both_ends():
    start=np.linspace(-.1,.1,7);end=start+np.linspace(-.02,.02,7)
    points=stopped_proposal(start,end).joint_trajectory.points
    assert [time_ns(p) for p in points]==list(range(0,1_000_000_001,20_000_000))
    for p in (points[0],points[-1]):
        assert not any(p.velocities) and not any(p.accelerations)
    for p in points:
        t=time_ns(p)*1e-9
        np.testing.assert_allclose(p.positions,start+(end-start)*(10*t**3-15*t**4+6*t**5),atol=1e-15)
    with pytest.raises(ValueError):stopped_proposal(start,start+.04)


def test_archived_command_binds_bytes_and_all_fields(tmp_path):
    from hashlib import sha256
    from rclpy.serialization import serialize_message
    traj=stopped_proposal(np.zeros(7),np.ones(7)*.01)
    path=tmp_path/'spline.cdr';data=serialize_message(traj.joint_trajectory);path.write_bytes(data)
    audited=dict(spline_sha256=sha256(data).hexdigest())
    assert checked_command(path,audited,traj)==traj
    traj.joint_trajectory.points[3].velocities[0]+=.000001
    with pytest.raises((RuntimeError,ValueError)):checked_command(path,audited,traj)
    path.write_bytes(data+b'x')
    with pytest.raises((RuntimeError,ValueError)):checked_command(path,audited,traj)
