import math
import pytest
from fused_lift_trial import motion_guard,current_acquisition,monitor_pose


def pose(angle):
    return dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=math.sin(angle/2),z=0.,w=math.cos(angle/2)))


@pytest.mark.parametrize('obj,contact,angle,refused',[(0,0,0,False),(.2,.2,.08,False),
    (.201,0,0,True),(0,.201,0,True),(-.001,0,0,True),(0,-.01,0,True),(0,0,.09,True)])
def test_lift_watch_requires_recent_simultaneous_contact_and_observed_upright_part(obj,contact,angle,refused):
    now=10**9
    assert bool(motion_guard(now,dict(ros_ns=now-round(obj*1e9),pose=pose(angle)),
                             now-round(contact*1e9),pose(0)))==refused


def test_acquisition_receipt_uses_accepted_stream_clock_contract():
    row=dict(ros_ns=99_000_000,received_ros_ns=102_000_000,steady_s=3.)
    assert current_acquisition(row,120_000_000,3.2)
    assert not current_acquisition(row,120_000_000,3.251)
    assert not current_acquisition(row,100_000_000,3.1)


def test_future_pose_is_not_used_and_cannot_hide_tilt_or_gap():
    a=dict(sequence=1,ros_ns=966_000_000,pose=pose(0))
    b=dict(sequence=2,ros_ns=1_001_000_000,pose=pose(0))
    assert monitor_pose([a,b],10**9,1,pose(0))==(a,None)
    b['pose']=pose(.1)
    assert monitor_pose([a,b],10**9,1,pose(0))[1]=='payload tilt exceeded'
    a['ros_ns']=799_000_000;b['pose']=pose(0)
    usable,err=monitor_pose([a,b],10**9,1,pose(0))
    assert not err and motion_guard(10**9,usable,10**9,pose(0))=='object observation expired'
