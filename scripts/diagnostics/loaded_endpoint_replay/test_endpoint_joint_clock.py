import pytest
from sensor_msgs.msg import JointState
from endpoint_sensor_capture import stationary_at_clock
from panda_manipulation.start_scene_admission import NAMES, HOME


def tick(ns):
    msg=JointState(name=list(NAMES),position=list(HOME),velocity=[0.]*len(NAMES))
    msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,10**9)
    return msg,10.


def test_future_tick_never_selected_or_retimestamped():
    observed=tick(998_000_000);future=tick(1_004_000_000);q=dict(zip(NAMES,HOME))
    assert stationary_at_clock([observed,future],10**9,10.,q)['stamp_ns']==998_000_000
    with pytest.raises(ValueError):stationary_at_clock([future],10**9,10.,q)
    future[0].velocity[2]=.1
    with pytest.raises(RuntimeError):stationary_at_clock([observed,future],10**9,10.,q)
