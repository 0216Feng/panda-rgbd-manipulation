from copy import deepcopy
import time
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from panda_manipulation import outside_handoff, outside_route
from panda_manipulation.joint_refusal import readback_errors
from panda_manipulation.start_scene_admission import NAMES
from panda_manipulation.velocity_limited_descent import measured_state


def observation(name=None, speed=0., offset=0):
    # Reverse message order to catch confusion between Panda model and message indexes.
    names=list(reversed(NAMES));vel=[0.]*9
    if name:vel[names.index(name)]=speed
    now=20_000_000_200
    message=NS(name=names,position=[0.]*9,velocity=vel,header=NS(stamp=NS(sec=20,nanosec=200+offset)))
    return NS(latest_joint_state=message,get_clock=lambda:NS(now=lambda:NS(nanoseconds=now)),
              latest_joint_state_received_monotonic_s=time.monotonic(),active=True,
              payload_contact_session=NS(busy=False,phase='ATTACHED_TRANSFER',expected={}),
              arm_timing_events=[],outside_handoffs=[],computation_budget=NS(check=lambda:None))


def test_handoff_preserves_one_ns_future_measurement():
    n=observation(offset=1);n.payload_contact_session.phase='ATTACHED_DESCENT'
    step='cartesian_place_descent_stage_5_of_6';reasons=[];n.finish_failed=reasons.append
    outside_handoff.await_owned(n,step,lambda:measured_state(n),lambda _:pytest.fail('future sample admitted'))
    row,=n.outside_handoffs
    task=dict(final_state='FAILED',failure_reason=reasons[0],outside_handoffs=[row],arm_action_deadline_events=[])
    assert reasons==['outside stationary handoff: initial joints are future-dated']
    assert row['joint_refusal']==dict(reason='future_joint_stamp',now_ns=20000000200,stamp_ns=20000000201,age_ns=-1)
    assert not readback_errors(task)
    for key,value in [('age_ns',0),('now_ns',float(20000000200)),('stamp_ns',20000000199)]:
        damaged=deepcopy(task);damaged['outside_handoffs'][0]['joint_refusal'][key]=value
        assert readback_errors(damaged)


@pytest.mark.parametrize('joint,speed,limit,unit',[(NAMES[2],-.02001,.02,'rad/s'),(NAMES[-1],.002001,.002,'m/s')])
def test_final_dispatch_rejects_measured_velocity(monkeypatch,joint,speed,limit,unit):
    n=observation(joint,speed,-3);step='cartesian_pre_place_transfer_stage_2_of_4'
    path=RobotTrajectory();path.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*7)]
    event=dict(step=step,controller_commanded=False,executed=False,errors=[])
    n.outside_pending={step:(None,None,None,None)};n.arm_timing_events=[event]
    monkeypatch.setattr(outside_route,'verify',lambda *args:args[-2](NS(trajectory=path)))
    outside_route.final_check(n,step,path,event,lambda _:pytest.fail('moving start dispatched'),event['errors'].append)
    assert event['errors']==['initial joints are moving']
    w=event['joint_refusal']
    assert (w['joint'],w['velocity'],w['limit'],w['unit'],w['age_ns'])==(joint,speed,limit,unit,3)
    task=dict(final_state='FAILED',failure_reason='shared arm timing: initial joints are moving',arm_timing_events=[event],
              arm_action_deadline_events=[])
    assert not readback_errors(task)
    for key,value in [('velocity',limit),('unit','mm/s'),('joint','unknown'),('limit',1e-9)]:
        bad=deepcopy(task);bad['arm_timing_events'][0]['joint_refusal'][key]=value
        assert readback_errors(bad)
    for key in ['controller_commanded','executed']:
        bad=deepcopy(task);bad['arm_timing_events'][0][key]=True;assert readback_errors(bad)
    task['arm_action_deadline_events'].append(dict(stage=step,transport_attempted=True))
    assert readback_errors(task)
