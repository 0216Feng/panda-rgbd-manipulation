from types import SimpleNamespace as NS
from copy import deepcopy
import pytest
import numpy as np
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from panda_manipulation.carry_time_law import set_time,time_ns
from panda_manipulation.outside_time_law import half_rate_boundary
from panda_manipulation.outside_time_law import BUDGET_FIT,SHORT_TAIL,TRANSFER_RESERVATION,bounded_boundary,reserved_boundary,controls,_eval
from panda_manipulation.outside_handoff import await_owned,replay_handoffs
from panda_manipulation.start_scene_admission import JointReadbackError,NAMES


def canonical():
    m=RobotTrajectory();t=m.joint_trajectory;t.joint_names=NAMES[:7]
    for pos,vel,at in [(0.,.00015,0),(.0005,0.,20_000_000)]:
        p=JointTrajectoryPoint(positions=[pos]*7,velocities=[vel]*7,accelerations=[.002]*7);set_time(p,at)
        t.points.append(p)
    return m


def test_dyadic_transfer_keeps_all_controls_without_accepting_original():
    m=canonical();before=deepcopy(m);slow,proof=half_rate_boundary(m,1.)
    assert m==before and slow!=m and proof['control_delta_rad']==0. and proof['final_entry_rad_s']==.000075
    for limit,at,v,end in [(.039,20_000_000,.00015,0.),(1.,20_000_001,.00015,0.),
                           (1.,20_000_000,.000201,0.),(1.,20_000_000,.00001,0.),(1.,20_000_000,.00015,.001)]:
        bad=deepcopy(m);points=bad.joint_trajectory.points
        set_time(points[-1],at);points[0].velocities=[v]*7;points[-1].velocities=[end]*7
        with pytest.raises(ValueError):half_rate_boundary(bad,limit)


def test_boundary_envelope_subdivides_only_when_needed():
    m=canonical();caps=np.ones((7,3))*1e6;half,_=half_rate_boundary(m,2.)
    same,p=bounded_boundary(m,caps,2.)
    assert same==half and p['subdivision'] is None
    caps[:,2]=20.
    slow,p=bounded_boundary(m,caps,2.)
    assert slow!=half and p['half_ratios'][2]>1 and max(p['final_ratios'])<=1
    assert p['subdivision']['control_position_bound_rad']<=1e-9
    assert slow.joint_trajectory.points[-1].positions==m.joint_trajectory.points[-1].positions
    with pytest.raises(ValueError):bounded_boundary(m,caps,.04)


def test_boundary_budget_fit_preserves_geometry_and_limits():
    m=canonical();before=deepcopy(m);caps=np.ones((7,3))*1e6
    with pytest.raises(ValueError, match='entry speed, duration or knot count'):
        bounded_boundary(m,caps,.035)
    slow,proof=bounded_boundary(m,caps,.035,allow_budget_fit=True)
    assert m==before and proof['policy']==BUDGET_FIT
    assert 30_000_000<proof['final_ns']<=35_000_000
    assert 0.<proof['final_entry_rad_s']<=1e-4 and max(proof['final_ratios'])<=1.
    assert proof['dilation']['control_position_bound_rad']<=1e-9
    assert [p.positions for p in slow.joint_trajectory.points]==[p.positions for p in m.joint_trajectory.points]
    assert bounded_boundary(m,caps,.041,allow_budget_fit=True)==bounded_boundary(m,caps,.041)


def test_reservation_uses_prior_durations_and_preserves_the_preferred_time_when_it_fits():
    msg=canonical();caps=np.ones((7,3))*1e6
    preferred,report=reserved_boundary(msg,caps,[])
    assert preferred==half_rate_boundary(msg,30.)[0]
    assert report['reservation']==dict(policy=TRANSFER_RESERVATION,prior_durations_s=[],
                                        remaining_s=30.,stages_left=4,share_s=7.5,effective_s=7.5)
    tighter,report=reserved_boundary(msg,caps,[29.9])
    assert report['policy']==BUDGET_FIT and max(report['final_ratios'])<=1.
    assert report['reservation']['remaining_s']==30.-29.9
    assert report['reservation']['share_s']==report['reservation']['effective_s']==(30.-29.9)/3
    assert time_ns(tighter.joint_trajectory.points[-1])*1e-9<.033


def test_reservation_borrows_only_the_verified_minimum_and_enforces_full_budget():
    msg=canonical();caps=np.ones((7,3))*1e6
    tighter,result=reserved_boundary(msg,caps,[29.94])
    assert result['policy']==BUDGET_FIT and result['reservation']['effective_s']==30.-29.94
    assert result['reservation']['share_s']<.03003
    assert time_ns(tighter.joint_trajectory.points[-1])*1e-9==pytest.approx(.03003)
    assert max(result['final_ratios'])<=1.
    with pytest.raises(ValueError,match='canonical dilation needs'):
        reserved_boundary(msg,caps,[10.,10.,9.971])
    invalid=deepcopy(msg)
    invalid.joint_trajectory.points[0].velocities=[.00021]*7
    with pytest.raises(ValueError,match='entry speed'):
        reserved_boundary(invalid,caps,[29.94])


@pytest.mark.parametrize('prior',[[0.],[-1.],[float('nan')],[30.],[1.,1.,1.,1.]])
def test_reservation_rejects_invalid_command_history(prior):
    with pytest.raises(ValueError,match='carry'):
        reserved_boundary(canonical(),np.ones((7,3))*1e6,prior)


def test_reservation_binds_the_ordered_prefix_not_just_total_seconds():
    from panda_manipulation.outside_route import CARRY_STEPS,_carry_prefix_durations
    rows=[dict(step=step,outside_final_duration_s=7.5) for step in CARRY_STEPS[:2]]
    assert _carry_prefix_durations(rows,CARRY_STEPS[2])==[7.5,7.5]
    with pytest.raises(ValueError,match='ordered commanded prefix'):
        _carry_prefix_durations(rows[::-1],CARRY_STEPS[2])


@pytest.mark.parametrize('fault',['duration','grid','entry','derivative','invalid_caps'])
def test_boundary_budget_fit_does_not_bypass_safety_limits(fault):
    m=canonical();caps=np.ones((7,3))*1e6;remaining=.035
    if fault=='duration':remaining=.029
    if fault=='grid':set_time(m.joint_trajectory.points[-1],20_000_001)
    if fault=='entry':m.joint_trajectory.points[0].velocities=[.000201]*7
    if fault=='derivative':caps[:,1]=.001
    if fault=='invalid_caps':caps[0,0]=float('nan')
    with pytest.raises(ValueError):
        bounded_boundary(m,caps,remaining,allow_budget_fit=True)


def short_tail():
    msg=canonical()
    a,c=msg.joint_trajectory.points
    end=20_300_000
    set_time(c,end)
    p,v,acc,_=controls(a,c,end*1e-9)
    u=20_000_000/end
    b=JointTrajectoryPoint(positions=_eval(p,u).tolist(),
                            velocities=_eval(v,u).tolist(),accelerations=_eval(acc,u).tolist())
    b.positions[0]+=1e-8
    set_time(b,20_000_000)
    msg.joint_trajectory.points=[a,b,c]
    return msg


def test_short_tail_roundtrip_reproves_actual_serialized_knots_and_does_not_change_legacy():
    from rclpy.serialization import deserialize_message,serialize_message
    m=short_tail();original=deepcopy(m);caps=np.ones((7,3))*1e9
    motion,proof=bounded_boundary(m,caps,.035,allow_short_tail=True)
    assert m==original and proof['policy']==SHORT_TAIL
    assert proof['original_tail_ns']==300_000 and proof['remeshed_knot_ns']==10_150_000
    assert 0.<proof['remesh_hull_rad']<=proof['final_geometry_bound_rad']<=1e-5
    assert max(proof['final_ratios'])<=1. and proof['final_ns']<=35_000_000
    assert motion.joint_trajectory.points[-1].positions==m.joint_trajectory.points[-1].positions
    assert max(np.diff([time_ns(p) for p in motion.joint_trajectory.points]))<=40_000_000
    rebuilt=deserialize_message(serialize_message(m),RobotTrajectory)
    assert bounded_boundary(rebuilt,caps,.035,allow_short_tail=True)==(
        deserialize_message(serialize_message(motion),RobotTrajectory),proof)
    _,old=bounded_boundary(m,caps,1.)
    assert old['policy']=='bounded_boundary_envelope_v1'
    plain=canonical()
    assert bounded_boundary(plain,caps,1.,allow_short_tail=True)==bounded_boundary(plain,caps,1.)


@pytest.mark.parametrize('fault',['geometry','entry','terminal','duration','derivatives','grid'])
def test_short_tail_remesh_is_fail_closed(fault):
    msg=short_tail();p=msg.joint_trajectory.points
    caps=np.ones((7,3))*1e9;remaining=.035
    if fault=='geometry':p[-2].positions=[.1]*7
    if fault=='entry':p[0].velocities=[.000201]*7
    if fault=='terminal':p[-1].velocities=[.001]*7
    if fault=='duration':remaining=.02
    if fault=='derivatives':caps[:,2]=.001
    if fault=='grid':
        for point in p:set_time(point,time_ns(point)+20_000_001)
        a=deepcopy(p[0]);set_time(a,0)
        msg.joint_trajectory.points=[a,*p]
    with pytest.raises(ValueError):
        bounded_boundary(msg,caps,remaining,allow_short_tail=True)


@pytest.mark.parametrize('fault',[None,'expired','owner','same_stamp','drift','bad_array','stale'])
def test_wait_only_for_new_stationary_feedback(monkeypatch,fault):
    tick=[10.];now=lambda:tick[0]
    monkeypatch.setattr('panda_manipulation.outside_handoff.time.monotonic',now)
    step='cartesian_pre_place_transfer_stage_1_of_4'
    js=NS(name=NAMES,position=[0.]*9,velocity=[.03]+[0.]*8,header=NS(stamp=NS(sec=5,nanosec=0)))
    failed=[];sent=[];callbacks=[];cancel=[]
    node=NS(payload_contact_session=NS(phase='ATTACHED_TRANSFER',busy=False,expected={'a':1}),
        computation_budget=NS(check=lambda:None),outside_handoffs=[],active=True,latest_joint_state=js,
        latest_joint_state_received_monotonic_s=tick[0],get_clock=lambda:NS(now=lambda:NS(nanoseconds=5_010_000_000)),
        finish_failed=failed.append,destroy_timer=lambda t:None)
    def timer(dt,cb,clock):callbacks.append(cb);return NS(cancel=lambda:cancel.append(True))
    node.create_timer=timer
    if fault=='bad_array':js.velocity[-1]=float('nan')
    def observe():
        if js.velocity[0]:raise JointReadbackError('moving_joint','initial joints are moving',NAMES[0])
        f=dict(names=NAMES,positions=list(js.position),velocities=list(js.velocity),stamp_ns=5_000_000_000+js.header.stamp.nanosec,
            header_age_s=.01,receipt_age_s=.01,positions_rewritten=False,timestamps_rewritten=False)
        return None,None,f
    await_owned(node,step,observe,sent.append,now=now)
    if fault!='bad_array':
        assert len(callbacks)==1 and not sent
        tick[0]+=.16 if fault=='expired' else .01
        if fault=='owner':node.payload_contact_session.expected={'a':2}
        if fault=='stale':node.latest_joint_state_received_monotonic_s-=1.
        else:js.velocity[0]=0.
        if fault=='drift':js.position[0]=.006
        if fault!='same_stamp':js.header.stamp.nanosec=1
        callbacks[0]();callbacks[0]()
        assert len(cancel)==1
    assert bool(failed)==bool(fault) and len(sent)==int(not fault)
    task=dict(outside_live_events=[dict(step=step,feedback=sent[0][2])] if sent else [],outside_handoffs=node.outside_handoffs,
              final_state='FAILED' if fault else 'SUCCESS')
    replay_handoffs(task)
    if sent:
        task=deepcopy(task);task['outside_handoffs'][0]['accepted']['stamp_ns']-=1
        with pytest.raises(ValueError):replay_handoffs(task)
