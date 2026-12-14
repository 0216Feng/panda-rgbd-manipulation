from copy import deepcopy
from types import SimpleNamespace as NS
import pytest
from sensor_msgs.msg import JointState
from panda_manipulation import outside_handoff as handoff,outside_scene_handoff as scene,velocity_limited_descent as descent
from panda_manipulation.start_scene_admission import NAMES


@pytest.mark.parametrize('fault',[None,'old_receipt','disabled','no_new','same_stamp','drift','future','owner','moving','second_stale','nan','gross_age'])
def test_new_entry_reacquires_only_once_before_scene_read(monkeypatch,fault):
    wall=[10.];ros=[2_200_000_000]
    monkeypatch.setattr(descent,'time',NS(monotonic=lambda:wall[0]))
    seen=[];timers=[];failed=[];planned=[]
    class Gate:
        def __init__(self,n,event,owner):
            self.e=event;event.update(scene_endpoint=scene.ORIGIN,scene_reads=[])
        def poll(self,fb,at):
            seen.append(fb);self.e['scene_reads'].append(dict(before=deepcopy(fb),status='MATCHED'))
            return True
        def close(self):pass
    monkeypatch.setattr(scene,'SceneAgreement',Gate)
    j=JointState(name=NAMES,position=[0.]*9,velocity=[0.]*9)
    j.header.stamp.sec=2
    n=NS(active=True,require_scene_handoff=True,fresh_handoff_entry=fault!='disabled',
         payload_contact_session=NS(phase='ATTACHED_DESCENT',busy=False,expected=dict(id='held')),
         outside_handoffs=[],finish_failed=failed.append,computation_budget=NS(check=lambda:None),
         latest_joint_state=j,latest_joint_state_received_monotonic_s=9.99,get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])),
         create_timer=lambda dt,cb,clock:timers.append(cb) or NS(cancel=lambda:None),destroy_timer=lambda timer:None)
    if fault=='nan':j.velocity[8]=float('nan')
    if fault=='gross_age':ros[0]+=400_000_000
    if fault=='old_receipt':
        ros[0]=2_010_000_000;n.latest_joint_state_received_monotonic_s=wall[0]-.151
    def capture():
        state,fb=descent.measured_state(n)
        return state,None,fb
    handoff.await_owned(n,'cartesian_place_descent_stage_4_of_6',capture,planned.append,now=lambda:wall[0])
    assert not seen and not planned
    if fault in ('disabled','nan','gross_age'):
        assert failed and not timers;return
    assert len(timers)==1 and not failed
    wall[0]+=.01;timers[0]()
    assert not failed and not planned and not seen
    n.latest_joint_state_received_monotonic_s=wall[0]+.003
    ros[0]+=20_000_000
    if fault!='same_stamp':j.header.stamp.nanosec=ros[0]%10**9-1_000_000
    if fault=='future':j.header.stamp.nanosec=221_000_000
    if fault=='second_stale':j.header.stamp.nanosec=1_000_000
    if fault=='moving':j.velocity[-1]=.003
    if fault=='drift':j.position[0]=.0051
    if fault=='owner':n.payload_contact_session.expected['id']='changed'
    wall[0]+=.15 if fault=='no_new' else .004
    timers[0]();timers[0]()
    event,=n.outside_handoffs;proof=event['fresh_entry']
    matched=fault in (None,'old_receipt')
    assert event['commands']==0 and failed and len(seen)==int(matched) and not planned
    handoff.replay_fresh_entry(event,proof)
    if matched:
        assert event['status']=='REFUSED' and proof['matched_no_dispatch'] and proof['replacement']==seen[0]
        for corrupt in ['stamp','receipt','original_age','scene']:
            e=deepcopy(event);w=e['fresh_entry']
            if corrupt=='stamp':w['replacement']['stamp_ns']=w['discarded']['stamp_ns']
            if corrupt=='receipt':w['replacement']['received_monotonic_s']=w['discarded_at']
            if corrupt=='original_age':w['discarded']['header_age_s']=0.
            if corrupt=='scene':e['scene_reads'][0]['before']={}
            with pytest.raises(ValueError):handoff.replay_fresh_entry(e,w)
