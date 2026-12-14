from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from panda_manipulation.neutral_pre_place import ARM,FINGERS
from panda_manipulation.private_loaded_reverse import LoadedFeedbackStale
from panda_manipulation.preview_joint_refresh import FIELD,refresh,validate


def held(t,stamp,seq):
    pose=dict(frame_id='world',position=dict(x=.5,y=0.,z=.8),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    sample=dict(sequence=seq,pose=pose,received_monotonic_s=t-.001)
    return dict(source_expected={'scene':1},source_event_sequence=3,place='place',pre_place='pre',
        captured_monotonic_s=t,joint_received_monotonic_s=t-.001,ros_now_ns=stamp+1000000,
        feedback=dict(joint_names=list(ARM+FINGERS),positions=[0.]*7+[.024]*2,velocities=[0.]*9,
                      stamp_ns=stamp,header_age_s=.001,receipt_age_s=.001),
        physical_reference=dict(captured_monotonic_s=t,sample=sample))


def setup():
    now=[10.];anchor=held(9.7,900000000,4)
    stale=LoadedFeedbackStale(dict(stamp_ns=1000000000,receipt_age_s=.16,header_age_s=.17),
        checked_at=10.,received_at=9.84,ros_ns=1170000000)
    callbacks=[];destroyed=[]
    def timer(_,cb,*,clock):
        callbacks.append(cb);return NS(cancel=lambda:None)
    n=NS(active=True,computation_budget=NS(check=lambda:True),create_timer=timer,destroy_timer=destroyed.append,
         payload_contact_session=NS(busy=False,phase='ATTACHED_TRANSFER',expected=anchor['source_expected'],events=[dict(sequence=3)]),
         payload_recovery_measurements=NS(samples=[anchor['physical_reference']['sample']]))
    op=NS(node=n,anchor=anchor,audit={});n.private_loaded_execution=op
    return op,stale,now,callbacks,destroyed


@pytest.mark.parametrize('mode',['pass','drift','late','owner','same_joint','old_payload','inactive','budget'])
def test_only_new_fresh_unchanged_owner_can_resume_preview(mode):
    op,stale,now,cbs,destroyed=setup();passed=[];failed=[];attempts=[]
    def verify(n,anchor):
        attempts.append(True)
        if len(attempts)==1:raise stale
        a=held(now[0],1200000000,5)
        if mode=='drift':a['physical_reference']['sample']['pose']['position']['x']+=.003
        if mode=='same_joint':a['feedback']['stamp_ns']=stale.observation['stamp_ns']
        if mode=='old_payload':a['physical_reference']['sample']['sequence']=4
        return a
    refresh(op,stale,lambda:passed.append(True),failed.append,now=lambda:now[0],verify=verify)
    assert len(cbs)==1 and not passed and not failed
    now[0]+=.151 if mode=='late' else .02
    if mode=='owner':op.node.payload_contact_session.events[-1]['sequence']=4
    if mode=='inactive':op.node.active=False
    if mode=='budget':
        from panda_manipulation.computation_budget import BudgetExceeded
        def exhausted():raise BudgetExceeded('spent')
        op.node.computation_budget.check=exhausted
    cbs[0]()
    if mode in ('same_joint','old_payload'):
        assert not passed and not failed
        now[0]=10.151;cbs[0]()
    assert bool(passed)==(mode=='pass') and bool(failed)==(mode not in ('pass','inactive'))
    assert len(destroyed)==1
    cbs[0]()
    assert len(passed)+len(failed)<=1
    rec=op.audit[FIELD];validate(rec,op.anchor)
    if passed:
        for edit in ('clock','owner','pose','receipt','stale','new_sample','late'):
            bad=deepcopy(rec);v=bad['verified_anchor']
            if edit=='clock':v['feedback']['stamp_ns']+=10000
            if edit=='owner':v['source_event_sequence']+=1
            if edit=='pose':v['physical_reference']['sample']['pose']['position']['z']+=.01
            if edit=='receipt':v['joint_received_monotonic_s']-=.01
            if edit=='stale':bad['initial']['header_age_s']=.1
            if edit=='new_sample':bad['initial_payload_sequence']=5
            if edit=='late':bad['ended_monotonic_s']=10.16
            with pytest.raises(ValueError):validate(bad,op.anchor)


def test_no_repeat_wait():
    op,stale,now,callbacks,_=setup()
    op.audit[FIELD]={'outcome':'FAILED'}
    errors=[]
    refresh(op,stale,lambda:pytest.fail('admitted'),errors.append)
    assert len(errors)==1 and not callbacks
