from copy import deepcopy
import json
from types import SimpleNamespace as NS
import pytest
from panda_manipulation import calibrated_suffix,private_loaded_reverse,projection_replan as policy
from panda_manipulation.computation_budget import ComputationBudget,BudgetExceeded
from test_execution_scene_readback import snapshot


def make_case(monkeypatch):
    reason=policy.PREFIX+json.dumps([dict(stretch_milli=s,infeasible_joint='panda_joint1')
                                     for s in policy.STRETCH_PROFILES_MILLI])
    xyz=dict(x=0.,y=0.,z=0.)
    anchor=dict(feedback=dict(joint_names=['panda_joint'+str(j) for j in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'],
          positions=[0.]*7+[.024]*2,velocities=[0.]*9,stamp_ns=42,header_age_s=.01,receipt_age_s=.01),
          source_event_sequence=10,source_expected={},place={},pre_place={},
          physical_reference=dict(sample=dict(sequence=10,received_monotonic_s=1.,
                pose=dict(frame_id='world',position=xyz,orientation=dict(x=0.,y=0.,z=0.,w=1.)))))
    anchor['source_expected']=snapshot(True)
    observed=deepcopy(anchor['source_expected'])
    observed['allowed_collision_matrix']['entry_names'].reverse()
    old=dict(anchor=anchor,input_trajectory_sha256='a'*64,preview_passed=True)
    event=dict(sequence=1,step=policy.STEP,phase='ATTACHED_TRANSFER',controller_commanded=False,executed=False,
               errors=[],projection_refused_reference=dict(reason=reason),input_trajectory_sha256='a'*64,
               source_expected=anchor['source_expected'],source_observed=observed,path_constraints_checked=True,
               transfer_dispatch_guard=dict(policy='staged_transfer_dispatch_guard_v1',duration_ns=1000000,joint_path_rad=.1))
    clock=[1.];budget=ComputationBudget(clock=lambda:clock[0]);budget.start();clock[0]+=14
    action=dict(stage='cartesian_lift',outcome='SUCCESS',action_status=4,error_code=1,
                transport_attempted=True,stop_unconfirmed=False,completed_monotonic_s=2.)
    node=NS(active=True,enable_projection_replan=True,arm_timing_events=[event],arm_action_deadline_events=[action],
            arm_action_operation=None,arm_timing_approved={},private_prediction_events=[{}],computation_budget=budget)
    op=NS(node=node,anchor=anchor,audit=old,prefix=None);node.private_loaded_execution=op
    updated=deepcopy(anchor);updated['feedback']['stamp_ns']+=1
    checked=[]
    monkeypatch.setattr(policy,'verified',lambda audit,events:audit is old)
    monkeypatch.setattr(policy,'decode',lambda e:None)
    monkeypatch.setattr(private_loaded_reverse,'verify_anchor',lambda n,a:checked.append('anchor'))
    monkeypatch.setattr(calibrated_suffix,'Execution',lambda n,publish_audit:NS(anchor=updated,audit=dict(anchor=updated,checks=[],preview_passed=False),preview=lambda:checked.append('preview')))
    def attach(n,field,cb,*,after_monotonic_s):
        assert n.private_loaded_execution is not op and field=='pre_transfer_attachment_check' and after_monotonic_s>0
        checked.append('fresh_attachment');cb()
    monkeypatch.setattr(private_loaded_reverse,'verify_attachment',attach)
    return op,event,reason,checked,updated


def test_retry_replaces_preview_not_budget_and_retains_original_failure(monkeypatch):
    op,e,reason,checked,_=make_case(monkeypatch);n=op.node
    assert policy.retry(op,e,reason)
    assert checked==['anchor','fresh_attachment','preview'] and e['errors']==[reason]
    new=n.calibrated_suffix_audit
    assert new['projection_replan']['previous'] is op.audit and new['projection_replan']['remaining_s']==26.
    task=dict(calibrated_suffix_audit=new,arm_timing_events=[e],private_prediction_events=n.private_prediction_events,arm_action_deadline_events=n.arm_action_deadline_events,
              computation_budget=n.computation_budget.snapshot(),enable_projection_replan=True)
    policy.verify_retry(task)
    task['enable_projection_replan']=False
    with pytest.raises(ValueError):policy.verify_retry(task)
    assert not policy.retry(NS(node=n,audit=new),e,reason)


def test_repeated_transfer_is_not_a_new_candidate():
    base=dict(input_trajectory_sha256='a'*64)
    assert not policy.duplicate_path(base,'a'*64)
    retry=dict(projection_replan=dict(previous=base))
    assert policy.duplicate_path(retry,'a'*64)
    assert not policy.duplicate_path(retry,'b'*64)


@pytest.mark.parametrize('damage',['sent','unknown','canceled','approved','wrong_epoch','stale','payload_shift','exhausted','wait','missing_profile','generic_reason','altered_acm','hand_stop_unknown','empty_controller_ledger'])
def test_uncertain_and_post_dispatch_cases_cannot_retry(monkeypatch,damage):
    op,e,reason,checked,updated=make_case(monkeypatch);n=op.node
    if damage=='sent':e['controller_commanded']=True
    if damage=='unknown':e['controller_commanded']=None
    if damage=='canceled':n.arm_action_deadline_events.append(dict(stage=policy.STEP,outcome='FAILED'))
    if damage=='approved':n.arm_timing_approved[('test','ATTACHED_TRANSFER','sha')]=e
    if damage=='wrong_epoch':updated['source_event_sequence']+=1
    if damage=='stale':updated['feedback']['receipt_age_s']=.2
    if damage=='payload_shift':updated['physical_reference']['sample']['pose']['position']['x']=.003
    if damage=='exhausted':n.computation_budget.clock=lambda:100.
    if damage=='wait':n.computation_budget.pause_controller('active')
    if damage=='missing_profile':e['projection_refused_reference']['reason']=policy.PREFIX+'[]'
    if damage=='generic_reason':e['projection_refused_reference']['reason']='watch drift'
    if damage=='hand_stop_unknown':n.shared_hand_stop_unconfirmed=True
    if damage=='empty_controller_ledger':n.arm_action_deadline_events=[]
    if damage=='altered_acm':e['source_observed']['allowed_collision_matrix']['entry_values'][0]['enabled'][0]=True
    with pytest.raises((ValueError,BudgetExceeded)):policy.retry(op,e,reason)
    assert n.private_loaded_execution is op and 'preview' not in checked
