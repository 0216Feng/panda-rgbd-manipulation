from copy import deepcopy
from math import nan, inf

import pytest

from panda_manipulation.payload_settling import SPEC, SettlingWindow
from panda_manipulation.payload_settling_reset import CONTRACT, ResetSettlingWindow, event_errors
from test_payload_settling import row


@pytest.mark.parametrize('joint', range(9))
@pytest.mark.parametrize('sign', [-1.,1.])
def test_finite_motion_retained_and_stable_history_reset_without_changing_limits(joint,sign):
    window=ResetSettlingWindow(0.)
    for i in range(11):assert not window.add(*row(i*.05))
    sample,feedback,at=row(.55)
    feedback['velocities'][joint]=sign*(.020001 if joint<7 else .003679383297414074)
    assert not window.add(sample,feedback,at)
    assert window.active_start is None and window.reset_count==1
    assert len(window.observations)==12
    assert window.observations[-1]['feedback']==feedback
    assert window.observations[-1]['reset_reason']=='finite_speed'
    for i in range(12,20):assert not window.add(*row(i*.05))
    assert window.add(*row(1.))
    event=window.snapshot()
    assert event['active_start']==12 and len(event['observations'])==21
    assert not event_errors(event)
    assert event['action_commanded'] is event['computation_budget_excluded'] is False


def test_motion_near_minimum_hold_cannot_reuse_pre_motion_observations():
    window=ResetSettlingWindow(0.)
    for i in range(19):assert not window.add(*row(i*.05))
    sample,feedback,at=row(.95);feedback['velocities'][7]=.003
    assert not window.add(sample,feedback,at)
    for at in (1.,1.05,1.1,1.15,1.2,1.25):assert not window.add(*row(at))
    assert window.add(*row(1.3))
    assert window.active_start==20


def test_continuous_motion_exhausts_original_deadline_without_admission():
    window=ResetSettlingWindow(0.)
    for i in range(41):
        sample,feedback,at=row(i*.05);feedback['velocities'][7]=.003
        assert not window.add(sample,feedback,at)
    assert len(window.observations)==41 and window.active_start is None
    with pytest.raises(ValueError):window.add(*row(2.001))
    assert window.failed and not window.accepted


@pytest.mark.parametrize('field,value',[('positions',nan),('positions',inf),('velocities',nan),
    ('velocities',-inf),('positions',True),('velocities',False)])
def test_nonfinite_or_wrong_type_never_becomes_a_waiting_sample(field,value):
    window=ResetSettlingWindow(0.)
    sample,feedback,at=row(0.);feedback[field][7]=value
    with pytest.raises(ValueError):window.add(sample,feedback,at)
    assert window.failed and not window.observations
    with pytest.raises(ValueError):window.add(*row(.05))


@pytest.mark.parametrize('fault',['stale_header','stale_receipt','stale_object','names','held','relabelled','reordered'])
def test_invalid_evidence_fails_permanently_instead_of_resetting(fault):
    window=ResetSettlingWindow(0.);window.add(*row(0.))
    sample,feedback,at=row(.05)
    if fault=='stale_header':feedback['header_age_s']=.150001
    elif fault=='stale_receipt':feedback['receipt_age_s']=.150001
    elif fault=='stale_object':sample['received_monotonic_s']=-.2
    elif fault=='names':feedback['joint_names'][0]='unknown'
    elif fault=='held':feedback['positions'][7]=.035
    elif fault=='relabelled':sample['sequence']=1
    else:at=-.001
    with pytest.raises(ValueError):window.add(sample,feedback,at)
    assert window.failed and window.reset_count==0
    assert len(window.observations)==1


def test_position_drift_resets_instead_of_disappearing_from_evidence():
    window=ResetSettlingWindow(0.);window.add(*row(0.))
    sample,feedback,at=row(.05);feedback['positions'][0]=.001001
    assert not window.add(sample,feedback,at)
    assert window.observations[-1]['reset_reason']=='finite_position_drift'
    assert window.reset_count==1 and window.active_start is None


def test_waiting_samples_count_toward_capacity_and_cannot_be_dropped():
    window=ResetSettlingWindow(0.)
    sample,feedback,at=row(0.);feedback['velocities'][7]=.003
    for _ in range(128):assert not window.add(sample,feedback,at)
    with pytest.raises(ValueError):window.add(sample,feedback,at)
    assert len(window.observations)==128 and window.failed


def test_v1_behavior_and_all_numeric_thresholds_remain_unchanged():
    for key,value in SPEC.items():
        if key!='policy':assert CONTRACT[key]==value and type(CONTRACT[key]) is type(value)
    old=SettlingWindow(0.);old.add(*row(0.))
    sample,feedback,at=row(.05);feedback['velocities'][7]=.003
    with pytest.raises(ValueError):old.add(sample,feedback,at)
    new=ResetSettlingWindow(0.)
    for i in range(21):
        sample,feedback,at=row(i*.05);feedback['velocities'][7]=.002
        accepted=new.add(sample,feedback,at)
    assert accepted and new.reset_count==0


@pytest.mark.parametrize('fault',['ready_type','segment_type','reset_count','active_start','drop_motion','promote','contract'])
def test_event_replay_rejects_relabelled_or_missing_history(fault):
    window=ResetSettlingWindow(0.)
    for i in range(11):window.add(*row(i*.05))
    sample,feedback,at=row(.55);feedback['velocities'][7]=.003
    window.add(sample,feedback,at)
    for i in range(12,21):window.add(*row(i*.05))
    event=deepcopy(window.snapshot())
    if fault=='ready_type':event['observations'][0]['ready']=1
    elif fault=='segment_type':event['observations'][-1]['segment']=True
    elif fault=='reset_count':event['reset_count']=True
    elif fault=='active_start':event['active_start']=True
    elif fault=='drop_motion':event['observations'].pop(11)
    elif fault=='promote':event['observations'][11]['ready']=True
    else:event['contract']['maximum_wait_s']=3.
    assert event_errors(event)


def test_observation_reader_preserves_motion_while_command_reader_stays_strict():
    from test_shared_hand_execution import feedback
    from panda_manipulation.shared_hand_execution import measured_feedback,settling_motion_feedback
    message=feedback([.025,.025]);message.velocity[-2]=-.003679383297414074
    before=deepcopy(message)
    observed=settling_motion_feedback(message,10.1,.1)
    assert observed['velocities'][-2]==message.velocity[-2]
    with pytest.raises(ValueError):measured_feedback(message,10.1,.1)
    assert message==before


@pytest.mark.parametrize('fault',['nan','inf','old','duplicate','asymmetric'])
def test_observation_reader_does_not_turn_bad_data_into_motion_waits(fault):
    from test_shared_hand_execution import feedback
    from panda_manipulation.shared_hand_execution import settling_motion_feedback
    message=feedback([.025,.025]);now=10.1
    if fault=='nan':message.velocity[-1]=nan
    elif fault=='inf':message.position[-1]=inf
    elif fault=='old':now=11.
    elif fault=='duplicate':message.name[-1]=message.name[-2]
    else:message.position[-1]=.027
    with pytest.raises(ValueError):settling_motion_feedback(message,now,.1)


def test_actual_v2_observer_resets_on_motion_and_charges_the_original_budget(monkeypatch):
    from test_payload_settling import observer_node
    from panda_manipulation.payload_settling_reset import POLICY
    module,node,clock,update=observer_node(monkeypatch)
    node.payload_settling_policy=POLICY;complete=[];failed=[]
    module.observe(node,complete.append,failed.append)
    for i in range(1,21):
        update(i*.05)
        node.latest_joint_state.velocity[7]=-.003679383297414074 if i==11 else 0.
        node.timers[0].callback()
    assert len(complete)==1 and not failed
    event=complete[0]
    assert event['reset_count']==1 and event['active_start']==12
    assert event['observations'][11]['feedback']['velocities'][7]==-.003679383297414074
    assert not module.event_errors(event)
    assert node.computation_budget.consumed==pytest.approx(1.)
    import json
    start=json.loads(node.start_markers[0].data)
    assert start['settling_policy']==POLICY and start['transaction']==1
    assert start['started_monotonic_s']==event['started_monotonic_s'] and start['stamp_ns']==1000000000
    assert not any(e['kind'].startswith('controller_wait') for e in node.computation_budget.events)
    assert node.destroyed==node.timers


@pytest.mark.parametrize('fault',['nan','stale','budget','timeout','inactive'])
def test_actual_v2_observer_cannot_recover_a_hard_fault_or_admit_after_stop(monkeypatch,fault):
    from test_payload_settling import observer_node
    from panda_manipulation.payload_settling_reset import POLICY
    module,node,clock,update=observer_node(monkeypatch)
    node.payload_settling_policy=POLICY;complete=[];failed=[]
    if fault=='budget':update(39.5)
    module.observe(node,complete.append,failed.append)
    if fault=='inactive':node.active=False;node.timers[0].callback()
    elif fault=='budget':update(40.01);node.timers[0].callback()
    elif fault=='timeout':
        for i in range(1,102):
            update(i*.02);node.latest_joint_state.velocity[7]=.003
            node.timers[0].callback()
    else:
        update(.05)
        if fault=='nan':node.latest_joint_state.velocity[7]=nan
        else:node.latest_joint_state_received_monotonic_s=-1.
        node.timers[0].callback()
    assert not complete and bool(failed)==(fault!='inactive')
    assert node.timers[0].cancelled and node.destroyed==node.timers
    assert node.payload_settling_events[0]['accepted'] is False


@pytest.mark.parametrize('native',[False,True])
@pytest.mark.parametrize('excluded',[False,True])
def test_v2_readback_binds_calibration_and_nonexcluded_budget(native,excluded):
    from panda_manipulation.payload_settling import readback_errors
    from panda_manipulation.payload_settling_reset import POLICY
    from panda_manipulation.computation_budget import ComputationBudget
    clock=[0.];budget=ComputationBudget(lambda:clock[0]);budget.start();budget.admit('payload_settling')
    if excluded:
        clock[0]=.2;budget.pause_controller('/not-settling')
        clock[0]=.4;budget.resume_controller('/not-settling',True)
    clock[0]=1.2;budget.finish(True)
    window=ResetSettlingWindow(0.)
    for i in range(21):window.add(*row(i*.05))
    sample,feedback,at=row(1.05)
    observation=dict(sample=sample,feedback=feedback,sampled_monotonic_s=at,observed_monotonic_s=at)
    result=dict(payload_settling_policy=POLICY,payload_settling_contract=deepcopy(CONTRACT),
        payload_settling_events=[window.event()],computation_budget=budget.snapshot(),
        native_payload_calibration=observation,payload_contact_events=[dict(calibration=dict(observation=observation))])
    assert bool(readback_errors(result,native)) is excluded
    result['payload_settling_events'][0]['policy']='shared_payload_settling_v1'
    assert readback_errors(result,native)
