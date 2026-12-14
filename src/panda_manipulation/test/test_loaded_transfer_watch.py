from copy import deepcopy
from math import radians
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.geometry import quaternion_from_euler
from panda_manipulation.loaded_transfer_watch import (
    FAILURE, POLICY, PoseReceipts, TransferWatch, readback_errors, sample_metrics,
)
from panda_manipulation import loaded_transfer_watch as module


def pose(frame, x=0., yaw=0.):
    return dict(frame_id=frame, position=dict(x=x, y=0., z=0.),
                orientation=quaternion_from_euler(0., 0., radians(yaw)).as_dict())


def context():
    return dict(nominal_object=pose('panda_link0', .1), reference_world=pose('world', .1),
                owned_model=pose('panda_hand', .1), world_from_base=pose('world'), source_event_sequence=7)


def sample(sequence, at, x=.1, yaw=0., hand_x=0., hand_yaw=0.):
    stamp = round(at * 1e9)
    return dict(receipt=dict(sequence=sequence, pose=pose('world', x, yaw), ros_ns=stamp, steady_s=at),
                hand=pose('world', hand_x, hand_yaw), tf_ns=stamp, ros_ns=stamp, steady_s=at)


def fixture():
    now = [2.]; inputs = [sample(1, 2.)]; owner = [True]
    watch = TransferWatch(context(), lambda seq: inputs.pop(0) if inputs else None, lambda: owner[0], lambda: now[0])
    watch.prepare();watch.sent_s=now[0]
    return watch, now, inputs, owner


def test_carry_model_moves_with_hand_and_recomputes_relative_pose():
    # A hand and object that rotate together around the hand origin preserve the model.
    s = sample(1, 2., x=.25, yaw=90., hand_x=.25, hand_yaw=90.)
    s['receipt']['pose']['position']['y']=.1
    metrics = sample_metrics(context(), **s)
    assert metrics['passed'] and metrics['translation_m'] < 1e-9 and metrics['rotation_rad'] < 1e-9


@pytest.mark.parametrize('x,yaw',[(.1021,0.),(.1,1.01)])
def test_first_fresh_over_limit_sample_triggers(x,yaw):
    watch, now, inputs, _ = fixture()
    now[0] += .1;inputs.append(sample(2,now[0],x=x,yaw=yaw))
    assert watch.tick()==FAILURE+'drift'
    assert watch.record['samples'][-1]['passed'] is False


@pytest.mark.parametrize('damage',['clock','tf','ros','sequence','owner','age','gap'])
def test_untrusted_samples_or_owner_do_not_allow_carry(damage):
    watch,now,inputs,owner=fixture()
    now[0]=2.1;s=sample(2,now[0]);inputs.append(s)
    if damage=='clock':now[0]=1.9
    elif damage=='tf':s['tf_ns']-=1
    elif damage=='ros':s['ros_ns']-=1
    elif damage=='sequence':s['receipt']['sequence']=1
    elif damage=='owner':owner[0]=False
    elif damage=='age':s['steady_s']+=.16
    else:now[0]=2.26
    assert watch.tick().startswith(FAILURE)


def test_no_fallback_to_preflight_pose_or_old_receipt_on_completion():
    watch,now,inputs,_=fixture()
    now[0]=2.12
    watch.sent_s=2.02
    inputs.append(sample(2,2.01))
    assert watch.tick() is None
    assert watch.completion_error()==FAILURE+'no in-flight observation'


def test_receipt_history_uses_only_newest_sample_with_matching_tf_and_rejects_regression():
    values=PoseReceipts()
    values.push(pose('world'),10,1.)
    values.push(pose('world'),20,1.1)
    assert values.after(0,15)['sequence']==1
    assert values.after(1,15) is None
    assert values.after(1,20)['sequence']==2
    with pytest.raises(ValueError):values.push(pose('world'),19,1.2)


def evidence(drift):
    watch, now, inputs, _ = fixture()
    now[0] = 2.1;inputs.append(sample(2,2.1,yaw=3. if drift else 0.))
    reason = watch.tick()
    c = context()
    proof = dict(passed=True, nominal_object_pose=c['nominal_object'],
        original_reference=dict(sample=dict(pose=c['reference_world'])), owned_model=c['owned_model'],
        observation=dict(fk_sampling=dict(response_poses=[pose('world'),c['world_from_base']])))
    action = dict(stage='ompl_to_pre_place', loaded_transfer_watch=watch.record, sent_monotonic_s=2.,
                  terminal_monotonic_s=2.11, outcome='FAILED' if drift else 'SUCCESS',
                  original_reason=reason, cancel_requested_monotonic_s=2.101 if drift else None,
                  cancellation=dict(verified=True) if drift else None)
    return dict(loaded_transfer_watch_policy=POLICY,final_state=action['outcome'],
        arm_action_deadline_events=[action], arm_timing_events=[
            dict(step='ompl_to_pre_place',phase='ATTACHED_TRANSFER',controller_commanded=True)],
        loaded_reverse_execution_audits=[dict(pre_transfer_attachment_check=proof,anchor=dict(source_event_sequence=7))])


@pytest.mark.parametrize('drift',[False,True])
def test_terminal_replay_matches_projection_and_rejects_changed_evidence(drift):
    task=evidence(drift)
    assert not readback_errors(task)
    for damage in ('metric','pose','owner','terminal','coverage'):
        changed=deepcopy(task);event=changed['arm_action_deadline_events'][0];record=event['loaded_transfer_watch']
        if damage=='metric':record['samples'][-1]['rotation_rad']+=.01
        elif damage=='pose':record['samples'][-1]['tf_ns']-=1
        elif damage=='owner':record['context']['source_event_sequence']+=1
        elif damage=='terminal':
            if drift:event['cancellation']=None
            else:event['terminal_monotonic_s']+=.3
        else:changed['arm_timing_events']=[]
        assert readback_errors(changed)


@pytest.mark.parametrize('fault',[None,'clock','prefix','refresh','reverse','preview','old_audit','preflight'])
def test_calibrated_suffix_owns_one_stamped_watch_and_admission(fault):
    from panda_manipulation.post_lift_refresh import POLICY as REFRESH
    task=evidence(True)
    event,=task['arm_action_deadline_events']
    watch=event['loaded_transfer_watch']
    world=dict(frame_id='default',world_sha256='a'*64)
    watch.update(contract=module.clock_contract(module.ACQUISITION_CLOCK,world),acquisition_start_ros_ns=2*10**9)
    for row in watch['samples']:
        receipt=row['receipt']
        receipt.update(received_ros_ns=receipt['ros_ns'],source_frame_id='default',child_frame_id='target_cube')
    audit,=task.pop('loaded_reverse_execution_audits')
    task.update(enable_calibrated_suffix=True,calibrated_suffix_audit=dict(audit,preview_passed=True),
                start_scene_admission=dict(world_sha256=world['world_sha256']),
                loaded_transfer_pose_clock=module.ACQUISITION_CLOCK,loaded_transfer_pose_world_binding=world,
                post_lift_refresh_policy=REFRESH,loaded_transfer_watch_admission_policy=module.ADMISSION_POLICY,
                loaded_transfer_preflight_events=[dict(contract=module.ADMISSION_SPEC,
                    started_monotonic_s=1.99,completed_monotonic_s=2.,outcome='ACCEPTED',reason=None,
                    attempts=[dict(monotonic_s=2.,sample_received=True,status='fresh stamped sample')],
                    watch=watch,used=True)])
    if fault=='clock':task['loaded_transfer_pose_clock']=module.RECEIPT_CLOCK
    elif fault=='prefix':task['grip_compare_prefix']={}
    elif fault=='refresh':task['post_lift_refresh_policy']='none'
    elif fault=='reverse':task['loaded_reverse_branch_policy']='private_loaded_reverse_seed_v1'
    elif fault=='preview':task['calibrated_suffix_audit']['preview_passed']=False
    elif fault=='old_audit':task['loaded_reverse_execution_audits']=[audit]
    elif fault=='preflight':task.pop('loaded_transfer_watch_admission_policy')
    assert bool(readback_errors(task)) is (fault is not None)


def test_pre_send_stale_refusal_retains_only_preflight_evidence():
    task=evidence(False);event,=task['arm_action_deadline_events'];record=event['loaded_transfer_watch']
    record['samples']=record['samples'][:1]
    event.update(outcome='FAILED',transport_attempted=False,sent_monotonic_s=record['samples'][0]['steady_s']+.159,
        accepted_monotonic_s=None,terminal_monotonic_s=None,goal_uuid=[],stop_unconfirmed=False,
        original_reason='arm goal dispatch failed: stale preflight')
    task['final_state']='FAILED';task['arm_timing_events'][0]['controller_commanded']=False
    assert not readback_errors(task)
    event['accepted_monotonic_s']=event['sent_monotonic_s']+.01
    assert readback_errors(task)


def admission_fixture(monkeypatch,available_after=2,drift=False,ready_state=None,require_new_receipts=False):
    now=[2.];timers=[];success=[];failures=[];attempts=[0]
    def observe(sequence):
        attempts[0]+=1
        watch.observation_status='waiting for aligned TF'
        if attempts[0]<=available_after:return None
        watch.observation_status='fresh receipt-aligned sample'
        return sample(sequence+1,now[0],yaw=3. if drift else 0.)
    watch=TransferWatch(context(),observe,lambda:True,lambda:now[0])
    watch.observation_status='not attempted'
    node=NS(active=True,loaded_transfer_now=lambda:now[0],loaded_transfer_preflight_events=[],
        create_timer=lambda *args,**kwargs:(timers.append(NS(cancel=lambda:None,callback=args[1])) or timers[-1]),
        destroy_timer=lambda timer:None)
    monkeypatch.setattr(module,'build_for_node',lambda _:watch)
    module.admit_for_node(node,success.append,failures.append,ready_state=ready_state,require_new_receipts=require_new_receipts)
    return node,watch,now,timers,success,failures


@pytest.mark.parametrize('late',[False,True])
def test_selector_needs_two_new_receipts_within_old_deadline(monkeypatch,late):
    from panda_manipulation import private_loaded_reverse as loaded
    source=NS(computation_budget=NS(check=lambda:None))
    stamps=[1.99,1.999]
    monkeypatch.setattr(loaded,'verify_anchor',lambda *args:dict(captured_monotonic_s=2.10,joint_received_monotonic_s=stamps[0],
        physical_reference=dict(sample=dict(received_monotonic_s=stamps[1]))))
    node,watch,now,timers,success,failures=admission_fixture(monkeypatch,available_after=0,require_new_receipts=True,
        ready_state=lambda after,r:loaded.dispatch_anchor_pending(source,{},after=after,receipts=r))
    assert not success and not watch.record['samples']
    stamps[0]=2.02;now[0]=2.03;timers[0].callback()
    assert not success and not watch.record['samples']
    stamps[1]=2.04;now[0]=2.16 if late else 2.05;timers[0].callback()
    event=node.loaded_transfer_preflight_events[-1]
    assert bool(success)!=late and bool(failures)==late
    task=dict(select_projection_reference=True,loaded_transfer_post_start_receipts_required=True,loaded_transfer_watch_policy=POLICY,
        loaded_transfer_watch_admission_policy=module.ADMISSION_POLICY,loaded_transfer_preflight_events=[event])
    assert not module.admission_readback_errors(task,[])
    if not late:
        event['attempts'][-1]['held_receipts']['payload']=event['started_monotonic_s']
        assert module.admission_readback_errors(task,[])


def test_admission_waits_for_aligned_tf_without_motion_and_consumes_once(monkeypatch):
    node,watch,now,timers,success,failures=admission_fixture(monkeypatch)
    assert not success and not failures and len(timers)==1
    for _ in range(2):
        now[0]+=.01;timers[0].callback()
    assert success==[watch] and not failures
    event=node.loaded_transfer_preflight_events[0]
    assert len(event['attempts'])==3 and event['outcome']=='ACCEPTED'
    assert not event['contract']['command_during_wait']
    module.consume_admission(node,watch)
    with pytest.raises(ValueError):module.consume_admission(node,watch)
    assert not module.admission_readback_errors(dict(loaded_transfer_watch_policy=POLICY,
        loaded_transfer_watch_admission_policy=module.ADMISSION_POLICY,loaded_transfer_preflight_events=[event]),
        [dict(loaded_transfer_watch=watch.record)])


def test_admission_never_waits_through_actual_pose_drift(monkeypatch):
    node,watch,_,timers,success,failures=admission_fixture(monkeypatch,available_after=0,drift=True)
    assert failures and not success and not timers
    assert node.loaded_transfer_preflight_events[0]['watch']['samples'][0]['passed'] is False


@pytest.mark.parametrize('expired',[False,True])
@pytest.mark.parametrize('feedback',['joint','payload'])
def test_feedback_readiness_wait_stays_inside_original_admission_window(monkeypatch,expired,feedback):
    pending=[f'waiting for fresh loaded {feedback} feedback']
    node,watch,now,timers,success,failures=admission_fixture(monkeypatch,available_after=0,
        ready_state=lambda:pending[0])
    event=node.loaded_transfer_preflight_events[0]
    assert not success and not watch.record['samples'] and not event['attempts'][0]['joint_ready']
    pending[0]=None;now[0]+=.151 if expired else .02;timers[0].callback()
    if expired:
        assert not success and failures and not watch.record['samples']
    else:
        assert success==[watch] and not failures and event['attempts'][-1]['joint_ready']
        task=dict(loaded_transfer_watch_policy=POLICY,loaded_transfer_watch_admission_policy=module.ADMISSION_POLICY,
            loaded_transfer_preflight_events=[event])
        assert not module.admission_readback_errors(task,[])
        event['attempts'][-1]['joint_ready']=False
        assert module.admission_readback_errors(task,[])


@pytest.mark.parametrize('fault',['timeout','abandoned','stale_dispatch'])
def test_admission_preserves_refusal_and_never_reuses_stale_observation(monkeypatch,fault):
    node,watch,now,timers,success,failures=admission_fixture(monkeypatch,available_after=0 if fault=='stale_dispatch' else 99)
    if fault=='stale_dispatch':
        assert success==[watch]
        now[0]+=.151
        with pytest.raises(ValueError):module.consume_admission(node,watch)
        with pytest.raises(ValueError):watch.require_dispatch_freshness(now[0])
    else:
        if fault=='timeout':now[0]+=.151
        else:node.active=False
        timers[0].callback()
        event=node.loaded_transfer_preflight_events[0]
        assert not success and event['reason']
        assert event['outcome']==('FAILED' if fault=='timeout' else 'ABANDONED')
        assert bool(failures) is (fault=='timeout')
