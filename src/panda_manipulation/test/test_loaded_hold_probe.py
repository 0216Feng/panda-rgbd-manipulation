from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import loaded_hold_probe as hold,private_loaded_reverse as loaded
from panda_manipulation.loaded_transfer_watch import POLICY as WATCH_POLICY,TransferWatch
from test_loaded_transfer_watch import context,sample,evidence


def fixture(monkeypatch,fault=None):
    now=[2.];timers=[];finished=[];messages=[];failures=[]
    node=NS(active=True,loaded_transfer_now=lambda:now[0],arm_action_deadline_events=[],gripper_command_history=[],
        computation_budget=NS(check=lambda:None),publish_demo_state=lambda *args:messages.append(args),
        finish_failed=lambda error:failures.append(error),destroy_timer=lambda timer:None)
    node.create_timer=lambda *args,**kwargs:timers.append(NS(callback=args[1],cancel=lambda:None)) or timers[-1]
    replay=evidence(False);audit=replay['loaded_reverse_execution_audits'][0]
    audit.update(whole_suffix_passed=False)
    anchor=audit['anchor'];anchor['feedback']=dict(positions=[0.]*7+[.025,.025])
    operation=NS(node=node,anchor=anchor,audit=audit)
    def verify(n,initial):
        if fault=='move' and now[0]>2.:raise ValueError('arm moved')
        if fault=='clock' and now[0]>2.:
            from panda_manipulation.shared_hand_execution import ARM_JOINTS, JOINTS, measured_feedback
            joints = NS(name=ARM_JOINTS+JOINTS, position=[0.]*9, velocity=[0.]*9,
                        header=NS(stamp=NS(sec=2, nanosec=101000000)))
            measured_feedback(joints, now[0], .001)
        return initial
    def observe(sequence):
        if fault=='no_initial' or fault=='gap' and sequence:return None
        return sample(sequence+1,now[0],yaw=2. if fault=='drift' and sequence else 0.)
    watch=TransferWatch(context(),observe,lambda:True,lambda:now[0])
    monkeypatch.setattr(loaded,'verify_anchor',verify)
    monkeypatch.setattr(hold,'build_for_node',lambda _:watch)
    hold.start(operation,lambda:finished.append(True))
    return node,operation,now,timers,finished,messages,failures


def test_stationary_observation_holds_original_commands_and_replays(monkeypatch):
    node,operation,now,timers,finished,messages,failures=fixture(monkeypatch)
    for index in range(1,17):
        now[0]=2.+.1*index;timers[0].callback()
    assert finished==[True] and not failures
    assert messages==[(hold.STEP,None,'observing'),(hold.STEP,None,'observed')]
    record=operation.audit['stationary_hold']
    assert record['outcome']=='SUCCESS' and record['command_counts_before']==record['command_counts_after']==dict(arm=0,hand=0)
    task=dict(loaded_hold_probe_policy=hold.POLICY,loaded_transfer_watch_policy=WATCH_POLICY,
        loaded_reverse_execution_audits=[operation.audit],arm_action_deadline_events=[],gripper_command_history=[])
    assert not hold.readback_errors(task)
    changed=deepcopy(task)
    changed['loaded_reverse_execution_audits'][0]['stationary_hold']['watch']['samples'][-1]['rotation_rad']=.03
    assert hold.readback_errors(changed)
    task['arm_action_deadline_events'].append(dict(sent_monotonic_s=2.5))
    assert hold.readback_errors(task)


@pytest.mark.parametrize('fault',['move','drift','gap','command','no_initial'])
def test_failure_never_starts_transfer(monkeypatch,fault):
    node,operation,now,timers,finished,_,failures=fixture(monkeypatch,fault)
    if fault=='command':node.gripper_command_history.append({})
    for index in range(1,6):
        now[0]=2.+.1*index;timers[0].callback()
    assert len(failures)==1 and not finished
    record=operation.audit['stationary_hold']
    assert record['outcome']=='FAILED' and record['reason']
    assert (record['started_monotonic_s'] is None) is (fault=='no_initial')


def test_hold_policy_requires_existing_watch():
    with pytest.raises(ValueError):hold.validate_policy(hold.POLICY,'none')


def test_clock_refusal_is_sealed_without_advancing_hold(monkeypatch):
    _, operation, now, timers, finished, _, failures = fixture(monkeypatch, 'clock')
    now[0] = 2.1
    timers[0].callback()
    assert len(failures) == 1 and not finished
    task = dict(loaded_hold_probe_policy=hold.POLICY, loaded_transfer_watch_policy=WATCH_POLICY,
                loaded_reverse_execution_audits=[operation.audit])
    raw = operation.audit['stationary_hold']['joint_feedback_refusal']
    assert raw['errors'] == ['header_ahead_of_ros_clock']
    assert not hold.readback_errors(task)
    raw['ros_now_s'] = 2.102
    assert hold.readback_errors(task)


def test_acquisition_hold_waits_for_one_tick_without_restarting_hold(monkeypatch):
    from panda_manipulation.shared_hand_execution import ARM_JOINTS,JOINTS,measured_feedback
    from test_carry_acquisition_clock import BINDING,acquisition
    now=[2.];ros=[2_000_000_000];timers=[];done=[];failures=[]
    node=NS(active=True,loaded_transfer_pose_clock='acquisition',loaded_transfer_now=lambda:now[0],
        arm_action_deadline_events=[],gripper_command_history=[],computation_budget=NS(check=lambda:None),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])),finish_failed=failures.append,
        destroy_timer=lambda _:None,publish_demo_state=lambda *_:None)
    node.create_timer=lambda *args,**kw:timers.append(NS(callback=args[1],cancel=lambda:None)) or timers[-1]
    audit=evidence(False)['loaded_reverse_execution_audits'][0]
    audit['whole_suffix_passed']=False
    audit['anchor']['feedback']=dict(positions=[0.]*7+[.025,.025])
    def feed(lead_ns=0):
        sec,nano=divmod(ros[0]+lead_ns,10**9)
        node.latest_joint_state=NS(name=ARM_JOINTS+JOINTS,position=[0.]*7+[.025,.025],velocity=[0.]*9,
            header=NS(stamp=NS(sec=sec,nanosec=nano)))
        node.latest_joint_state_received_monotonic_s=now[0]-.001
    def verify(_,anchor,*,joint_receipt=None):
        message,received=joint_receipt
        sec,nano=divmod(ros[0],10**9)
        return dict(feedback=measured_feedback(message,sec+nano*1e-9,now[0]-received),
                    captured_monotonic_s=now[0],ros_now_ns=ros[0],joint_received_monotonic_s=received)
    watch=TransferWatch(context(),lambda sequence:acquisition(sample(sequence+1,now[0])),lambda:True,
        lambda:now[0],clock='acquisition',binding=BINDING)
    monkeypatch.setattr(loaded,'verify_anchor',verify)
    monkeypatch.setattr(hold,'build_for_node',lambda _:watch)
    feed()
    hold.start(NS(node=node,anchor=audit['anchor'],audit=audit),lambda:done.append(True))
    for index in range(1,16):
        now[0]=2.+index*.1;ros[0]=round(now[0]*1e9)
        feed(1_000_000 if index==3 else 0)
        timers[0].callback()
        if index==3:
            assert not failures and not done
            now[0]+=.02;ros[0]+=20_000_000
            timers[0].callback()
    record=audit['stationary_hold']
    assert done==[True] and not failures and record['started_monotonic_s']==2. and record['completed_monotonic_s']==3.5
    task=dict(loaded_hold_probe_policy=hold.POLICY,loaded_transfer_watch_policy=WATCH_POLICY,
        loaded_transfer_pose_clock='acquisition',loaded_transfer_pose_world_binding=BINDING,
        start_scene_admission=dict(world_sha256=BINDING['world_sha256']),loaded_reverse_execution_audits=[audit])
    assert not hold.readback_errors(task)
