from copy import deepcopy
import gc
from types import SimpleNamespace as NS

import pytest
from control_msgs.msg import JointTrajectoryControllerState

from panda_manipulation.hand_effort_runtime import TaskEffortRuntime,ObservationPending
from panda_manipulation import bounded_hand_effort as effort
from test_hand_effort_control import Node as TransportNode
from panda_manipulation.wrist_seed import HOME


class Node(TransportNode):
    def __init__(self):
        super().__init__();self.active=True;self.failures=[]
        self.payload_contact_session=NS(phase='READY_WORLD',busy=False,events=[dict(sequence=1)],expected=dict(owner='test'))
    def get_clock(self):return NS(now=lambda:NS(nanoseconds=int(round((self.clock[0]+100.)*1e9))))
    def finish_failed(self,reason):self.failures.append(reason);self.active=False


def message(node,target=.04,ff=0.,future_ns=0):
    result=JointTrajectoryControllerState();stamp=node.get_clock().now().nanoseconds-1000000+future_ns
    result.header.stamp.sec=stamp//1000000000;result.header.stamp.nanosec=stamp%1000000000
    result.joint_names=effort.JOINTS
    result.reference.positions=[target]*2;result.reference.velocities=[0.]*2
    result.feedback.positions=[target+ff/1200.]*2;result.feedback.velocities=[0.]*2
    result.error.positions=[target-result.feedback.positions[0]]*2;result.error.velocities=[0.]*2
    result.output.effort=[1200.*result.error.positions[0]+ff]*2
    return result


def fixture():
    node=Node();runtime=TaskEffortRuntime(node,clock=lambda:node.clock[0],attach=False,inputs=lambda:dict(test_identity=True))
    done=[];errors=[];runtime.on_state(message(node))
    runtime.prepare(lambda:done.append('ready'),errors.append)
    return node,runtime,done,errors


def measured(fingers=None):
    return dict(joint_names=[f'panda_joint{i}' for i in range(1,8)]+effort.JOINTS,
        positions=[.4,-.7,.1,-2.2,.2,1.5,.8]+(fingers or [.04,.04]),velocities=[0.]*9,
        stamp_ns=1,header_age_s=0.,receipt_age_s=0.)


def dispatch(runtime,target=.024,start=None):
    command,samples,admission=runtime.reference(start or measured(),target)
    runtime.before_dispatch(admission)
    return command,samples,admission


def feed_hold(node,runtime,target,ff,done,errors):
    runtime.on_state(message(node,target,ff))
    runtime.verify_terminal(target,node.get_clock().now().nanoseconds,node.clock[0],lambda:done.append('held'),errors.append)
    for _ in range(52):
        node.clock[0]+=.02;runtime.on_state(message(node,target,ff))


def test_task_reference_is_admitted_away_from_home_and_keeps_current_contact_owner():
    node,runtime,done,errors=fixture();command,samples,admission=dispatch(runtime)
    assert done==['ready'] and not errors and command['points'][0]['time_from_start_s']==0.
    assert all(row[:7]==measured()['positions'][:7] for row in samples)
    assert admission['owner']['phase']=='READY_WORLD' and admission['dispatched']
    assert runtime.mode=='COMMAND'


def test_terminal_hold_is_required_before_continuation_and_updates_acknowledged_effort():
    node,runtime,done,errors=fixture();dispatch(runtime)
    feed_hold(node,runtime,.024,-3.,done,errors)
    assert done==['ready','held'] and not errors and runtime.mode=='HOLD' and runtime.held_ff==-3.
    proof=[event for event in runtime.events if event['kind']=='terminal_hold'][0]
    assert proof['verified'] and len(proof['records'])>=51


@pytest.mark.parametrize('already_collecting',[False,True])
def test_release_hold_reference_velocity_matches_final_stationary_gate(already_collecting):
    node,runtime,done,errors=fixture()
    dispatch(runtime,.035)
    proof=runtime.verify_terminal(.035,node.get_clock().now().nanoseconds,node.clock[0],
                                  lambda:done.append('held'),errors.append)
    if already_collecting:
        node.clock[0]+=.004
        runtime.on_state(message(node,.035))
        assert len(proof['records'])==1
    node.clock[0]+=.004
    moving=message(node,.035)
    speed=6.573626399886123e-7
    moving.reference.velocities=[speed,0.]
    moving.error.velocities=[speed,0.]
    moving.output.effort=[4.*speed,0.]
    runtime.on_state(moving)
    if not already_collecting:
        assert proof['prehold_samples']==1 and not proof['records']
    for _ in range(52):
        node.clock[0]+=.02
        runtime.on_state(message(node,.035))
    if already_collecting:
        assert not proof['verified'] and done==['ready']
        assert any('stationary feedback or derived effort differs' in v for v in errors)
    else:
        assert proof['verified'] and done==['ready','held'] and not errors
        assert all(row['snapshot']['reference_velocities_m_s']==[0.,0.] for row in proof['records'])


def test_guarded_timed_samples_replay_without_weakening_hold(monkeypatch):
    from panda_manipulation.hand_effort_readback import replay_controller
    node,runtime,done,errors=fixture();dispatch(runtime)
    epoch=1_790_000_000_000_000_000
    monkeypatch.setattr('panda_manipulation.hand_effort_runtime.time.time_ns',
                        lambda:epoch+int(node.clock[0]*1e9))
    runtime.verify_terminal(.024,node.get_clock().now().nanoseconds,node.clock[0],
                            lambda:done.append('held'),errors.append)
    for i in range(52):
        node.clock[0]+=.02
        runtime.on_timed_state(message(node,.024,-3.),{'publication_sequence_number':i+1})
    proof=next(event for event in runtime.events if event['kind']=='terminal_hold')
    assert proof['verified'] and not errors and done==['ready','held']
    assert all(replay_controller(r)['receipt_age_s']==0. for r in proof['records'])
    assert [r['delivery']['publication_sequence_number'] for r in proof['records']]==list(range(1,52))


@pytest.mark.parametrize('fault',[None,'overflow','overlap','bad_cpu','unknown_hold','uncovered'])
def test_executor_witness_attributes_only_bounded_and_ordered_overlap(fault):
    from panda_manipulation.hand_effort_runtime import HandExecutorTrace,executor_gap_report
    from panda_manipulation.hand_effort_observation import delivery_record
    trace=HandExecutorTrace()
    first=1_000_000_000
    trace.append(2,'Subscription:/hand',first-1_000_000,first,first+2_000_000,1_000_000)
    trace.append(2,'Timer:work',first+2_000_000,first+4_000_000,first+100_000_000,89_000_000)
    trace.append(2,'Subscription:/hand',first+100_000_000,first+143_000_000,first+145_000_000,800_000)
    report=trace.report()
    if fault=='overflow':report['dropped']=1
    elif fault=='overlap':report['spans'][1][2]-=3_000_000
    elif fault=='bad_cpu':report['spans'][1][-1]+=100_000_000
    elif fault=='unknown_hold':report['spans'][1][0]=3
    elif fault=='uncovered':del report['spans'][1]
    records=[]
    for n,s in enumerate((1.,1.144)):
        records.append(dict(snapshot=dict(stamp_ns=(10+n)*1_000_000,observed_monotonic_s=s,receipt_age_s=0.),
            delivery=delivery_record(None,s,1_790_000_000_000_000_000+int(s*1e9))))
    holds=[dict(sequence=2,target_m=.024,records=records)]
    if fault in ('overlap','bad_cpu','unknown_hold'):
        with pytest.raises(ValueError,match='order, owner or thread CPU'):
            executor_gap_report(report,holds)
        return
    result=executor_gap_report(report,holds)['holds'][0]
    assert result['callback_gap_ns']==144_000_000
    assert result['conclusion']==('incomplete_executor_coverage' if fault else 'one_handler_occupied_at_least_half')
    if not fault:
        assert result['largest_handler']['whole_handler_cpu_ns']==89_000_000
        assert result['largest_handler']['overlap_ns']==96_000_000 and result['uncovered_ns']==0


@pytest.mark.parametrize('fault',[None,'no_gc','bad_phase','bad_gc','legacy'])
def test_tactile_handler_partitions_take_body_and_overlapping_gc(fault):
    from panda_manipulation.hand_effort_runtime import HandExecutorTrace,TACTILE_LABEL,executor_gap_report
    from panda_manipulation.hand_effort_observation import delivery_record
    trace=HandExecutorTrace()
    base=1_000_000_000
    def at(ms):return base+ms*1_000_000
    trace.append(4,'Subscription:/hand',at(-1),at(0),at(2),1_000_000)
    trace.append(4,TACTILE_LABEL,at(2),at(4),at(126),120_000_000,
                 dict(take=[at(5),at(119),112_000_000],body=[at(120),at(125),4_000_000],
                      gc=[[2,at(9),at(112)]],gc_open=None,gc_incomplete=False))
    trace.append(4,'Subscription:/hand',at(126),at(143),at(145),800_000)
    data=trace.report()
    detail=data['tactile_details'][0]
    if fault=='no_gc':detail['gc']=[]
    elif fault=='bad_phase':detail['body'][0]=at(110)
    elif fault=='bad_gc':detail['gc'].append([1,at(111),at(113)])
    elif fault=='legacy':
        for key in ('tactile_details','tactile_detail_policy','tactile_dropped'):
            data.pop(key)
    rows=[dict(snapshot=dict(stamp_ns=i+1,observed_monotonic_s=s,receipt_age_s=0.),
              delivery=delivery_record(None,s,1_790_000_000_000_000_000+int(s*1e9)))
          for i,s in enumerate((1.,1.144))]
    holds=[dict(sequence=4,target_m=.024,records=rows)]
    if fault in ('bad_phase','bad_gc'):
        with pytest.raises(ValueError,match='tactile'):
            executor_gap_report(data,holds)
        return
    largest=executor_gap_report(data,holds)['holds'][0]['largest_handler']
    if fault=='legacy':
        assert 'tactile_timing' not in largest
    else:
        expected=('take_and_typed_conversion_occupied_at_least_half' if fault=='no_gc'
                  else 'same_thread_gc_occupied_at_least_half')
        assert largest['tactile_timing']['conclusion']==expected
        assert largest['tactile_timing']['take_typed_overlap_ns']==114_000_000
        assert largest['tactile_timing']['other_handler_overlap_ns']==3_000_000


@pytest.mark.parametrize('enabled',[True,False])
@pytest.mark.parametrize('exit_path',['verified','failure','timeout','finalize','shutdown','inactive','unexpected_enable'])
def test_closed_hold_gc_scope_restores_before_success_failure_and_shutdown(enabled,exit_path):
    from panda_manipulation.hand_effort_readback import close_gc_report
    from panda_manipulation.hand_effort_runtime import CLOSE_GC_POLICY
    original=gc.isenabled()
    try:
        (gc.enable if enabled else gc.disable)()
        node,runtime,done,errors=fixture()
        runtime.defer_close_gc=True
        dispatch(runtime)
        continuations=[]
        proof=runtime.verify_terminal(.024,node.get_clock().now().nanoseconds,node.clock[0],
                 lambda:continuations.append(('success',gc.isenabled())),
                 lambda why:continuations.append(('failure',gc.isenabled())))
        assert not gc.isenabled() and not continuations
        if exit_path=='verified':
            for _ in range(52):
                node.clock[0]+=.02
                runtime.on_state(message(node,.024,-3.))
        elif exit_path=='failure':
            runtime.fault('invalid sample')
        elif exit_path=='timeout':
            node.clock[0]+=5.01
            runtime.tick()
        elif exit_path=='finalize':
            runtime.finalize('FAILED','requested stop',lambda *_:continuations.append(('failure',gc.isenabled())))
        elif exit_path=='shutdown':
            runtime.restore_close_gc('executor_shutdown')
        elif exit_path=='inactive':
            node.active=False
            runtime.tick()
        else:
            gc.enable()
            runtime.tick()
        assert gc.isenabled() is enabled and runtime.close_gc_scope is None
        assert all(state is enabled for _,state in continuations)
        assert proof['verified'] is (exit_path=='verified')
        if exit_path=='verified':
            assert ('success',enabled) in continuations
        else:
            assert not any(kind=='success' for kind,_ in continuations)
        evidence=close_gc_report(runtime.report())
        assert evidence['policy']==CLOSE_GC_POLICY and len(evidence['windows'])==1
        assert evidence['windows'][0]['restored_enabled'] is enabled
        damaged=runtime.report()
        hold=next(event for event in damaged['events'] if event['kind']=='terminal_hold')
        hold['automatic_gc_deferral']['restored_enabled']=not enabled
        with pytest.raises(ValueError,match='state restoration differs'):
            close_gc_report(damaged)
    finally:
        (gc.enable if original else gc.disable)()


def test_explicit_close_hold_gc_never_changes_open_hold():
    before=gc.isenabled()
    node,runtime,done,errors=fixture()
    runtime.defer_close_gc=True
    dispatch(runtime,.035)
    feed_hold(node,runtime,.035,0.,done,errors)
    proof=next(event for event in runtime.events if event['kind']=='terminal_hold')
    assert not errors and gc.isenabled() is before and 'automatic_gc_deferral' not in proof


def test_arm_period_held_effort_fault_reaches_existing_task_failure_owner():
    node,runtime,done,errors=fixture();dispatch(runtime);feed_hold(node,runtime,.024,-3.,done,errors)
    node.clock[0]+=.02;runtime.on_state(message(node,.024,0.))
    assert node.failures and not node.active and runtime.mode=='FAILED'


@pytest.mark.parametrize('damage',['phase','owner','reference','effort','moving_reference'])
def test_pre_dispatch_rejects_changed_phase_owner_or_controller_reference(damage):
    node,runtime,done,errors=fixture();_,_,admission=runtime.reference(measured(),.024)
    if damage=='phase':node.payload_contact_session.phase='APPROACH_WORLD'
    elif damage=='owner':node.payload_contact_session.expected['owner']='other'
    else:
        node.clock[0]+=.02;raw=message(node,.035 if damage=='reference' else .04,-3. if damage=='effort' else 0.)
        if damage=='moving_reference':raw.reference.velocities=[.001]*2;raw.error.velocities=[.001]*2;raw.output.effort=[.004]*2
        runtime.latest=(raw,node.clock[0])
    with pytest.raises(ValueError):runtime.before_dispatch(admission)
    assert admission['dispatched'] is False


def test_future_clock_uses_only_previously_verified_aligned_raw_snapshot():
    node,runtime,done,errors=fixture();runtime.snapshot();old=runtime.last_valid_message[0]
    node.clock[0]+=.001;runtime.latest=(message(node,future_ns=10000000),node.clock[0])
    row=runtime.snapshot();wire=runtime.wire_snapshot(row)
    assert wire['raw_message']['header']['stamp']['sec']==old.header.stamp.sec
    assert row['stamp_ns']==old.header.stamp.sec*1000000000+old.header.stamp.nanosec


def test_missing_controller_observation_is_explicit_pending_not_a_fabricated_reference():
    node=Node();runtime=TaskEffortRuntime(node,clock=lambda:node.clock[0],attach=False,inputs=lambda:{})
    runtime.prepare(lambda:None,pytest.fail)
    with pytest.raises(ObservationPending):runtime.reference(measured(),.024)


def test_known_zero_finish_restores_original_clamps_and_preserves_success():
    node,runtime,done,errors=fixture();node.clock[0]+=.01;runtime.on_state(message(node))
    runtime.finalize('SUCCESS','',lambda state,why:done.append((state,why)))
    assert runtime.finished and done[-1]==('SUCCESS','')
    assert node.values==effort.controller_requirements(reserved=False)


def test_canceled_arm_keeps_zero_effort_reservation_without_another_write():
    from panda_manipulation.arm_stop_feedback import REASON
    from panda_manipulation.hand_effort_runtime import ARM_STOP_RESERVATION
    node,runtime,done,errors=fixture()
    node.arm_motion_cancel_probe=True
    dispatch(runtime,.035)
    feed_hold(node,runtime,.035,0.,done,errors)
    before=len(node.calls)
    reason='ompl_to_pre_grasp: '+REASON
    runtime.finalize('FAILED',reason,lambda state,why:done.append((state,why)))
    assert not errors and done[-1]==('FAILED',reason) and len(node.calls)==before
    assert node.values==effort.controller_requirements(reserved=True)
    assert runtime.events[-1]['reason']==ARM_STOP_RESERVATION


@pytest.mark.parametrize('state',['SUCCESS','FAILED'])
def test_held_finish_retains_headroom_instead_of_allowing_twenty_plus_three(state):
    node,runtime,done,errors=fixture();dispatch(runtime);feed_hold(node,runtime,.024,-3.,done,errors)
    before=len(node.calls);runtime.finalize(state,'held task end',lambda value,why:done.append((value,why)))
    assert runtime.finished and done[-1][0]=='FAILED' and len(node.calls)==before
    assert node.values==effort.controller_requirements(reserved=True)


def test_controller_channel_staleness_and_duplicate_stamp_changes_fail_closed():
    node,runtime,done,errors=fixture();runtime.tick();node.clock[0]+=.6;runtime.tick()
    assert node.failures and runtime.mode=='FAILED'
    node,runtime,done,errors=fixture();raw=message(node);runtime.on_state(raw)
    changed=deepcopy(raw);changed.feedback.positions[0]+=.0001;changed.error.positions[0]-=.0001
    runtime.on_state(changed)
    assert node.failures and runtime.mode=='FAILED'


def test_holding_cannot_extend_original_endpoint_deadline():
    node,runtime,done,errors=fixture();dispatch(runtime)
    runtime.verify_terminal(.024,node.get_clock().now().nanoseconds,node.clock[0],lambda:done.append('held'),errors.append)
    node.clock[0]+=5.01;runtime.tick()
    assert errors and 'five-second' in errors[0] and 'held' not in done


def test_late_failure_during_restore_cannot_be_promoted_to_success():
    node,runtime,done,errors=fixture();node.async_mode=True
    runtime.finalize('SUCCESS','',lambda state,why:done.append((state,why)))
    assert runtime.finalizing and not runtime.finished
    runtime.finalize('FAILED','task stop while restoring',lambda *args:pytest.fail('duplicate terminal callback'))
    while node.pending:node.respond(*node.pending.pop(0))
    assert runtime.finished and done[-1]==('FAILED','task stop while restoring')
    assert node.values==effort.controller_requirements(reserved=False)


def test_unowned_moving_reference_during_arm_period_fails_even_at_zero_effort():
    node,runtime,done,errors=fixture();node.clock[0]+=.02;raw=message(node)
    raw.reference.velocities=[.001]*2;raw.error.velocities=[.001]*2;raw.output.effort=[.004]*2
    runtime.on_state(raw)
    assert node.failures and runtime.mode=='FAILED'


def test_nonterminal_cleanup_request_is_rejected_without_side_effects():
    node,runtime,done,errors=fixture();before=deepcopy(runtime.report());calls=len(node.calls)
    with pytest.raises(ValueError,match='terminal state'):
        runtime.finalize('WAITING','startup',lambda *args:pytest.fail('nonterminal cleanup callback'))
    assert runtime.report()==before and len(node.calls)==calls and not runtime.finished


def test_hold_verification_timestamp_is_recorded_after_the_last_observation():
    node,runtime,done,errors=fixture();dispatch(runtime);original=runtime.snapshot
    def snapshot():
        node.clock[0]+=.0001
        return original()
    runtime.snapshot=snapshot
    feed_hold(node,runtime,.024,-3.,done,errors)
    proof=next(event for event in runtime.events if event['kind']=='terminal_hold')
    assert not errors and done==['ready','held']
    assert proof['verified_monotonic_s']>=proof['records'][-1]['snapshot']['observed_monotonic_s']


@pytest.mark.parametrize('damage',['reordered','position','unused_time','unused_nan'])
def test_controller_conflict_keeps_exact_pair_and_failure_without_flooding(damage):
    node,runtime,done,errors=fixture();old=deepcopy(runtime.latest[0]);incoming=deepcopy(old)
    if damage=='reordered':incoming.header.stamp.nanosec-=1
    elif damage=='position':incoming.feedback.positions[0]+=.0001
    elif damage=='unused_time':incoming.reference.time_from_start.sec+=1
    else:incoming.feedback.accelerations=[float('nan')]*2
    runtime.on_state(incoming);runtime.on_state(incoming)
    events=[event for event in runtime.events if event['kind']=='controller_state_conflict']
    assert len(events)==1 and runtime.mode=='FAILED' and node.failures
    event=events[0];assert event['mode_before_failure']=='HOLD'
    assert event['evidence']['previous']['feedback']['positions']==list(old.feedback.positions)
    assert event['previous_stamp_ns']>=event['incoming_stamp_ns']
    assert bool(event['invalid_paths']) is (damage=='unused_nan')
