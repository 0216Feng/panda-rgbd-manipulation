from copy import deepcopy
from types import SimpleNamespace as NS
import pytest
from panda_manipulation.arm_action_deadlines import ArmActionExecution,POLICY,SPEC,readback_errors
from test_hand_cancellation import Future,acknowledge


def fixture():
    accepted,result,ack=Future(),Future(),Future();now=[100.];sent=[];success=[];failures=[];handles=[];canceled=[];timers=[]
    node=NS(create_timer=lambda *args,**kwargs:(timers.append(NS(cancel=lambda:None)) or timers[-1]),
            destroy_timer=lambda timer:None)
    handle=NS(accepted=True,goal_id=NS(uuid=list(range(16))),get_result_async=lambda:result,
              cancel_goal_async=lambda:(canceled.append(True) or ack))
    client=NS(send_goal_async=lambda goal:(sent.append(goal) or accepted))
    watch=ArmActionExecution(node,client,NS(),'/execute_trajectory','approach',handles.append,success.append,failures.append,
                            NS(),now=lambda:now[0])
    watch.record['sequence']=1;watch.start()
    return NS(watch=watch,accepted=accepted,result=result,ack=ack,now=now,sent=sent,success=success,failures=failures,
              handles=handles,canceled=canceled,handle=handle,timers=timers)


def complete(f,status=4,code=1):f.resolve(NS(status=status,result=NS(error_code=NS(val=code))))


def test_strict_success_keeps_owned_result_future_and_stops_watchdog():
    f=fixture();f.now[0]=101.;f.accepted.resolve(f.handle);f.now[0]=102.;complete(f.result)
    assert len(f.success)==1 and not f.failures and not f.canceled and len(f.sent)==1
    assert f.watch.finished and f.watch.timer is None and f.watch.record['outcome']=='SUCCESS'
    result=dict(arm_action_deadline_policy=POLICY,arm_action_deadline_contract=SPEC,final_state='SUCCESS',
                execute_trajectory_action_name='/execute_trajectory',arm_timing_events=[dict(step='approach',controller_commanded=True)],
                arm_action_deadline_events=[f.watch.record])
    assert not readback_errors(result)


def test_accept_timeout_interlocks_and_late_handle_gets_only_best_effort_cancel():
    f=fixture();f.now[0]=105.;f.watch.tick()
    assert f.failures==['arm goal acceptance timed out'] and not f.success and f.watch.stop_unconfirmed
    f.accepted.resolve(f.handle);f.watch.on_accept(f.accepted)
    assert len(f.canceled)==1 and f.watch.record['cancellation'] is None
    complete(f.result);assert not f.success


def test_result_timeout_preserves_reason_and_waits_for_owned_ack_and_terminal():
    f=fixture();f.accepted.resolve(f.handle);f.now[0]=160.;f.watch.tick()
    assert len(f.canceled)==1 and not f.failures and not f.success and f.watch.phase=='canceling'
    acknowledge(f.ack,f.handle.goal_id);assert not f.failures
    f.now[0]=160.1;complete(f.result,status=5,code=-7)
    assert f.failures==['arm result timed out'] and not f.success
    assert f.watch.record['cancellation']['verified'] and not f.watch.stop_unconfirmed
    f.watch.tick();assert len(f.canceled)==1


@pytest.mark.parametrize('fault',['denied','wrong_uuid','success','aborted','no_ack','no_terminal'])
def test_unverified_cancellation_never_unblocks_or_promotes_original_failure(fault):
    f=fixture();f.accepted.resolve(f.handle);f.now[0]=160.;f.watch.tick()
    if fault!='no_ack':acknowledge(f.ack,NS(uuid=[99]*16) if fault=='wrong_uuid' else f.handle.goal_id,1 if fault=='denied' else 0)
    if fault!='no_terminal':complete(f.result,status=4 if fault=='success' else 6 if fault=='aborted' else 5)
    f.now[0]=170.;f.watch.cancel_watch.tick()
    assert f.failures==['arm result timed out'] and not f.success and f.watch.stop_unconfirmed
    assert not f.watch.record['cancellation']['verified']


@pytest.mark.parametrize('status,code',[(6,-4),(4,-4),(5,1)])
def test_known_failure_is_not_endpoint_promoted_or_retried(status,code):
    f=fixture();f.accepted.resolve(f.handle);complete(f.result,status,code)
    assert len(f.failures)==1 and not f.success and len(f.sent)==1 and f.watch.stop_unconfirmed


def test_late_success_without_timer_tick_still_fails_deadline():
    f=fixture();f.accepted.resolve(f.handle);f.now[0]=160.01;complete(f.result)
    acknowledge(f.ack,f.handle.goal_id)
    assert not f.success and f.failures==['arm result timed out'] and f.watch.stop_unconfirmed


def test_abandon_accepted_goal_defers_failure_until_cancel_observation():
    f=fixture();f.accepted.resolve(f.handle);f.watch.abandon('original unrelated failure')
    assert not f.failures and len(f.canceled)==1
    acknowledge(f.ack,f.handle.goal_id);complete(f.result,status=5)
    assert f.failures==['original unrelated failure']


@pytest.mark.parametrize('which',['accept','result','null','reject','clock','backward'])
def test_transport_rejection_and_clock_faults_do_not_continue(which):
    f=fixture()
    if which=='accept':f.accepted.resolve(error=RuntimeError('network'))
    elif which=='null':f.accepted.resolve(None)
    elif which=='reject':f.handle.accepted=False;f.accepted.resolve(f.handle)
    elif which in ('clock','backward'):
        f.now[0]=float('nan') if which=='clock' else 99.;f.watch.tick()
    else:
        f.accepted.resolve(f.handle);f.result.resolve(error=RuntimeError('result network'))
        acknowledge(f.ack,f.handle.goal_id);f.now[0]=105.;f.watch.cancel_watch.tick()
    assert f.failures and not f.success


@pytest.mark.parametrize('damage',['timeout','accept','status','code','uuid','missing','stage','pending','cancel'])
def test_readback_rejects_configuration_only_or_incomplete_success(damage):
    f=fixture();f.accepted.resolve(f.handle);f.now[0]=101.;complete(f.result)
    result=dict(arm_action_deadline_policy=POLICY,arm_action_deadline_contract=deepcopy(SPEC),final_state='SUCCESS',
        execute_trajectory_action_name='/execute_trajectory',arm_timing_events=[dict(step='approach',controller_commanded=True)],
        arm_action_deadline_events=[deepcopy(f.watch.record)])
    event=result['arm_action_deadline_events'][0]
    if damage=='timeout':event['terminal_monotonic_s']=161.
    elif damage=='accept':event['accepted_monotonic_s']=106.
    elif damage=='status':event['action_status']=6
    elif damage=='code':event['error_code']=True
    elif damage=='uuid':event['goal_uuid']=[0]*15
    elif damage=='missing':result['arm_action_deadline_events']=[]
    elif damage=='stage':event['stage']='other'
    elif damage=='pending':event['outcome']='PENDING'
    else:event['cancellation']={}
    assert readback_errors(result)


def test_cleanup_callbacks_bypass_budget_task_continuation_guard():
    from panda_manipulation.arm_action_deadlines import raw_future
    from panda_manipulation.computation_budget import FutureGuard
    class Node:pass
    raw=Future();node=Node();node.computation_budget=NS(terminal=True,exhausted=True)
    guard=FutureGuard(raw,node);calls=[]
    raw_future(guard).add_done_callback(lambda future:calls.append(True));raw.resolve(NS())
    assert calls==[True]


def test_actual_pipeline_dispatch_records_then_delivers_single_owned_result():
    from test_virtual_gripper_state import method
    function=method('execute_arm_with_deadline');f=fixture();events=[];outcomes=[]
    node=NS(execute_client=NS(send_goal_async=lambda goal:f.accepted),execute_trajectory_action_name='/execute_trajectory',
        arm_action_deadline_events=events,arm_action_deferred_result=None,
        create_timer=lambda *args,**kwargs:NS(cancel=lambda:None),destroy_timer=lambda timer:None,
        on_execute_result=lambda *args:outcomes.append('success'),record_step=lambda *args:None,
        publish_result=lambda *args:outcomes.append(args),finish_failed=lambda reason:outcomes.append(reason))
    function.__globals__.update(Clock=lambda **kwargs:NS(),ClockType=NS(STEADY_TIME=1))
    function(node,NS(),'approach','grasp_pose','planned',lambda:None,None,NS())
    f.accepted.resolve(f.handle);complete(f.result)
    assert outcomes==['success'] and events[0]['sequence']==1 and node.arm_action_operation.finished


@pytest.mark.parametrize('fault',['budget','observer','transport',None])
def test_owned_send_ledger_follows_actual_budgeted_transport_boundary(fault):
    from rclpy.task import Future as RosFuture
    from panda_manipulation.computation_budget import ClientProxy,ComputationBudget
    class Node:
        active=True
        def create_timer(self,*args,**kwargs):return NS(cancel=lambda:None)
        def destroy_timer(self,timer):pass
        def finish_failed(self,reason):pytest.fail('observer must own terminal publication')

    clock=[100.];calls=[];failures=[];node=Node();goal=NS()
    node.computation_budget=budget=ComputationBudget(lambda:clock[0]);budget.start()
    def mark():
        assert budget.paused=='/execute_trajectory'
        calls.append('mark')
        if fault=='observer':raise ValueError('observer refused')
    def send(value):
        assert value is goal and op.record['transport_attempted']
        calls.append('wire')
        if fault=='transport':raise RuntimeError('wire error')
        return RosFuture()

    client=ClientProxy(NS(send_goal_async=send),node,'/execute_trajectory','controller')
    op=ArmActionExecution(node,client,goal,'/execute_trajectory','descent',lambda _:None,
                         lambda _:None,failures.append,None,now=lambda:clock[0],before_send=mark)
    op.record['sequence']=1
    if fault=='budget':clock[0]+=40.
    op.start()
    if fault=='budget':
        assert calls==[] and budget.exhausted and 'controller admission closed' in failures[0]
        assert not any(event['kind']=='controller_wait_begin' for event in budget.events)
    elif fault=='observer':
        assert calls==['mark'] and 'observer refused' in failures[0]
    else:
        assert calls==['mark','wire']
    assert op.record['transport_attempted'] is (fault in ('transport',None))
    assert op.stop_unconfirmed is (fault=='transport')
    assert (budget.paused is None) is (fault is not None)
    if fault is not None:
        assert op.finished and not op.record['goal_uuid'] and op.record['action_status'] is None
    else:
        assert not failures and not op.finished


def test_stale_watch_refusal_does_not_mark_send_or_unknown_stop():
    events=[];failures=[]
    def refuse(_):raise ValueError('stale preflight')
    op=ArmActionExecution(NS(),NS(send_goal_async=lambda _:events.append('wire')),NS(),'/execute_trajectory',
        'ompl_to_pre_place',lambda _:None,lambda _:None,failures.append,None,now=lambda:100.,
        transfer_watch=NS(record={},require_dispatch_freshness=refuse),before_send=lambda:events.append('marked'))
    op.record['sequence']=1
    op.start()
    assert not events and failures and not op.record['transport_attempted'] and not op.stop_unconfirmed
    result=dict(arm_action_deadline_policy=POLICY,arm_action_deadline_contract=SPEC,final_state='FAILED',
        execute_trajectory_action_name='/execute_trajectory',arm_timing_events=[],arm_action_deadline_events=[op.record])
    assert not readback_errors(result)
    op.record['goal_uuid']=list(range(16))
    assert readback_errors(result)


@pytest.mark.parametrize('screened',[False,True])
def test_preview_serialization_precedes_watched_admission_and_send_ledger(monkeypatch,screened):
    from test_virtual_gripper_state import method
    from test_carry_time_law import fixture as trajectory_fixture
    from panda_manipulation import loaded_transfer_watch as watch
    from panda_manipulation import shared_arm_timing,private_loaded_reverse
    from panda_manipulation.shared_arm_timing import trajectory_digest
    from moveit_msgs.action import ExecuteTrajectory
    function=method('handle_successful_trajectory');events=[];trajectory=trajectory_fixture()
    approval=dict(controller_commanded=False)
    node=NS(arm_action_operation=None,execute_trajectories=True,visualize_only_execution=False,
        arm_timing_policy='shared_arm_timing_v1',payload_contact_session=NS(phase='ATTACHED_TRANSFER',busy=False),
        arm_timing_approved={('ompl_to_pre_place','ATTACHED_TRANSFER',trajectory_digest(trajectory)):approval},
        controlled_snapshot=None,execution_start_check=lambda _:dict(success=True,reason=''),
        loaded_transfer_watch_policy=watch.POLICY,arm_action_deadline_policy=POLICY,
        get_logger=lambda:NS(info=lambda _:None),publish_demo_state=lambda *_:events.append('stage'),
        publish_display_trajectory=lambda *_:events.append('display'),finish_failed=lambda why:pytest.fail(why))
    node.enable_flat_transfer_duration_screen=screened
    node.private_loaded_execution=NS(anchor={})
    digests=[]
    def counted(value):
        digests.append(value)
        return trajectory_digest(value)
    monkeypatch.setattr(shared_arm_timing,'trajectory_digest',counted)
    monkeypatch.setattr(private_loaded_reverse,'dispatch_anchor_pending',lambda *_:None)
    monkeypatch.setattr(private_loaded_reverse,'verify_anchor',lambda *_:None)
    def send(*args,before_send,**kwargs):
        assert not approval['controller_commanded']
        before_send();events.append('wire')
    node.execute_arm_with_deadline=send
    node.handle_successful_trajectory=lambda *args,**kw:function(node,*args,**kw)
    def admit(_,ready,failed,**kwargs):
        assert bool(kwargs)==screened
        if screened:assert kwargs['ready_state']() is None
        events.append('admit');ready(object())
    monkeypatch.setattr(watch,'admit_for_node',admit)
    monkeypatch.setattr(watch,'consume_admission',lambda *_:events.append('consume'))
    function.__globals__['ExecuteTrajectory']=ExecuteTrajectory
    function(node,'ompl_to_pre_place','pre_place_pose',trajectory,'planned',lambda:None,NS(),shared_timing_ready=True)
    assert events==['display','admit','consume','stage','wire'] and approval['controller_commanded']
    assert len(digests)==(1 if screened else 2)


@pytest.mark.parametrize('name',['run_gripper_step','run_shared_hand_trajectory_step','handle_successful_trajectory'])
def test_actual_arm_and_hand_entrypoints_interlock_pending_owned_arm(name):
    from test_virtual_gripper_state import method
    failures=[];node=NS(arm_action_operation=NS(finished=False,record=dict(outcome='PENDING')),
                       finish_failed=failures.append)
    if name in ('run_gripper_step','run_shared_hand_trajectory_step'):method(name)(node,'close',.024,None,lambda:None)
    else:method(name)(node,'lift',None,NS(),'planned',lambda:None)
    assert len(failures)==1 and 'blocked' in failures[0]


def test_actual_task_admission_cannot_restart_after_unknown_arm_stop():
    from test_virtual_gripper_state import method
    node=NS(arm_action_operation=NS(finished=True,record=dict(outcome='FAILED')))
    method('start_pipeline')(node,{})
    assert not hasattr(node,'has_started')


def test_actual_terminal_publication_waits_for_owned_arm_abandonment():
    from test_virtual_gripper_state import method
    observed=[]
    node=NS(arm_action_operation=NS(finished=False),arm_action_deferred_result=None)
    def abandon(reason):observed.append((node.arm_action_deferred_result,reason))
    node.arm_action_operation.abandon=abandon
    method('publish_result')(node,'FAILED','original failure')
    assert node.active is False and observed==[(('FAILED','original failure'),'task stopped: original failure')]
