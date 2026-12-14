from copy import deepcopy
from types import SimpleNamespace as NS
from pathlib import Path
import pytest
from rclpy.task import Future
from panda_manipulation.computation_budget import (
    POLICY,BudgetExceeded,ComputationBudget,ClientProxy,readback_errors,result_readback_errors)

ROOT=Path(__file__).resolve().parents[3]


def budget_fixture():
    clock=[1.];budget=ComputationBudget(lambda:clock[0]);budget.start()
    return budget,clock


def complete():
    budget,clock=budget_fixture();clock[0]=5.;budget.admit('initial_task_search')
    budget.pause_controller('/arm');clock[0]=105.;budget.resume_controller('/arm',True)
    clock[0]=108.;budget.admit('recovery_retry_search');budget.finish(True)
    return budget.snapshot()


def test_controller_wait_exclusion_and_recovery_share_one_nonreset_allowance():
    value=complete();assert value['consumed_s']==7. and value['remaining_s']==33.
    assert readback_errors(value)==[]
    assert len([e for e in value['events'] if e['kind']=='start'])==1


@pytest.mark.parametrize('damage',['time','spent','reset','late','pair','limit','remaining','finish','open','exhaustion','exclusion_admission'])
def test_replay_rejects_fabricated_resets_exclusions_and_late_admissions(damage):
    value=complete()
    if damage=='time':value['events'][2]['monotonic_s']=0.
    elif damage=='spent':value['events'][4]['consumed_s']+=1.
    elif damage=='reset':value['events'][5]['kind']='start'
    elif damage=='late':value['events'][1]['consumed_s']=41.
    elif damage=='pair':value['events'][4]['label']='/other'
    elif damage=='limit':value['limit_s']=80.
    elif damage=='remaining':value['remaining_s']=40.
    elif damage=='finish':value['events'][-1]['kind']='observation'
    elif damage=='open':value['controller_wait_open']=True
    elif damage=='exclusion_admission':value['events'][2]['label']='/other'
    else:value['exhausted']=True
    assert readback_errors(value)


def test_exhaustion_closes_all_new_work_and_late_success_is_not_promoted():
    budget,clock=budget_fixture();clock[0]=41.
    with pytest.raises(BudgetExceeded):budget.admit('controller')
    budget.finish(False)
    assert not readback_errors(budget.snapshot(),False)
    with pytest.raises(BudgetExceeded):budget.finish(True)
    with pytest.raises(BudgetExceeded):budget.start()


def test_no_overlapping_controller_wait_or_unknown_resume():
    budget,clock=budget_fixture();budget.pause_controller('/arm')
    with pytest.raises(BudgetExceeded):budget.pause_controller('/hand')
    with pytest.raises(BudgetExceeded):budget.resume_controller('/hand',True)
    with pytest.raises(BudgetExceeded):budget.finish(True)


class Node:
    def __init__(self,budget):self.computation_budget=budget;self.active=True;self.failures=[]
    def finish_failed(self,reason):self.failures.append(reason);self.active=False;self.computation_budget.finish(False)


@pytest.mark.parametrize('role,label',[('planning','/move_action'),('controller','/execute_trajectory'),
    ('controller','/panda_arm_controller/follow_joint_trajectory'),('controller','/panda_hand_controller/follow_joint_trajectory')])
@pytest.mark.parametrize('policy',['original_face_endpoint_survey_v1','goal_conditioned_wrist_endpoint_survey_v2','consistent_wrist_endpoint_survey_v3','original_contact_face_endpoint_survey_v4'])
def test_readonly_endpoint_survey_blocks_all_action_routes_before_sdk_or_budget_wait(role,label,policy):
    budget,_=budget_fixture();node=Node(budget);node.endpoint_survey_policy=policy
    node.endpoint_survey_action_block_events=[];sent=[];callbacks=[]
    client=ClientProxy(NS(send_goal_async=lambda goal:sent.append(goal)),node,label,role)
    future=client.send_goal_async(object());future.add_done_callback(callbacks.append)
    assert not sent and not callbacks and not node.active and node.failures
    assert node.endpoint_survey_action_block_events==[dict(action_name=label,role=role,commanded=False)]
    assert budget.paused is None and budget.terminal and not budget.exhausted
    with pytest.raises(ValueError,match='forbids action'):future.result()


def test_goal_result_is_requested_once_and_budget_resumes_before_task_callback():
    budget,clock=budget_fixture();node=Node(budget);accepted=Future();result=Future();calls=[]
    handle=NS(accepted=True,get_result_async=lambda:(calls.append('get_result') or result))
    raw=NS(send_goal_async=lambda goal:accepted)
    client=ClientProxy(raw,node,'/arm','controller')
    future=client.send_goal_async(object());assert budget.paused=='/arm'
    clock[0]=101.;accepted.set_result(handle);proxy=future.result()
    first=proxy.get_result_async();assert first is proxy.get_result_async()
    outcomes=[];first.add_done_callback(lambda done:outcomes.append((budget.paused,done.result())))
    result.set_result('actual SDK result')
    assert calls==['get_result'] and outcomes==[(None,'actual SDK result')]
    assert budget.check()==40.


def test_planning_goal_is_plan_only_and_capped_by_actual_remaining_allowance():
    budget,clock=budget_fixture();node=Node(budget);clock[0]=36.;sent=[];future=Future()
    client=ClientProxy(NS(send_goal_async=lambda goal:(sent.append(goal) or future)),node,'/move_action','planning')
    goal=NS(planning_options=NS(plan_only=True),request=NS(allowed_planning_time=8.))
    client.send_goal_async(goal);assert sent[0].request.allowed_planning_time==5.
    goal.planning_options.plan_only=False
    with pytest.raises(BudgetExceeded):client.send_goal_async(goal)
    assert len(sent)==1


def test_exhausted_admission_never_contacts_sdk_and_late_task_callback_is_dropped():
    budget,clock=budget_fixture();node=Node(budget);sent=[];clock[0]=41.
    client=ClientProxy(NS(send_goal_async=lambda goal:sent.append(goal)),node,'/arm','controller')
    future=client.send_goal_async(object());callbacks=[];future.add_done_callback(callbacks.append)
    assert node.failures and not sent and not callbacks
    with pytest.raises(BudgetExceeded):future.result()


def test_pregrasp_probe_caps_actual_send_without_capping_later_goals():
    from panda_manipulation.shared_numeric_limits import POLICY as NUMERIC,PREGRASP_PROBE_POLICY
    from moveit_msgs.msg import MotionPlanRequest
    budget,clock=budget_fixture();node=Node(budget);node.numeric_limits_policy=NUMERIC
    node.pregrasp_probe_policy=PREGRASP_PROBE_POLICY;node.numeric_planning_calls=[]
    sent=[]
    client=ClientProxy(NS(send_goal_async=lambda goal:sent.append(goal.request.allowed_planning_time) or Future()),
                       node,'/move_action','planning')
    marker=dict(round=1,candidate_id='shared_palm_v1_pitch+0_yaw00')
    def goal():
        return NS(planning_options=NS(plan_only=True),request=MotionPlanRequest(
            group_name='panda_arm',num_planning_attempts=1,allowed_planning_time=5.,
            max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15))
    client.send_goal_async(goal(),pregrasp_probe=marker)
    client.send_goal_async(goal())
    clock[0]=40.5
    client.send_goal_async(goal(),pregrasp_probe=marker)
    assert sent==[1.,5.,.5]
    assert [call.get('pregrasp_probe') for call in node.numeric_planning_calls]==[marker,None,marker]


@pytest.mark.parametrize('damage',['velocity','acceleration','attempts','capacity'])
def test_numeric_refusal_publishes_failure_without_sdk_send_or_callback_crash(damage):
    from panda_manipulation.shared_numeric_limits import POLICY
    from moveit_msgs.msg import MotionPlanRequest
    budget,_=budget_fixture();node=Node(budget);node.numeric_limits_policy=POLICY;node.numeric_planning_calls=[]
    request=MotionPlanRequest(group_name='panda_arm',num_planning_attempts=1,allowed_planning_time=5.,
        max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
    if damage=='velocity':request.max_velocity_scaling_factor=.03
    elif damage=='acceleration':request.max_acceleration_scaling_factor=.03
    elif damage=='attempts':request.num_planning_attempts=2
    else:node.numeric_planning_calls=[{}]*1024
    sent=[];callbacks=[]
    client=ClientProxy(NS(send_goal_async=lambda goal:sent.append(goal)),node,'/move_action','planning')
    future=client.send_goal_async(NS(planning_options=NS(plan_only=True),request=request))
    future.add_done_callback(lambda done:callbacks.append(done.result()))
    assert len(node.failures)==1 and not node.active and not sent and not callbacks
    assert budget.terminal and not budget.exhausted and not readback_errors(budget.snapshot(),False)
    with pytest.raises(ValueError):future.result()


def test_service_cleanup_unwraps_original_sdk_future_and_late_result_does_not_advance():
    budget,clock=budget_fixture();node=Node(budget);raw=Future();removed=[]
    client=ClientProxy(NS(call_async=lambda request:raw,remove_pending_request=removed.append),node,'/cartesian','rpc')
    future=client.call_async(object());client.remove_pending_request(future)
    assert removed==[raw]
    callbacks=[];future.add_done_callback(callbacks.append);clock[0]=41.
    with pytest.raises(BudgetExceeded):budget.check()
    node.finish_failed('exhausted');raw.set_result('late readonly result')
    assert not callbacks


def test_native_dispatch_history_binding_is_not_only_budget_configuration():
    value=complete()
    result=dict(final_state='SUCCESS',computation_budget_policy=POLICY,computation_budget=value,
        controller_client_history=[dict(action_name='/arm')])
    assert not result_readback_errors(result,True)
    result['controller_client_history']=[]
    assert result_readback_errors(result,True)


def test_native_recovery_cannot_reset_shared_budget_and_all_searches_clip_remaining():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    reset=source.split('  void reset_recovery_attempt(',1)[1].split('  void execute_native_recovery',1)[0]
    assert 'computation_budget_' not in reset
    for label in ('initial_task_search','calibrated_suffix_search','recovery_retreat_search','recovery_retry_search'):
        assert f'admit("{label}")' in source
    assert source.index('pause_controller(action_name)')<source.index('send_controller_goal_impl<Action>')


def test_budget_launch_defaults_remain_disabled():
    for name in ('gazebo_pick','mtc_plan_smoke','mtc_gazebo_execution'):
        source=(ROOT/f'src/panda_manipulation/launch/{name}.launch.py').read_text()
        assert "DeclareLaunchArgument('computation_budget_policy',default_value='none'" in source
