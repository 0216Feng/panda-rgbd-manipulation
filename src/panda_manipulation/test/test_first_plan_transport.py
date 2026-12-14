"""First plan-only transport evidence must not change the motion budget or replay."""

from time import monotonic_ns
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.action import MoveGroup
from rclpy.task import Future
from unique_identifier_msgs.msg import UUID

from panda_manipulation.computation_budget import BudgetExceeded,ClientProxy
from panda_manipulation.shared_numeric_limits import POLICY as NUMERIC
from test_computation_budget import Node,budget_fixture


def planning_goal():
    goal=MoveGroup.Goal()
    goal.planning_options.plan_only=True
    goal.request.group_name='panda_arm'
    goal.request.num_planning_attempts=1
    goal.request.allowed_planning_time=5.
    goal.request.max_velocity_scaling_factor=.15
    goal.request.max_acceleration_scaling_factor=.15
    return goal


def setup():
    budget,clock=budget_fixture()
    node=Node(budget)
    node.first_budgeted_plan_transport=None
    node.numeric_limits_policy=NUMERIC
    node.numeric_planning_calls=[]
    sends,result_requests=[],[]
    accepted=Future();result=Future()
    def send(goal,**kwargs):
        sends.append((goal,kwargs))
        return accepted
    def request_result():
        result_requests.append(True)
        return result
    def accept(ok=True,identity=None):
        if identity is None:identity=sends[0][1]['goal_uuid']
        handle=NS(goal_id=identity,accepted=ok,get_result_async=request_result)
        accepted.set_result(handle)
        return handle
    return node,budget,clock,ClientProxy(NS(send_goal_async=send),node,'/move_action','planning'),sends,result_requests,accept,result


def test_same_uuid_binds_first_goal_submission_ack_and_result():
    node,budget,_,client,sent,requests,accept,result=setup()
    explicit=UUID(uuid=list(range(16)))
    pending=client.send_goal_async(planning_goal(),goal_uuid=explicit)
    trace=node.first_budgeted_plan_transport
    assert trace.snapshot()['phase']=='awaiting_goal_response'
    assert sent[0][1]['goal_uuid'] is explicit
    accept()
    assert trace.snapshot()['phase']=='accepted_without_result_request'
    out=[]
    pending.result().get_result_async().add_done_callback(lambda done:out.append(done.result().status))
    assert trace.snapshot()['phase']=='awaiting_result' and requests==[True]
    result.set_result(NS(status=4,result=NS(error_code=NS(val=1))))
    observed=trace.snapshot()
    assert observed['goal_uuid']==bytes(explicit.uuid).hex() and observed['phase']=='result_received'
    assert observed['events'][-1]['action_status']==4 and observed['events'][-1]['moveit_error_code']==1
    assert out==[4] and budget.paused is None
    assert len(node.numeric_planning_calls)==1 and node.numeric_planning_calls[0]['effective_timeout_s']==5.


@pytest.mark.parametrize('terminal',('explicit_stop','budget_exhausted'))
def test_late_result_does_not_continue_or_change_cutoff(terminal):
    node,budget,clock,client,_,_,accept,result=setup()
    pending=client.send_goal_async(planning_goal())
    accept()
    replies=[]
    pending.result().get_result_async().add_done_callback(lambda done:replies.append(done.result()))
    cutoff=monotonic_ns()
    if terminal=='budget_exhausted':
        clock[0]=41.
        with pytest.raises(BudgetExceeded):budget.check()
    budget.finish(False)
    result.set_result(NS(status=4,result=NS(error_code=NS(val=1))))
    trace=node.first_budgeted_plan_transport
    assert trace.snapshot()['phase']=='result_received'
    assert trace.snapshot(cutoff)['phase']=='awaiting_result' and not replies


def test_late_ack_does_not_run_the_task_callback():
    node,budget,_,client,_,_,accept,_=setup()
    pending=client.send_goal_async(planning_goal())
    out=[]
    pending.add_done_callback(out.append)
    cutoff=monotonic_ns()
    budget.finish(False)
    accept()
    trace=node.first_budgeted_plan_transport
    assert trace.snapshot(cutoff)['phase']=='awaiting_goal_response'
    assert trace.snapshot()['phase']=='accepted_without_result_request' and not out


def test_goal_id_mismatch_never_exposes_a_plan_result_request():
    node,_,_,client,_,requests,accept,_=setup()
    pending=client.send_goal_async(planning_goal(),goal_uuid=UUID(uuid=list(range(16))))
    accept(identity=UUID(uuid=[41]*16))
    assert node.first_budgeted_plan_transport.snapshot()['phase']=='goal_identity_mismatch'
    with pytest.raises(ValueError,match='UUID differs'):pending.result()
    assert not requests


def test_budget_denial_has_no_goal_submission_and_one_unchanged_terminal():
    node,budget,clock,client,sent,_,_,_=setup()
    clock[0]=42.
    ticket=client.send_goal_async(planning_goal())
    assert not sent and budget.terminal and budget.exhausted and node.computation_budget.paused is None
    assert node.first_budgeted_plan_transport.snapshot()['phase']=='refused_before_submission'
    with pytest.raises(BudgetExceeded):ticket.result()


def test_later_plan_requests_keep_uninstrumented_transport():
    node,_,_,client,sent,_,_,_=setup()
    client.send_goal_async(planning_goal())
    trace=node.first_budgeted_plan_transport
    client.send_goal_async(planning_goal())
    assert node.first_budgeted_plan_transport is trace
    assert len(sent)==2 and 'goal_uuid' in sent[0][1] and sent[1][1]=={}


def test_moveit_execution_does_not_use_the_plan_only_transport():
    node,_,_,client,sent,_,_,_=setup()
    goal=planning_goal()
    goal.planning_options.plan_only=False
    with pytest.raises(BudgetExceeded,match='plan-only'):client.send_goal_async(goal)
    assert not sent and node.first_budgeted_plan_transport.snapshot()['phase']=='refused_before_submission'
