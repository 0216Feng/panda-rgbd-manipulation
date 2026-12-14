from types import SimpleNamespace as NS

import pytest

from panda_manipulation import bounded_hand_effort as effort
from panda_manipulation.hand_effort_runtime import POLICY,ObservationPending
from panda_manipulation.hand_cancellation import uuid_values
from test_shared_hand_execution import execution_node
from test_virtual_gripper_state import method


class Runtime:
    def __init__(self,calls):self.calls=calls;self.verified=None
    def prepare(self,done,failed):self.calls.append(('effort_prepare',None));done()
    def reference(self,measured,target,*,release=False):
        ref=measured['positions'][-2:]
        return (effort.command(ref,target,-3. if release else 0.,previous_reference=ref,quintic_release=release),
            effort.audit_reference_samples(measured['positions'],ref,target),
            dict(sequence=1,reference_audit_policy=effort.REFERENCE_AUDIT_POLICY))
    def before_dispatch(self,admission):self.calls.append(('effort_dispatch',admission))
    def verify_terminal(self,target,ros,mono,done,failed):
        self.calls.append(('effort_hold',(target,ros,mono)));self.verified=done
        return dict(sequence=2)


def fixture(valid=True,status=4,code=0):
    function,node,calls,timers=execution_node(valid=valid,status=status,code=code)
    node.gripper_execution_policy=POLICY;runtime=Runtime(calls)
    node.hand_effort_runtime=runtime
    original=node.gripper_trajectory_client.send_goal_async
    def send(goal):
        future=original(goal)
        handle=future.result()
        handle.goal_id=NS(uuid=list(range(16)))
        get_result=handle.get_result_async
        def result():
            terminal=get_result()
            node.latest_joint_state.position[-2:]=goal.trajectory.points[-1].positions
            return terminal
        handle.get_result_async=result
        return future
    node.gripper_trajectory_client.send_goal_async=send
    function.__globals__.update(ObservationPending=ObservationPending,uuid_values=uuid_values)
    return function,node,calls,timers,runtime


def test_actual_pipeline_uses_zero_time_effort_goal_but_waits_for_hold_before_next_action():
    function,node,calls,_,runtime=fixture()
    function(node,'gripper_closed',.024,'grasp_pose',lambda:calls.append(('next',None)))
    goal=next(value for kind,value in calls if kind=='goal')
    assert goal.trajectory.points[0].time_from_start.nanosec==0
    assert goal.trajectory.points[-1].time_from_start.sec==2 and goal.trajectory.points[-1].time_from_start.nanosec==0
    assert goal.trajectory.points[-1].effort==[-3.,-3.]
    assert node.gripper_execution_results[0]['success'] is False and not any(kind=='next' for kind,_ in calls)
    assert [kind for kind,_ in calls].index('effort_dispatch')<[kind for kind,_ in calls].index('goal')
    runtime.verified()
    assert node.gripper_execution_results[0]['success'] is True
    assert node.gripper_execution_results[0]['goal_uuid']==list(range(16))
    assert node.gripper_execution_results[0]['effort_hold_sequence']==2
    assert [kind for kind,_ in calls].count('next')==1


def test_release_copies_both_endpoint_derivatives_to_the_actual_action_goal():
    function,node,calls,_,runtime=fixture()
    function(node,'gripper_open',.035,'place_pose',lambda:None)
    goal=next(value for kind,value in calls if kind=='goal')
    assert [p.velocities for p in goal.trajectory.points]==[[0.,0.]]*2
    assert [p.accelerations for p in goal.trajectory.points]==[[0.,0.]]*2
    assert [p.effort for p in goal.trajectory.points]==[[-3.,-3.],[0.,0.]]
    assert runtime.verified is not None


@pytest.mark.parametrize('valid,status,code',[(False,4,0),(True,6,-5)])
def test_force_overlay_does_not_bypass_existing_collision_or_action_failure(valid,status,code):
    function,node,calls,_,runtime=fixture(valid=valid,status=status,code=code)
    function(node,'gripper_closed',.024,'grasp_pose',lambda:calls.append(('next',None)))
    assert not any(kind in ('next','effort_hold') for kind,_ in calls)
    assert any(kind=='failed' for kind,_ in calls)
    if not valid:assert not any(kind in ('goal','effort_dispatch') for kind,_ in calls)


def test_configuration_rejection_never_audits_or_sends_a_goal():
    function,node,calls,_,runtime=fixture()
    runtime.prepare=lambda done,failed:failed('configuration rejected')
    function(node,'gripper_closed',.024,None,lambda:calls.append(('next',None)))
    assert any(kind=='failed' for kind,_ in calls)
    assert not any(kind in ('goal','effort_dispatch','next') for kind,_ in calls)


def test_reference_change_after_audit_never_marks_a_goal_as_sent():
    function,node,calls,_,runtime=fixture()
    def changed(_):raise ValueError('reference changed')
    runtime.before_dispatch=changed
    function(node,'gripper_closed',.024,None,lambda:calls.append(('next',None)))
    assert not any(kind in ('goal','next') for kind,_ in calls)
    assert getattr(node,'shared_hand_stop_unconfirmed',False) is False


@pytest.mark.parametrize('prepared',[False,True])
def test_startup_waiting_publication_does_not_stop_future_effort_admission(prepared):
    from test_hand_effort_runtime import Node,message
    from panda_manipulation.hand_effort_runtime import TaskEffortRuntime
    node=Node();runtime=TaskEffortRuntime(node,clock=lambda:node.clock[0],attach=False,inputs=lambda:{})
    done=[];errors=[];runtime.on_state(message(node))
    if prepared:runtime.prepare(lambda:done.append('ready'),errors.append)
    function=method('publish_result');node.hand_effort_runtime=runtime
    node.publish_result=lambda *args:pytest.fail('WAITING entered terminal cleanup')
    class Published(Exception):pass
    def publish():raise Published()
    function.__globals__['String']=publish
    with pytest.raises(Published):function(node,'WAITING','arm controller not available yet')
    assert runtime.finished is False and runtime.finalizing is False and runtime.mode==('HOLD' if prepared else 'NEW')
    node.active=True
    runtime.prepare(lambda:done.append('readmitted'),errors.append)
    assert done==(['ready','readmitted'] if prepared else ['readmitted']) and not errors and runtime.configuration.state=='READY'


@pytest.mark.parametrize('state',['SUCCESS','FAILED'])
def test_terminal_publication_still_routes_through_effort_cleanup(state):
    calls=[];callback=lambda *args:None
    node=NS(hand_effort_runtime=NS(finished=False,finalize=lambda *args:calls.append(args)),publish_result=callback)
    method('publish_result')(node,state,'terminal reason')
    assert calls==[(state,'terminal reason',callback)]
