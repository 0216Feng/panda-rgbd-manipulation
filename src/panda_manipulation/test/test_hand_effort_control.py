from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.msg import ControllerState
from rcl_interfaces.srv import GetParameters,SetParametersAtomically
from rclpy.parameter import Parameter,parameter_value_to_python

from panda_manipulation.hand_effort_control import ControllerConfiguration
from panda_manipulation import bounded_hand_effort as effort
from test_hand_effort_observation import records
from test_computation_budget import budget_fixture


class Node:
    def __init__(self):
        self.clock=[10.];self.values=effort.controller_requirements(reserved=False)
        self.calls=[];self.pending=[];self.async_mode=False;self.damage=None;self.computation_budget=None
    def create_client(self,kind,name):return NS(kind=kind,name=name,service_is_ready=lambda:True)
    def count_services(self,name):
        assert name=='/controller_manager/list_controllers'
        return 1
    def call_place_precheck_service(self,client,request,success,failed,**kwargs):
        assert kwargs==dict(timeout_s=1.,remove_pending_on_failure=True)
        self.calls.append((client,deepcopy(request)))
        if self.async_mode:self.pending.append((client,request,success,failed));return
        self.respond(client,request,success,failed)
    def respond(self,client,request,success,failed):
        self.clock[0]+=.01
        if self.damage=='transport':failed('transport failed');return
        if self.damage=='late':self.clock[0]+=1.1
        if client.kind is ListControllers:
            response=ListControllers.Response(controller=[ControllerState(name='panda_hand_controller',state='active',
                type='joint_trajectory_controller/JointTrajectoryController',claimed_interfaces=[j+'/effort' for j in effort.JOINTS])])
            if self.damage=='inactive':response.controller[0].state='inactive'
        elif client.kind is GetParameters:
            response=GetParameters.Response(values=[Parameter(name,value=self.values[name]).get_parameter_value() for name in request.names])
            if self.damage=='shape':response.values=response.values[:-1]
        else:
            response=SetParametersAtomically.Response();response.result.successful=self.damage!='reject'
            if response.result.successful:
                for value in request.parameters:self.values[value.name]=parameter_value_to_python(value.value)
        success(response)


def fixture():
    node=Node();session=ControllerConfiguration(node,clock=lambda:node.clock[0]);done=[];errors=[]
    return node,session,done,errors


def restore(session,done,errors,row=None,**kwargs):
    row=deepcopy(row if row is not None else records(.035)[-1])
    session.restore(row,now_ros_ns=kwargs.get('now_ros_ns',row['observed_ros_ns']),
        now_monotonic_s=kwargs.get('now_monotonic_s',row['observed_monotonic_s']),
        actions_terminal=kwargs.get('actions_terminal',True),done=lambda:done.append('restored'),failed=errors.append)


def test_controller_configuration_and_restore_are_owned_atomic_and_motion_free():
    node,session,done,errors=fixture();before=deepcopy(node.values)
    session.configure(lambda:done.append('configured'),errors.append)
    assert done==['configured'] and not errors and session.state=='READY'
    assert len(node.calls)==4 and session.reservation_applied
    assert node.values==effort.controller_requirements(reserved=True)
    restore(session,done,errors)
    assert done==['configured','restored'] and not errors and session.state=='RESTORED'
    assert node.values==before and session.restoration_applied and len(node.calls)==6
    assert session.report()['motion_goals_sent']==0


@pytest.mark.parametrize('damage',['inactive','shape','reject','transport','late'])
def test_invalid_or_late_controller_evidence_never_releases_configuration(damage):
    node,session,done,errors=fixture();node.damage=damage
    session.configure(lambda:done.append('configured'),errors.append)
    assert not done and errors and session.state=='FAILED'


def test_budget_exhaustion_refuses_even_the_first_configuration_rpc():
    node,session,done,errors=fixture();budget,clock=budget_fixture();node.computation_budget=budget;clock[0]=41.
    session.configure(lambda:done.append('configured'),errors.append)
    assert errors and not done and not node.calls and budget.exhausted


def test_configuration_rpc_wait_is_charged_not_hidden_as_controller_execution():
    node,session,done,errors=fixture();budget,clock=budget_fixture();node.computation_budget=budget
    original=node.respond
    def respond(*args):clock[0]+=.1;original(*args)
    node.respond=respond;session.configure(lambda:done.append('configured'),errors.append)
    assert done and not errors
    assert budget.check()==pytest.approx(39.6) and budget.paused is None


def test_late_atomic_reservation_after_stop_is_recorded_without_continuation():
    node,session,done,errors=fixture();node.async_mode=True
    session.configure(lambda:done.append('configured'),errors.append)
    for _ in range(2):node.respond(*node.pending.pop(0))
    assert node.pending[0][0].kind is SetParametersAtomically
    session.stop('user stopped task');node.respond(*node.pending.pop(0))
    assert session.state=='STOPPED' and session.reservation_applied and not done and not errors
    assert not node.pending and node.values==effort.controller_requirements(reserved=True)
    assert any(e.get('error')=='configuration reply after task stop or invalidation' for e in session.events)


@pytest.mark.parametrize('damage',['held_force','pending','stale','future','nonfinite','moving','inconsistent'])
def test_restoration_cannot_remove_headroom_while_holding_or_without_fresh_zero_evidence(damage):
    node,session,done,errors=fixture();session.configure(lambda:done.append('configured'),errors.append)
    row=deepcopy(records(.024 if damage=='held_force' else .035)[-1]);kwargs={}
    if damage=='pending':kwargs['actions_terminal']=False
    elif damage=='stale':kwargs['now_monotonic_s']=row['observed_monotonic_s']+.6
    elif damage=='future':kwargs['now_ros_ns']=row['stamp_ns']-1
    elif damage=='nonfinite':row['commanded_output_effort_n'][0]=float('nan')
    elif damage=='moving':row['feedback_velocities_m_s'][0]=.003;row['error_velocities_m_s'][0]=-.003
    elif damage=='inconsistent':row['error_positions_m'][0]=.002
    count=len(node.calls);restore(session,done,errors,row,**kwargs)
    assert errors and done==['configured'] and len(node.calls)==count and not session.restoration_applied
    assert node.values==effort.controller_requirements(reserved=True)


def test_duplicate_callback_faults_the_owner_without_duplicate_rpc_or_motion():
    node,session,done,errors=fixture();node.async_mode=True
    session.configure(lambda:done.append('configured'),errors.append)
    request=node.pending.pop(0);node.respond(*request);count=len(node.calls)
    node.respond(*request)
    assert errors and session.state=='FAILED' and len(node.calls)==count and not done
    node.respond(*node.pending.pop(0))
    assert len(node.calls)==count and not node.pending and not session.reservation_applied


def test_controller_configuration_cannot_restart_or_overlap():
    node,session,done,errors=fixture();session.configure(lambda:done.append('configured'),errors.append)
    count=len(node.calls);session.configure(lambda:done.append('again'),errors.append)
    assert done==['configured'] and errors and len(node.calls)==count


def test_terminal_snapshot_inside_restoration_callback_contains_accepted_readback():
    node,session,done,errors=fixture();session.configure(lambda:done.append('configured'),errors.append)
    row=deepcopy(records(.035)[-1]);snapshots=[]
    session.restore(row,now_ros_ns=row['observed_ros_ns'],now_monotonic_s=row['observed_monotonic_s'],
        actions_terminal=True,done=lambda:snapshots.append(session.report()),failed=errors.append)
    assert not errors and snapshots[0]['state']=='RESTORED'
    assert all(event['accepted'] is True for event in snapshots[0]['events'])
