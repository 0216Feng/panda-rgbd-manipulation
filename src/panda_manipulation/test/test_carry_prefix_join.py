from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation import carry_prefix_join as join,private_loaded_reverse as loaded
from panda_manipulation.loaded_transfer_orientation import TIGHT_Y_YAW_PROFILE,constraint
from panda_manipulation.carry_time_law import set_time
from test_carry_prefix_admission import inputs
from test_loaded_transfer_orientation import goal
from test_private_loaded_reverse import fixture as loaded_fixture


def ready(monkeypatch):
    node,state,_,_=loaded_fixture(monkeypatch)
    fixture,anchor,identity=inputs(monkeypatch)
    fixture['input_trajectory']=dict(joint_trajectory=dict(points=[dict(positions=fixture['joint_positions'][:7])]))
    fixture['path_constraints']=message_to_ordereddict(constraint(goal(),TIGHT_Y_YAW_PROFILE))
    node.enable_carry_prefix_join=True
    node.carry_prefix_fixture=fixture
    node.start_scene_admission=identity;node.candidate['candidate_id']='fixed'
    actions=[];continued=[]
    operation=NS(node=node,anchor=anchor,audit=dict(pre_transfer_attachment_check={'passed':True}),
                 start_probe=lambda:continued.append(True),state=state)
    node.private_loaded_execution=operation
    node.handle_successful_trajectory=lambda *args:actions.append(args)
    monkeypatch.setattr(loaded,'verify_anchor',lambda n,a:a)
    return node,operation,fixture,actions,continued


@pytest.mark.parametrize('condition',['matching','join','too_far','finger','attachment'])
def test_join_requires_only_a_small_measured_arm_mismatch(monkeypatch,condition):
    node,operation,fixture,actions,continued=ready(monkeypatch)
    anchor=operation.anchor
    if condition!='matching':anchor['feedback']['positions'][0]+=.0011
    if condition=='too_far':anchor['feedback']['positions'][0]+=.005
    if condition=='finger':anchor['feedback']['positions'][-1]+=.0002
    if condition=='attachment':anchor['source_expected']['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x']+=.004
    join.start(operation,fixture)
    assert bool(actions) is (condition=='join')
    assert bool(continued) is (condition=='matching')
    assert bool(node.failures) is (condition not in ('matching','join'))
    if not actions:return
    assert actions[0][0]==join.STEP
    trajectory=actions[0][2]
    assert list(trajectory.joint_trajectory.points[0].positions)==anchor['feedback']['positions'][:7]
    assert list(trajectory.joint_trajectory.points[-1].positions)==join.target_positions(fixture)
    request=RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER',trajectory=deepcopy(trajectory))
    assert join.retime_request(node,join.STEP,request)==fixture['path_constraints']
    request.trajectory.joint_trajectory.points[-1].positions[0]+=.001
    with pytest.raises(ValueError):join.retime_request(node,join.STEP,request)
    set_time(trajectory.joint_trajectory.points[-1],300_000_000)
    join.validate_retimed(node,trajectory)
    set_time(trajectory.joint_trajectory.points[-1],join.MAX_DURATION_NS+1)
    with pytest.raises(ValueError):join.validate_retimed(node,trajectory)


@pytest.mark.parametrize('fault',['none','stale','moved','owner','failed_action'])
def test_join_requires_fresh_endpoint_and_unchanged_owner(monkeypatch,fault):
    from panda_manipulation import placement_fallback
    node,operation,fixture,_,continued=ready(monkeypatch)
    initial=operation.anchor
    initial.update(place=goal(),pre_place=goal(),source_event_sequence=2)
    operation.audit['prefix_start_join']=dict(initial_anchor=deepcopy(initial),identity=node.start_scene_admission,
                                           candidate_id='fixed')
    post=deepcopy(initial)
    post.update(joint_received_monotonic_s=7.1,
                physical_reference=dict(sample=dict(received_monotonic_s=7. if fault=='stale' else 7.1)))
    if fault=='moved':post['feedback']['positions'][0]+=.0003
    if fault=='owner':post['source_event_sequence']=3
    node.arm_action_operation=NS(record=dict(stage=join.STEP,outcome='FAILED' if fault=='failed_action' else 'SUCCESS',
                                             terminal_monotonic_s=7.))
    def observe(n,field,callback,*,after_monotonic_s):
        assert after_monotonic_s==7.
        operation.audit[field]={'passed':True}
        callback()
    monkeypatch.setattr(loaded,'verify_attachment',observe)
    monkeypatch.setattr(loaded,'execution_anchor',lambda n:post)
    monkeypatch.setattr(placement_fallback,'owned_loaded_state',lambda n:(operation.state,None))
    join.finish(operation,fixture)
    assert bool(continued) is (fault=='none') and bool(node.failures) is (fault!='none')


def test_unnecessary_join_readback_does_not_allow_a_hidden_command(monkeypatch):
    node,operation,fixture,_,_=ready(monkeypatch)
    join.start(operation,fixture)
    task=dict(enable_carry_prefix_join=True,loaded_reverse_execution_audits=[operation.audit])
    assert not join.readback_errors(task,fixture,True)
    task['arm_timing_events']=[dict(step=join.STEP,controller_commanded=True)]
    assert join.readback_errors(task,fixture,True)
