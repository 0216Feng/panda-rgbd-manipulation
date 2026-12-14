from copy import deepcopy
from math import sqrt
from types import SimpleNamespace as NS

import pytest
from shape_msgs.msg import SolidPrimitive

from panda_manipulation.geometry import quaternion_from_euler
from panda_manipulation.loaded_start_alignment import (
    MAX_ROTATION_RAD, POLICY, alignment_constraints, orientation_components,
)
from panda_manipulation import loaded_start_alignment as alignment, private_loaded_reverse as loaded, payload_prediction
from panda_manipulation.loaded_transfer_orientation import TIGHT_Y_YAW_PROFILE


def pose(angle=0.):
    return dict(frame_id='panda_link0',position=dict(x=.5,y=.1,z=.25),
                orientation=quaternion_from_euler(0.,angle,0.).as_dict())


def test_fixed_position_and_rotation_envelope():
    start,target=pose(),pose(.05)
    before=deepcopy((start,target))
    assert orientation_components(start,target)==pytest.approx((0.,.05,0.))
    request=alignment_constraints(start,target)
    position,=request.position_constraints
    orientation,=request.orientation_constraints
    primitive,=position.constraint_region.primitives
    center,=position.constraint_region.primitive_poses
    assert request.name==POLICY and (start,target)==before
    assert position.header.frame_id==orientation.header.frame_id=='panda_link0'
    assert position.link_name==orientation.link_name=='panda_hand'
    assert primitive.type==SolidPrimitive.SPHERE and list(primitive.dimensions)==[.001]
    assert [center.position.x,center.position.y,center.position.z]==[.5,.1,.25]
    assert orientation.parameterization==orientation.ROTATION_VECTOR
    tolerances=[getattr(orientation,'absolute_'+axis+'_axis_tolerance') for axis in 'xyz']
    assert tolerances==pytest.approx([.008,.058,.008])
    assert sqrt(sum(value*value for value in tolerances))<MAX_ROTATION_RAD


def test_quaternion_sign_is_invariant():
    start,target=pose(.015),pose(.06)
    baseline=alignment_constraints(start,target)
    target['orientation']={key:-value for key,value in target['orientation'].items()}
    assert alignment_constraints(start,target)==baseline


@pytest.mark.parametrize('fault',['translation','large_rotation','frame','nonfinite','zero_quaternion'])
def test_reject_unbound_geometry(fault):
    start,target=pose(),pose(.05)
    if fault=='translation':target['position']['x']+=.002
    elif fault=='large_rotation':target=pose(.081)
    elif fault=='frame':target['frame_id']='world'
    elif fault=='nonfinite':start['position']['z']=float('nan')
    else:target['orientation']={axis:0. for axis in 'xyzw'}
    with pytest.raises(ValueError):alignment_constraints(start,target)


@pytest.mark.parametrize('angle,expect_plan',[(.02,False),(.05,True),(.09,False)])
def test_runtime_only_plans_needed_bounded_alignment(monkeypatch,angle,expect_plan):
    from test_private_loaded_reverse import fixture
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    node,state,response,_=fixture(monkeypatch)
    node.loaded_start_alignment_policy=alignment.EXECUTION_POLICY
    node.loaded_transfer_tilt_profile=TIGHT_Y_YAW_PROFILE
    before=pose(angle)
    anchor=dict(pre_place=pose())
    proof=dict(passed=True,observation=dict(hand_pose=before,feedback=dict(joint_names=list(state.joint_state.name),
        positions=list(state.joint_state.position))))
    continued=[];calls=[];actions=[]
    operation=NS(node=node,state=state,anchor=anchor,audit=dict(pre_transfer_attachment_check=proof),
                 start_probe=lambda:continued.append(True))
    node.private_loaded_execution=operation
    node.handle_successful_trajectory=lambda *args:actions.append(args)
    monkeypatch.setattr(loaded,'verify_anchor',lambda n,a:a)
    monkeypatch.setattr(payload_prediction,'call_prediction',lambda *args:calls.append(args))
    alignment.start(operation)
    assert bool(calls) is expect_plan and not actions
    assert bool(continued) is (angle==.02)
    assert bool(node.failures) is (angle==.09)
    if not expect_plan:return
    query=calls[0][1];assert query.mode==1 and query.source_phase==query.phase=='ATTACHED_TRANSFER'
    assert query.waypoints==[node.to_pose(pose())]
    values=list(state.joint_state.position)
    response.valid=True;response.fraction=1.
    response.solution=deepcopy(state);response.solution.joint_state.position[0]+=.02
    response.trajectory.joint_trajectory.joint_names=loaded.ARM
    response.trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=values[:7]),
        JointTrajectoryPoint(positions=list(response.solution.joint_state.position[:7]))]
    calls[0][3](response)
    assert len(actions)==1 and actions[0][0]==alignment.STEP and not continued
    req=RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER',trajectory=deepcopy(response.trajectory))
    assert alignment.retime_request(node,alignment.STEP,req)['name']==POLICY
    alignment.validate_retimed(node,response.trajectory)
    req.trajectory.joint_trajectory.points[-1].positions[0]+=.001
    with pytest.raises(ValueError):alignment.retime_request(node,alignment.STEP,req)
    with pytest.raises(ValueError):alignment.validate_retimed(node,req.trajectory)


@pytest.mark.parametrize('fault',['none','end_pose','owner','joint','failed_action'])
def test_remeasurement_reanchors_only_after_successful_owned_motion(monkeypatch,fault):
    from test_private_loaded_reverse import fixture
    from panda_manipulation import placement_fallback
    node,state,_,_=fixture(monkeypatch)
    node.loaded_transfer_tilt_profile=TIGHT_Y_YAW_PROFILE
    old=dict(pre_place=pose(),place=pose(),source_expected=deepcopy(node.payload_contact_session.expected),
             source_event_sequence=2)
    new=deepcopy(old)
    if fault=='owner':new['source_event_sequence']=3
    observation=dict(hand_pose=pose(.02 if fault=='end_pose' else 0.),
        feedback=dict(joint_names=list(state.joint_state.name),positions=list(state.joint_state.position)))
    if fault=='joint':observation['feedback']['positions'][0]+=.01
    proof=dict(observation=observation,passed=True)
    operation=NS(node=node,anchor=old,state=None,audit=dict(start_alignment=dict(target=pose())))
    steps=[];operation.start_probe=lambda:steps.append('probe')
    node.arm_action_operation=NS(record=dict(stage=alignment.STEP,
        outcome='FAILED' if fault=='failed_action' else 'SUCCESS',terminal_monotonic_s=7.))
    def observed(n,field,callback,*,after_monotonic_s):
        assert after_monotonic_s==7.
        operation.audit[field]=proof;callback()
    monkeypatch.setattr(loaded,'verify_attachment',observed)
    monkeypatch.setattr(loaded,'execution_anchor',lambda n:new)
    monkeypatch.setattr(placement_fallback,'owned_loaded_state',lambda n:(state,None))
    alignment.finish(operation)
    assert bool(steps) is (fault=='none') and bool(node.failures) is (fault!='none')
    if fault=='none':
        assert operation.anchor==new and operation.state==state
        assert operation.audit['pre_transfer_attachment_check']==proof
