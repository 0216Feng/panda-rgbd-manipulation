from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.carry_prefix_lift_branch import (
    ENDPOINT, FIELD, JOINTS, POLICY, REJECTION, ARM, endpoint, fixture_for, proof, readback_errors,
)
from panda_manipulation.open_reverse_branch import forward_geometric_rejection


def case(offset):
    start = [1.3, 1.6, -1.7, -2.1, 1.5, 1.46, -.021]
    positions = start.copy()
    positions[0] += offset
    fixture = dict(candidate_id='fixture', joint_positions=start + [.025] * 2,
        input_trajectory=dict(joint_trajectory=dict(points=[dict(positions=start)])))
    pose = dict(position=dict(x=.5, y=0., z=.2), orientation=dict(x=1., y=0., z=0., w=0.))
    candidate = dict(candidate_id='fixture', lift_pose=dict(frame_id='world', **pose))
    event = dict(sequence=2, mode=1, phase='ATTACHED_LIFT', source_phase='APPROACH_WORLD',
        executed=False, fraction=1., errors=[], source_validation_errors=[], source_acquisition_report=dict(valid=True),
        request=dict(mode=1, phase='ATTACHED_LIFT', source_phase='APPROACH_WORLD',
                     header=dict(frame_id='world'), waypoints=[pose]), **{ENDPOINT: positions})
    lift = dict(stage='lift', executed=False, nominal_payload_attached=True,
        moveit_error_code=1, fraction=1., required_fraction=1., private_prediction_sequence=2)
    events = [dict(sequence=1), event]
    lift[FIELD] = proof(fixture, candidate, lift, events)
    lift['success'] = lift[FIELD]['passed']
    if not lift['success']:
        lift['reason'] = REJECTION
    forward = dict(candidate=candidate, loaded_path_checks=[lift],
                   preclose_approach_check=dict(private_prediction_sequence=1))
    task = dict(carry_prefix_lift_branch_policy=POLICY, private_prediction_events=events,
        open_reverse_branch_audits=[dict(candidate=candidate, success=lift['success'], selected_seed_index=0,
                                        attempts=[dict(seed_index=0, forward=forward)])],
        loaded_reverse_execution_audits=[], gripper_command_history=[], selected_grasp_candidate_id='fixture')
    return fixture, forward, task


@pytest.mark.parametrize('offset, passes', [(3.196, False), (.000081, True), (.0049, True), (.0051, False)])
def test_checked_lift_branch_is_recomputed_without_affecting_live_admission(offset, passes):
    fixture, forward, task = case(offset)
    node = NS(carry_prefix_fixture=fixture, private_prediction_events=task['private_prediction_events'])
    assert forward['loaded_path_checks'][0][FIELD]['passed'] is passes
    assert forward_geometric_rejection(node, forward) is not passes
    assert readback_errors(task, fixture) == []


@pytest.mark.parametrize('tamper', ['endpoint', 'witness', 'phase', 'candidate', 'missing', 'close'])
def test_does_not_retry_or_promote_fabricated_branch_evidence(tamper):
    fixture, forward, task = case(3.196)
    event = task['private_prediction_events'][1]
    lift, = forward['loaded_path_checks']
    if tamper == 'endpoint':
        event[ENDPOINT][0] = 1.3
    elif tamper == 'witness':
        lift[FIELD]['joint_arc_rad'] = .001
    elif tamper == 'phase':
        event['source_phase'] = 'ATTACHED_TRANSFER'
    elif tamper == 'candidate':
        forward['candidate'] = deepcopy(forward['candidate'])
        task['open_reverse_branch_audits'][0]['candidate']['candidate_id'] = 'different'
        forward['candidate']['candidate_id'] = 'different'
    elif tamper == 'missing':
        del lift[FIELD]
    else:
        task['gripper_command_history'].append(dict(stage='gripper_closed'))
    assert readback_errors(task, fixture)
    if tamper != 'close':
        node = NS(carry_prefix_fixture=fixture, private_prediction_events=task['private_prediction_events'])
        assert not forward_geometric_rejection(node, forward)


def test_solution_and_path_must_agree_in_canonical_arm_order():
    positions = [float(i) for i in range(9)]
    response = NS(solution=NS(joint_state=NS(name=JOINTS[::-1], position=positions[::-1])),
        trajectory=NS(joint_trajectory=NS(joint_names=ARM,
                     points=[NS(positions=[0.] * 7), NS(positions=positions[:7])])))
    assert endpoint(response) == positions[:7]
    response.trajectory.joint_trajectory.points[-1].positions[0] = .01
    with pytest.raises(ValueError, match='differs from its returned trajectory'):
        endpoint(response)


def test_frozen_grasp_screen_does_not_touch_alternate_candidate_checks():
    fixture, forward, _ = case(.00008)
    node = NS(carry_prefix_fixture=fixture)
    candidate = forward['candidate']
    assert fixture_for(node, candidate, 'lift') is fixture
    assert fixture_for(node, candidate, 'transfer') is None
    assert fixture_for(node, dict(candidate, candidate_id='another_yaw'), 'lift') is None
    assert fixture_for(NS(), {}, 'lift') is None


@pytest.mark.parametrize('compatible',[True,False])
def test_hint_nominal_lift_separates_repeated_wrist_branches(compatible):
    from panda_manipulation import loaded_transfer_hint as hint
    from panda_manipulation.carry_prefix_lift_branch import HINT_POLICY,HINT_REJECTION
    frozen,forward,task=case(.0012)
    fixture=dict(policy=hint.POLICY,candidate_id='fixture',joint_positions=[frozen['joint_positions'][:7]],
                 **{key:'a'*64 for key in hint.IDENTITY})
    scene={key:fixture[key] for key in hint.IDENTITY}
    node=NS(enable_geometric_hint_lift_screen=True,transfer_geometric_hint=fixture,
            private_prediction_events=task['private_prediction_events'],start_scene_admission=scene)
    task['carry_prefix_lift_branch_policy']=HINT_POLICY;task['start_scene_admission']=scene
    lift,=forward['loaded_path_checks'];audit,=task['open_reverse_branch_audits']
    if not compatible:
        node.private_prediction_events[-1][ENDPOINT]=[-1.841,-1.542,1.474,-2.101,1.497,1.502,-.02]
        lift['reason']=HINT_REJECTION
    lift[FIELD]=proof(fixture,forward['candidate'],lift,node.private_prediction_events)
    lift['success']=audit['success']=compatible
    assert lift[FIELD]['passed'] is compatible and lift[FIELD]['policy']==HINT_POLICY
    assert fixture_for(node,forward['candidate'],'lift') is fixture
    assert forward_geometric_rejection(node,forward) is not compatible
    assert not readback_errors(task,fixture)
    node.enable_geometric_hint_lift_screen=False
    assert fixture_for(node,forward['candidate'],'lift') is None


def test_hint_branch_rejection_does_not_authorize_retry_in_a_different_scene():
    from panda_manipulation import loaded_transfer_hint as hint
    from panda_manipulation.carry_prefix_lift_branch import HINT_REJECTION
    old,forward,task=case(3.196)
    fixture=dict(policy=hint.POLICY,candidate_id='fixture',joint_positions=[old['joint_positions'][:7]],
                 **{key:'a'*64 for key in hint.IDENTITY})
    lift,=forward['loaded_path_checks'];lift[FIELD]=proof(fixture,forward['candidate'],lift,task['private_prediction_events'])
    lift['reason']=HINT_REJECTION
    node=NS(enable_geometric_hint_lift_screen=True,transfer_geometric_hint=fixture,
            private_prediction_events=task['private_prediction_events'],start_scene_admission={})
    assert not forward_geometric_rejection(node,forward)
