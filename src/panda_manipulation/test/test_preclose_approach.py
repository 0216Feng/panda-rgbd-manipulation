from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetCartesianPath
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Pose

from panda_manipulation.preclose_approach import (
    ARM, FINGERS, POLICY, SPEC, planned_open_state, request_for, checked_response, eligible, readback_errors,
)
from test_payload_prediction import fixture


def setup():
    node, _, response = fixture('READY_WORLD')
    node.gripper_command_policy = 'shared_hand_goals_v1'
    node.payload_contact_policy = 'shared_payload_contacts_v1'
    node.gripper_open_position, node.gripper_closed_position = 0.035, 0.024
    state = RobotState(is_diff=True)
    state.joint_state.name = list(ARM)
    state.joint_state.position = [0.0] * 7
    cart = GetCartesianPath.Request(max_step=0.005, max_velocity_scaling_factor=0.1,
                                    max_acceleration_scaling_factor=0.1)
    cart.header.frame_id = 'panda_link0'
    cart.waypoints = [Pose(), Pose()]
    for pose in cart.waypoints:
        pose.orientation.w = 1.0
    request = request_for(node, state, cart)
    response.solution = deepcopy(request.start_state)
    response.trajectory.joint_trajectory.joint_names = list(ARM)
    response.trajectory.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.0]*7),
                                                  JointTrajectoryPoint(positions=[0.0]*7)]
    return node, request, response


def test_request_binds_future_open_goal_and_private_unmasked_phase():
    node, request, response = setup()
    assert request.mode == EvaluatePayloadPrediction.Request.CARTESIAN
    assert request.source_phase == 'APPROACH_WORLD'
    assert request.phase == 'READY_WORLD'
    assert request.start_state.joint_state.name == list(ARM + FINGERS)
    assert list(request.start_state.joint_state.position[-2:]) == [0.035, 0.035]
    before = deepcopy(node.payload_contact_session.expected)
    value = checked_response(request, response)
    assert value.preclose_end_state == response.solution
    assert value.solution == response.trajectory
    assert node.payload_contact_session.expected == before


def test_old_fingers_are_overridden_only_in_private_state():
    state = RobotState()
    state.joint_state.name = list(ARM + FINGERS)
    state.joint_state.position = [0.0]*7 + [0.04, 0.04]
    before = deepcopy(state)
    predicted = planned_open_state(state, 0.035)
    assert state == before
    assert list(predicted.joint_state.position[-2:]) == [0.035, 0.035]
    assert not predicted.joint_state.velocity and not predicted.joint_state.effort


@pytest.mark.parametrize('damage', ['missing_arm', 'unknown', 'duplicate', 'nan', 'length', 'attachment', 'multidof'])
def test_malformed_seed_is_rejected(damage):
    _, request, _ = setup()
    state = deepcopy(request.start_state)
    if damage == 'missing_arm':
        state.joint_state.name.pop(0); state.joint_state.position.pop(0)
    if damage == 'unknown': state.joint_state.name[0] = 'foreign'
    if damage == 'duplicate': state.joint_state.name[0] = state.joint_state.name[1]
    if damage == 'nan': state.joint_state.position[0] = float('nan')
    if damage == 'length': state.joint_state.position.pop()
    if damage == 'attachment':
        from moveit_msgs.msg import AttachedCollisionObject
        state.attached_collision_objects = [AttachedCollisionObject()]
    if damage == 'multidof': state.multi_dof_joint_state.joint_names = ['foreign']
    with pytest.raises(ValueError): planned_open_state(state, 0.035)


@pytest.mark.parametrize('opening', [0.04, 0.034, float('nan'), float('inf'), True])
def test_opening_cannot_change_declared_contract(opening):
    _, request, _ = setup()
    with pytest.raises(ValueError): planned_open_state(request.start_state, opening)


@pytest.mark.parametrize('damage', ['partial', 'nearly_complete', 'nan', 'valid', 'code', 'finger',
                                  'joints', 'path', 'path_endpoint', 'phase', 'seed'])
def test_partial_or_false_endpoint_cannot_be_admitted(damage):
    _, request, response = setup()
    if damage == 'partial': response.fraction = 0.99
    if damage == 'nearly_complete': response.fraction = 0.9999999999999999
    if damage == 'nan': response.fraction = float('nan')
    if damage == 'valid': response.valid = False
    if damage == 'code': response.error_code.val = -10
    if damage == 'finger': response.solution.joint_state.position[-1] = 0.04
    if damage == 'joints': response.solution.joint_state.name[0] = 'other'
    if damage == 'path': response.trajectory.joint_trajectory.points = []
    if damage == 'path_endpoint': response.trajectory.joint_trajectory.points[-1].positions[0] = 0.01
    if damage == 'phase': request.phase = 'APPROACH_WORLD'
    if damage == 'seed': request.start_state.joint_state.position[-1] = 0.04
    with pytest.raises(ValueError): checked_response(request, response)


def record():
    from rosidl_runtime_py.convert import message_to_ordereddict
    node, request, response = setup()
    endpoint = response.solution.joint_state
    path = response.trajectory.joint_trajectory
    check = dict(SPEC, success=True, executed=False, fraction=1.0, private_prediction_sequence=1,
                 endpoint_joint_names=list(endpoint.name), endpoint_joint_positions=list(endpoint.position),
                 trajectory_end_names=list(path.joint_names), trajectory_end_positions=list(path.points[-1].positions))
    row = dict(candidate_id='candidate', preclose_approach_valid=True, preclose_approach_check=check)
    event = dict(sequence=1, mode=1, phase='READY_WORLD', executed=False, fraction=1.0,
                 request=message_to_ordereddict(request), errors=[], source_validation_errors=[],
                 source_acquisition_report=dict(valid=True))
    result = dict(preclose_approach_policy=POLICY, gripper_command_policy='shared_hand_goals_v1',
                  gripper_open_position=0.035, gripper_closed_position=0.024,
                  final_state='SUCCESS', selected_grasp_candidate_id='candidate',
                  selected_grasp_candidate_metrics=dict(preclose_approach_valid=True),
                  grasp_candidate_prevalidation_results=[row], private_prediction_events=[event])
    return node, result


def test_successful_readback_is_bound_to_request_and_endpoint():
    node, result = record()
    row = result['grasp_candidate_prevalidation_results'][0]
    assert eligible(node, row)
    assert readback_errors(result) == []


@pytest.mark.parametrize('damage', ['missing', 'label', 'contract', 'fraction', 'event', 'fingers',
                                  'endpoint', 'path', 'selection', 'metrics', 'mode', 'sequence'])
def test_readback_rejects_promoted_or_unbound_evidence(damage):
    _, result = record()
    row = result['grasp_candidate_prevalidation_results'][0]
    check = row['preclose_approach_check']
    event = result['private_prediction_events'][0]
    if damage == 'missing': row.pop('preclose_approach_check')
    if damage == 'label': row['preclose_approach_valid'] = False
    if damage == 'contract': check['global_scene_modified'] = True
    if damage == 'fraction': check['fraction'] = 0.999
    if damage == 'event': event['errors'] = ['rejected']
    if damage == 'fingers': event['request']['start_state']['joint_state']['position'][-1] = 0.04
    if damage == 'endpoint': check['endpoint_joint_positions'][-1] = 0.04
    if damage == 'path': check['trajectory_end_positions'][0] = 0.001
    if damage == 'selection': result['selected_grasp_candidate_id'] = 'other'
    if damage == 'metrics': result['selected_grasp_candidate_metrics'] = {}
    if damage == 'mode': event['mode'] = 0
    if damage == 'sequence': check['private_prediction_sequence'] = 2
    assert readback_errors(result)


@pytest.mark.parametrize('status', [False, None])
def test_rejected_admission_is_not_eligible_for_fallback(status):
    node, result = record()
    row = result['grasp_candidate_prevalidation_results'][0]
    row['preclose_approach_valid'] = status
    assert not eligible(node, row)


@pytest.mark.parametrize('fraction', [1.0, 0.99])
def test_actual_pipeline_dispatch_uses_private_open_admission(monkeypatch, fraction):
    from test_placement_precheck import method
    from panda_manipulation import payload_prediction
    node, request, response = setup()
    response.fraction = fraction
    candidate = dict(candidate_id='candidate', pre_grasp_pose=Pose(), grasp_pose=Pose())
    provisional, completed, received = {}, [], []
    cart = GetCartesianPath.Request(max_step=0.005, max_velocity_scaling_factor=0.1,
                                    max_acceleration_scaling_factor=0.1)
    cart.header.frame_id = 'panda_link0'
    node.grasp_candidate_cartesian_prevalidation_index = 0
    node.grasp_candidate_cartesian_prevalidation = [(0, candidate, provisional, request.start_state)]
    node.cartesian_retry_max_step = 0.005
    node.make_cartesian_request = lambda *args, **kwargs: cart
    node.to_pose = lambda pose: pose
    node.complete_grasp_cartesian_candidate = completed.append
    node.on_grasp_prevalidation_cartesian_result = lambda future, *args: received.append(future.result())
    node.call_place_precheck_service = lambda *args: pytest.fail('legacy service bypassed private admission')

    def private(actual_node, query, report, success, failure):
        assert actual_node is node and query.phase == 'READY_WORLD'
        assert list(query.start_state.joint_state.position[-2:]) == [0.035, 0.035]
        assert len(query.waypoints) == 2
        report['private_prediction_sequence'] = 1
        success(response)
    monkeypatch.setattr(payload_prediction, 'call_prediction', private)
    method('prevalidate_next_grasp_cartesian_candidate')(node)
    if fraction == 1.0:
        assert not completed and len(received) == 1
        assert received[0].preclose_end_state == response.solution
        assert provisional['preclose_approach_valid'] is True
    else:
        assert not received and completed == [provisional]
        assert provisional['preclose_approach_valid'] is False
        assert 'planned-open preclose' in provisional['reason']


def test_actual_selector_cannot_use_scored_candidate_without_admission():
    from test_placement_precheck import method
    node, _ = record()
    failures = []
    node.get_parameter = lambda _: NS(value=False)
    node.grasp_candidate_min_obstacle_clearance_m = 0.0
    node.grasp_candidate_prevalidation_results = [dict(score=100, candidate={}, feasible=True,
                                                       joint_limit_margin=0.5)]
    node.finish_failed = failures.append
    method('select_prevalidated_grasp_candidate')(node)
    assert len(failures) == 1 and 'no eligible reachable candidate' in failures[0]
