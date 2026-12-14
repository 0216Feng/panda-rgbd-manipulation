from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation.preclose_approach import (
    RECOVERY_POLICY, SPEC, recovery_request_for, recovery_readback_errors,
)
from test_preclose_approach import setup, record
from test_placement_precheck import method


def recovery_setup():
    node, request, response = setup()
    candidate = dict(candidate_id='candidate', grasp_pose=dict(frame_id='panda_link0',
        position=dict(x=0., y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.)))
    node.candidate = candidate
    node.payload_contact_session.events = [dict(sequence=1, recovery={},
        expected=deepcopy(node.payload_contact_session.expected))]
    node.payload_recovery_attempts = [dict(attempt=1, state='REPROBING', scene_event_sequence=1,
        candidate_after=deepcopy(candidate), retreat_step_index=0)]
    node.measured_robot_state = lambda: deepcopy(request.start_state)
    from sensor_msgs.msg import JointState
    import time
    node.latest_joint_state = JointState(name=list(request.start_state.joint_state.name),
        position=list(request.start_state.joint_state.position), velocity=[0.0]*9)
    node.latest_joint_state.header.stamp.sec = 10
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10000000000))
    node.latest_joint_state_received_monotonic_s = time.monotonic()
    node.recovery_preclose_approach_checks = []
    node.active = True
    from moveit_msgs.srv import GetCartesianPath
    cart = GetCartesianPath.Request(max_step=0.005, max_velocity_scaling_factor=0.1,
                                   max_acceleration_scaling_factor=0.1)
    cart.header = deepcopy(request.header)
    cart.waypoints = request.waypoints[:1]
    return node, cart, response


def test_refreshed_recovery_request_has_measured_open_seed_and_rollback_payload():
    node, cart, _ = recovery_setup()
    before = deepcopy(node.payload_contact_session.expected)
    query, feedback = recovery_request_for(node, cart)
    assert query.phase == 'READY_WORLD' and query.source_phase == 'APPROACH_WORLD'
    assert list(query.start_state.joint_state.position[-2:]) == [0.035, 0.035]
    assert query.payload.pose.position.x == before['world']['collision_objects'][0]['pose']['position']['x']
    assert len(query.waypoints) == 1
    assert feedback['stamp_ns'] == 10000000000
    assert node.payload_contact_session.expected == before


@pytest.mark.parametrize('damage', ['state', 'candidate', 'owner', 'rollback', 'phase', 'joints', 'waypoints',
                                  'stale_header', 'stale_receipt', 'moving', 'closed'])
def test_recovery_request_rejects_stale_or_unmeasured_inputs(damage):
    node, cart, _ = recovery_setup()
    if damage == 'state': node.payload_recovery_attempts[0]['state'] = 'RETREATING'
    if damage == 'candidate': node.candidate['grasp_pose']['position']['x'] = 0.1
    if damage == 'owner': node.payload_recovery_attempts[0]['scene_event_sequence'] = 2
    if damage == 'rollback': node.payload_contact_session.events[0].pop('recovery')
    if damage == 'phase': node.payload_contact_session.phase = 'ATTACHED_LIFT'
    if damage == 'joints': node.latest_joint_state.name[0] = 'missing'
    if damage == 'stale_header': node.latest_joint_state.header.stamp.sec = 9
    if damage == 'stale_receipt': node.latest_joint_state_received_monotonic_s -= 1.0
    if damage == 'moving': node.latest_joint_state.velocity[0] = 0.03
    if damage == 'closed': node.latest_joint_state.position[-1] = 0.024
    if damage == 'waypoints': cart.waypoints = []
    with pytest.raises(ValueError): recovery_request_for(node, cart)


@pytest.mark.parametrize('fraction', [1.0, 0.99, 0.0])
def test_real_dispatch_never_executes_partial_unmasked_recovery(monkeypatch, fraction):
    from panda_manipulation import payload_prediction
    # Parsing the pipeline is fixture setup. Start the feedback clock afterwards.
    dispatch = method('dispatch_cartesian_request')
    node, cart, response = recovery_setup()
    response.fraction = fraction
    received, failures, steps = [], [], []
    node.on_cartesian_result = lambda future, *args: received.append(future.result())
    node.finish_failed = failures.append
    node.record_step = lambda *args: steps.append(args)
    node.cartesian_client = NS(call_async=lambda _: pytest.fail('global masked path bypass'))

    def private(actual_node, query, check, success, failure):
        assert actual_node is node and query.phase == 'READY_WORLD'
        check['private_prediction_sequence'] = 1
        success(response)
    monkeypatch.setattr(payload_prediction, 'call_prediction', private)
    dispatch(node, cart, 'cartesian_grasp_recovery_reapproach', 'grasp_pose', lambda: None)
    check = node.recovery_preclose_approach_checks[0]
    # Partial trajectories must be refused for their content, not stale fixture data.
    assert check.get('private_prediction_sequence') == 1, failures
    if fraction == 1.0:
        assert len(received) == 1 and not failures, failures
        assert received[0].start_state.joint_state.position[-1] == 0.035
        assert node.payload_recovery_attempts[0]['preclose_check_index'] == 0
        assert check['success'] is True
    else:
        assert not received and len(failures) == 1 and steps[0][1] is False
        assert 'preclose_check_index' not in node.payload_recovery_attempts[0]
        assert check['success'] is False


def recovery_record():
    node, cart, response = recovery_setup()
    query, feedback = recovery_request_for(node, cart)
    _, result = record()
    check = deepcopy(result['grasp_candidate_prevalidation_results'][0]['preclose_approach_check'])
    check.update(attempt=1, candidate_id='candidate', scene_event_sequence=1, motion_step_index=1,
                 measured_feedback=feedback)
    event = result['private_prediction_events'][0]
    event.update(source_scene_event_sequence=1, source_phase='APPROACH_WORLD', request=message_to_ordereddict(query))
    # Frozen JSON serialization represents uint8 CollisionObject.operation as an integer.
    if isinstance(event['request']['payload']['operation'], str):
        event['request']['payload']['operation'] = ord(event['request']['payload']['operation'])
    attempt = node.payload_recovery_attempts[0]
    attempt.update(state='RECOVERED', preclose_check_index=0, reapproach_step_index=1)
    result.update(payload_recovery_policy='shared_failed_lift_recovery_v1',
        recovery_preclose_approach_policy=RECOVERY_POLICY, recovery_preclose_approach_checks=[check],
        payload_recovery_attempts=[attempt], payload_contact_events=node.payload_contact_session.events,
        steps=[dict(step='cartesian_grasp_recovery_retreat', success=True),
               dict(step='cartesian_grasp_recovery_reapproach', success=True, reason='fraction=1.000, executed')])
    # Match the fully serialized verified payload, not a hand-built minimal fixture.
    result['payload_contact_events'][0]['expected']['world']['collision_objects'] = [deepcopy(event['request']['payload'])]
    return result


def test_recovery_readback_binds_refreshed_world_candidate_and_controller_step():
    assert recovery_readback_errors(recovery_record()) == []


@pytest.mark.parametrize('damage', ['policy', 'missing', 'fraction', 'finger', 'payload', 'waypoint',
                                  'source', 'candidate', 'index', 'motion', 'not_executed', 'stale_motion',
                                  'stale_feedback', 'feedback_arm', 'feedback_stamp', 'moving_feedback'])
def test_recovery_readback_cannot_promote_stale_or_partial_checks(damage):
    result = recovery_record()
    check = result['recovery_preclose_approach_checks'][0]
    event = result['private_prediction_events'][0]
    if damage == 'policy': result.pop('recovery_preclose_approach_policy')
    if damage == 'missing': result['recovery_preclose_approach_checks'] = []
    if damage == 'fraction': check['fraction'] = 0.99
    if damage == 'finger': event['request']['start_state']['joint_state']['position'][-1] = 0.04
    if damage == 'payload': event['request']['payload']['pose']['position']['x'] += 0.001
    if damage == 'waypoint': event['request']['waypoints'][0]['position']['x'] += 0.001
    if damage == 'source': event['source_scene_event_sequence'] = 2
    if damage == 'candidate': check['candidate_id'] = 'old'
    if damage == 'index': result['payload_recovery_attempts'][0]['preclose_check_index'] = -1
    if damage == 'motion': check['motion_step_index'] = 0
    if damage == 'not_executed': result['steps'][1]['reason'] = 'fraction=1.000, visualized'
    if damage == 'stale_motion': check.pop('motion_step_index')
    if damage == 'stale_feedback': check['measured_feedback']['receipt_age_s'] = 0.16
    if damage == 'feedback_arm': check['measured_feedback']['positions'][0] = 0.001
    if damage == 'feedback_stamp': check['measured_feedback']['stamp_ns'] += 1
    if damage == 'moving_feedback': check['measured_feedback']['velocities'][0] = 0.03
    assert recovery_readback_errors(result)


def test_normal_probe_cannot_manufacture_recovery_checks():
    result = recovery_record()
    result['payload_recovery_attempts'] = []
    assert recovery_readback_errors(result)
    result['recovery_preclose_approach_checks'] = []
    assert recovery_readback_errors(result) == []


def test_timing_replan_dispatch_preserves_private_recovery_gate():
    calls = []
    node = NS(cartesian_timing_retry_counts={}, cartesian_timing_retry_max_steps=[0.005],
              candidate={'grasp_pose': {}}, record_step=lambda *args: None,
              get_logger=lambda: NS(warn=lambda _: None), make_cartesian_request=lambda *args, **kwargs: 'request',
              dispatch_cartesian_request=lambda *args: calls.append(args))
    assert method('retry_cartesian_after_timing_error')(node, 'cartesian_grasp_recovery_reapproach',
                                                       'grasp_pose', 'callback', 'bad time')
    assert calls == [('request', 'cartesian_grasp_recovery_reapproach', 'grasp_pose', 'callback')]


def test_after_grasp_refuses_close_without_current_recovery_admission():
    node, _, _ = recovery_setup()
    failures = []
    node.steps = [dict(step='cartesian_grasp_recovery_reapproach', success=True)]
    node.finish_failed = failures.append
    method('after_grasp')(node)
    assert len(failures) == 1 and failures[0].startswith('planned-open recovery:')
