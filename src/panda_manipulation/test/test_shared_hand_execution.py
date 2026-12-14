"""Physical waveform parity and strict results are independent of task success."""
from copy import deepcopy
import json
import ast
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.shared_hand_execution import (
    POLICY, SPEC, ARM_JOINTS, JOINTS, command, measured_feedback, audit_samples, readback_errors,
    validate_feedback_clock,
)
from panda_manipulation.hand_stop_feedback import PROBE_SPEC, probe_motion_feedback
from panda_manipulation.shared_hand_execution import FeedbackAdmissionError, feedback_input_errors
from test_home_feedback import HOME


@pytest.mark.parametrize('now,receipt,expected', [
    (9.999, .001, 'header_ahead_of_ros_clock'),
    (10.501, .001, 'stale_header'),
    (10.001, .501, 'invalid_receipt_age'),
])
def test_clock_refusal_retains_raw_values_and_recomputes_without_relaxing(now, receipt, expected):
    with pytest.raises(FeedbackAdmissionError) as caught:
        measured_feedback(feedback(), now, receipt)
    evidence = caught.value.evidence
    assert evidence['ros_now_s'] == now and evidence['receipt_age_s'] == receipt
    assert evidence['position_count'] == evidence['velocity_count'] == 9
    assert evidence['errors'] == feedback_input_errors(evidence) == [expected]
from test_virtual_gripper_state import method


def feedback(start=None):
    return NS(name=ARM_JOINTS + JOINTS, position=HOME + (start or [.035, .034]),
              velocity=[0.] * 9, header=NS(stamp=NS(sec=10, nanosec=0)))


def test_cpp_declared_spec_matches_python_without_numeric_or_boolean_substitution():
    path = Path(__file__).resolve().parents[2] / 'panda_manipulation_cpp/include/panda_manipulation_cpp/mtc_execution_contract.hpp'
    text = path.read_text()
    start = text.index('return R"(') + len('return R"(')
    declared = json.loads(text[start:text.index(')";', start)])
    assert declared == SPEC


def test_two_point_goal_preserves_measured_asymmetric_start_and_no_effort_override():
    goal = command([.035, .034], .024)
    assert goal['points'][0]['positions'] == [.035, .034]
    assert [p['time_from_start_s'] for p in goal['points']] == [.1, 2.1]
    assert goal['goal_time_tolerance_s'] == 4.
    assert all(p['velocities'] == p['accelerations'] == p['effort'] == [] for p in goal['points'])
    assert goal['goal_tolerance'][0]['position'] == .004
    assert goal['goal_tolerance'][0]['velocity'] == .02


@pytest.mark.parametrize('start,target', [
    ([], .024), ([.035], .024), ([.041, .035], .024), ([-.001, .035], .024),
    ([float('nan'), .035], .024), ([True, .035], .024), ([.035, .035], .022),
    ([.035, .035], False), ([.035, .035], float('inf')),
])
def test_undeclared_or_unsafe_goals_fail(start, target):
    with pytest.raises(ValueError):
        command(start, target)


@pytest.mark.parametrize('kind', ['missing', 'duplicate', 'position', 'velocity', 'moving', 'old', 'future', 'receipt'])
def test_measured_snapshot_requires_finite_complete_stationary_fresh_input(kind):
    message = feedback()
    now, receipt = 10.1, .1
    if kind == 'missing':
        message.name[0] = 'unknown'
    elif kind == 'duplicate':
        message.name[0] = message.name[1]
    elif kind in ('position', 'velocity'):
        getattr(message, kind)[0] = float('nan')
    elif kind == 'moving':
        message.velocity[-1] = .003
    elif kind == 'old':
        now = 11.
    elif kind == 'future':
        now = 9.
    else:
        receipt = .6
    with pytest.raises(ValueError):
        measured_feedback(message, now, receipt)


def test_dense_audit_holds_arm_state_and_interpolates_each_finger_independently():
    measured = measured_feedback(feedback(), 10.1, .1)
    samples = audit_samples(measured['positions'], .024)
    assert samples[0] == measured['positions']
    assert samples[-1][-2:] == [.024, .024]
    assert all(s[:7] == HOME for s in samples)
    assert all(max(abs(a - b) for a, b in zip(left, right)) <= .001 + 1e-12
               for left, right in zip(samples, samples[1:]))


@pytest.mark.parametrize('joint', range(9))
@pytest.mark.parametrize('field,value', [
    ('position', float('nan')), ('position', float('inf')),
    ('velocity', float('nan')), ('velocity', float('-inf')),
    ('position', True), ('velocity', False), ('velocity', 'invalid'),
])
def test_rejected_feedback_names_joint_value_and_finiteness(joint, field, value):
    message = feedback()
    getattr(message, field)[joint] = value
    with pytest.raises(ValueError) as error:
        measured_feedback(message, 10.1, .1)
    text = str(error.value)
    assert 'shared hand feedback is nonfinite or moving:' in text
    assert f'joint={message.name[joint]},' in text
    assert f'{field}={value!r},' in text
    assert f'{field}_finite=False' in text
    assert 'stamp_ns=10000000000' in text


@pytest.mark.parametrize('joint', range(9))
@pytest.mark.parametrize('sign', [-1, 1])
def test_feedback_speed_boundary_unchanged_and_violation_diagnosed(joint, sign):
    message = feedback()
    limit = .02 if joint < 7 else .002
    message.velocity[joint] = sign * limit
    assert measured_feedback(message, 10.1, .1)['velocities'][joint] == sign * limit
    message.velocity[joint] = sign * (limit + 1e-12)
    with pytest.raises(ValueError) as error:
        measured_feedback(message, 10.1, .1)
    assert f'joint={message.name[joint]},' in str(error.value)
    assert f'velocity={message.velocity[joint]!r},' in str(error.value)
    assert f'speed_limit={limit!r},' in str(error.value)
    assert 'position_finite=True, velocity_finite=True' in str(error.value)


def evidence(native=False):
    stages = ['open gripper', 'close gripper', 'release gripper'] if native else ['gripper_open', 'gripper_closed', 'gripper_open']
    result = dict(gripper_execution_policy=POLICY, shared_hand_execution_contract=deepcopy(SPEC),
                  gripper_command_history=[], gripper_execution_results=[], execution_events=[])
    for stage, target in zip(stages, (.035, .024, .035)):
        measured = measured_feedback(feedback(), 10.1, .1)
        samples = audit_samples(measured['positions'], target)
        entry = dict(stage=stage, execution_policy=POLICY, **command(measured['positions'][-2:], target))
        endpoint = deepcopy(measured)
        endpoint['positions'][-2:] = [target, target]
        if native:
            entry.update(event='controller_command', measured_positions=measured['positions'],
                         measured_velocities=measured['velocities'], header_age_s=.1, receipt_age_s=.1)
            result['execution_events'].extend([entry, dict(event='hand_controller_result', stage=stage,
                action_status=4, error_code=0), dict(event='measured_endpoint', stage=stage, **endpoint),
                dict(event='hand_path_audit', stage=stage, measured_positions=measured['positions'], target=target,
                     validated_samples=len(samples), collision_policy_modified=False)])
        else:
            entry['path_audit'] = dict(measured_feedback=measured, samples=samples,
                validated_samples=len(samples), success=True, collision_policy_modified=False)
            result['gripper_command_history'].append(entry)
            result['gripper_execution_results'].append(dict(stage=stage, action_status=4, error_code=0,
                success=True, measured_feedback=endpoint, action_failure_promoted=False))
    return result


@pytest.mark.parametrize('native', [False, True])
def test_actual_controller_evidence_is_verified_for_both_status_conventions(native):
    assert readback_errors(evidence(native), native=native) == []


@pytest.mark.parametrize('rounded_audit', [False, True])
def test_native_full_precision_snapshot_requires_exact_audit_binding(rounded_audit):
    result = evidence(native=True)
    for entry in result['execution_events']:
        if entry['event'] not in ('controller_command', 'hand_path_audit'):
            continue
        values = entry['measured_positions'][:7] + [.03500000821639725, .03499999178360275]
        entry['measured_positions'] = values
        if entry['event'] == 'controller_command':
            target = .024 if entry['stage'] == 'close gripper' else .035
            entry.update(command(values[-2:], target))
        else:
            entry['validated_samples'] = len(audit_samples(values, entry['target']))
            if rounded_audit: entry['measured_positions'] = [round(v, 9) for v in values]
    errors = readback_errors(result, native=True)
    assert bool(errors) is rounded_audit


def test_native_audit_and_command_share_precision_policy():
    text = (Path(__file__).resolve().parents[2] /
            'panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    audit = text[text.index('void audit_shared_hand('):text.index('void record_command(')]
    start = text.index('void record_command(')
    command_text = text[start:text.index('panda_manipulation_cpp::MeasuredStartState wait_for_measured_start(', start)]
    assert 'precise_execution_evidence() ? precise_number_array(measured)' in audit
    assert 'const bool precise = precise_execution_evidence();' in command_text


@pytest.mark.parametrize('change', ['time', 'goal_time', 'tolerance', 'effort', 'start', 'spec', 'spec_bool',
                                   'retry', 'abort', 'endpoint', 'stale', 'moving', 'audit', 'acm'])
@pytest.mark.parametrize('native', [False, True])
def test_matched_execution_cannot_be_self_certified_or_relaxed(change, native):
    result = evidence(native)
    entry = result['execution_events'][0] if native else result['gripper_command_history'][0]
    outcome = result['execution_events'][1] if native else result['gripper_execution_results'][0]
    endpoint = result['execution_events'][2] if native else outcome['measured_feedback']
    audit = result['execution_events'][3] if native else entry['path_audit']
    if change == 'time':
        entry['points'][-1]['time_from_start_s'] = 2.
    elif change == 'goal_time':
        entry['goal_time_tolerance_s'] = 0.
    elif change == 'tolerance':
        entry['goal_tolerance'][0]['position'] = .01
    elif change == 'effort':
        entry['points'][0]['effort'] = [20., 20.]
    elif change == 'start':
        entry['points'][0]['positions'][1] = .035
    elif change == 'spec':
        result['shared_hand_execution_contract']['action_failure_promoted'] = True
    elif change == 'spec_bool':
        result['shared_hand_execution_contract']['hand_goal_retries'] = False
    elif change == 'retry':
        (result['execution_events'] if native else result['gripper_command_history']).append(deepcopy(entry))
    elif change == 'abort':
        outcome['action_status'], outcome['error_code'] = 6, -5
    elif change == 'endpoint':
        endpoint['positions'][-1] = .04
    elif change == 'stale':
        endpoint['header_age_s'] = .6
    elif change == 'moving':
        endpoint['velocities'][-1] = .003
    elif change == 'audit':
        audit['validated_samples'] = 0
    else:
        audit['collision_policy_modified'] = True
    assert readback_errors(result, native=native)


def execution_node(status=4, code=0, valid=True):
    calls, timers = [], []
    node = NS(active=True, latest_joint_state=feedback(), latest_joint_state_received_monotonic_s=100.,
              gripper_execution_results=[], gripper_command_history=[], gripper_command_policy='shared_hand_goals_v1',
              gripper_action_name='/panda_hand_controller/follow_joint_trajectory', diagnostic_validity_client='validity',
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=10100000000)),
              record_step=lambda *args: calls.append(('step', args)), finish_failed=lambda reason: calls.append(('failed', reason)),
              publish_demo_state=lambda *args: calls.append(('state', args)))
    node.create_timer = lambda period, callback, **kwargs: (timers.append(NS(period=period, callback=callback, cancel=lambda: None)) or timers[-1])
    node.destroy_timer = lambda timer: None
    def cancel(handle, result_future, stage, reason, done=None):
        handle.cancel_goal_async()
        if done is not None:
            done()
    node.observe_shared_hand_cancellation = cancel
    node.call_place_precheck_service = lambda client, request, received, failed, **kwargs: received(NS(valid=valid, contacts=[]))
    future = lambda value: NS(result=lambda: value, add_done_callback=lambda callback: callback(future(value)))
    handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)))

    def result_future():
        node.latest_joint_state.position[-2:] = [.024, .024]
        return future(NS(status=status, result=NS(error_code=code)))

    handle.get_result_async = result_future
    node.gripper_trajectory_client = NS(send_goal_async=lambda goal: (calls.append(('goal', goal)) or future(handle)))
    function = method('run_shared_hand_trajectory_step')
    clock = NS(monotonic=lambda: 100.1)
    clock.monotonic_ns = lambda: round(clock.monotonic() * 1_000_000_000)
    function.__globals__.update(
        SHARED_HAND_EXECUTION=POLICY, shared_hand_feedback=measured_feedback, shared_hand_command=command,
        shared_hand_samples=audit_samples, shared_hand_endpoint_errors=lambda observed, target: [] if observed['positions'][-2:] == [target, target] else ['endpoint'],
        time=clock, GoalStatus=NS(STATUS_SUCCEEDED=4), Clock=lambda **kwargs: NS(**kwargs),
        HAND_CANCEL_PROBE_SPEC=PROBE_SPEC, probe_motion_feedback=probe_motion_feedback,
        ClockType=NS(STEADY_TIME=1), JointTolerance=lambda **kwargs: NS(**kwargs), Duration=lambda **kwargs: NS(**kwargs),
        JointTrajectoryPoint=lambda: NS(positions=[], velocities=[], accelerations=[], effort=[]),
        FollowJointTrajectory=NS(Goal=lambda: NS(trajectory=NS(joint_names=[], points=[]))),
        PANDA_JOINT_LIMITS={name: (-4., 4.) for name in ARM_JOINTS})
    return function, node, calls, timers


def test_actual_async_goal_and_measured_success_use_shared_contract():
    function, node, calls, timers = execution_node()
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert [c[0] for c in calls].count('goal') == 1
    assert [c[0] for c in calls].count('next') == 1
    assert node.gripper_execution_results[0]['success'] is True
    assert node.gripper_command_history[0]['path_audit']['success'] is True
    assert node.gripper_command_history[0]['registered_monotonic_ns'] == 100_100_000_000
    goal = next(value for kind, value in calls if kind == 'goal')
    assert goal.goal_time_tolerance.sec == 4 and goal.trajectory.points[-1].time_from_start.nanosec == 100000000
    assert [t.period for t in timers] == [5., 15., .02]


def test_actual_controller_abort_cannot_be_promoted_by_contact_or_endpoint():
    function, node, calls, _ = execution_node(status=6, code=-5)
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert node.latest_joint_state.position[-2:] == [.024, .024]
    assert node.gripper_execution_results[0]['success'] is False
    assert 'next' not in [c[0] for c in calls]
    assert [c[0] for c in calls].count('goal') == 1
    assert any(c[0] == 'failed' for c in calls)


def test_actual_collision_rejection_happens_before_any_controller_command():
    function, node, calls, _ = execution_node(valid=False)
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert 'goal' not in [c[0] for c in calls] and 'next' not in [c[0] for c in calls]
    assert node.gripper_command_history[0]['path_audit']['validated_samples'] == 0


def test_rejected_goal_fails_once_without_open_or_close_retry():
    function, node, calls, _ = execution_node()
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
        add_done_callback=lambda callback: callback(NS(result=lambda: NS(accepted=False))))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert [kind for kind, _ in calls].count('failed') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_acceptance_timeout_cancels_late_accepted_handle_without_late_success():
    function, node, calls, timers = execution_node()
    callbacks = []
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(add_done_callback=callbacks.append)
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    timers[-1].callback()
    callbacks[0](NS(result=lambda: NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)))))
    assert [kind for kind, _ in calls].count('failed') == 1
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_result_timeout_cancels_current_goal_and_ignores_late_controller_success():
    function, node, calls, timers = execution_node()
    callbacks = []
    handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)),
                get_result_async=lambda: NS(add_done_callback=callbacks.append))
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
        add_done_callback=lambda callback: callback(NS(result=lambda: handle)))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert timers[-1].period == 15.
    timers[-1].callback()
    callbacks[0](NS(result=lambda: NS(status=4, result=NS(error_code=0))))
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert [kind for kind, _ in calls].count('failed') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_probe_cancels_first_pending_goal_and_never_continues_on_late_success():
    function, node, calls, timers = execution_node()
    node.shared_hand_cancel_probe = True
    node.latest_joint_state.position[-2:] = [.04, .04]
    callbacks = []
    handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)),
                get_result_async=lambda: NS(add_done_callback=callbacks.append))
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
        add_done_callback=lambda callback: callback(NS(result=lambda: handle)))
    function(node, 'gripper_open', .035, None, lambda: calls.append(('next', None)))
    assert timers[-1].period == .02
    timers[-1].callback()
    assert 'cancel' not in [kind for kind, _ in calls]
    node.latest_joint_state.position[-2:] = [.0394, .0394]
    timers[-1].callback()
    callbacks[0](NS(result=lambda: NS(status=4, result=NS(error_code=0))))
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert [kind for kind, _ in calls].count('failed') == 1
    assert 'next' not in [kind for kind, _ in calls]


@pytest.mark.parametrize('guard', ['shared_hand_cancel_inflight', 'shared_hand_stop_unconfirmed'])
def test_pending_or_unconfirmed_stop_blocks_new_hand_command(guard):
    function, node, calls, timers = execution_node()
    setattr(node, guard, 1)
    function(node, 'gripper_open', .035, None, lambda: calls.append(('next', None)))
    assert [kind for kind, _ in calls] == ['failed']
    assert not timers


def test_external_stop_before_acceptance_interlocks_until_operator_restart():
    function, node, calls, _ = execution_node()
    callbacks = []
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(add_done_callback=callbacks.append)
    function(node, 'gripper_open', .035, None, lambda: calls.append(('next', None)))
    node.active = False
    node.shared_hand_cancel_pending()
    assert node.shared_hand_stop_unconfirmed is True
    callbacks[0](NS(result=lambda: NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)))))
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_probe_goal_finishing_before_trigger_never_advances_to_arm_motion():
    function, node, calls, _ = execution_node()
    node.shared_hand_cancel_probe = True
    function(node, 'gripper_open', .035, None, lambda: calls.append(('next', None)))
    assert any(kind == 'failed' and 'before motion trigger' in reason for kind, reason in calls)
    assert 'next' not in [kind for kind, _ in calls]


def test_probe_motion_wait_has_wall_deadline_and_cancels_without_promoting_failure():
    function, node, calls, timers = execution_node()
    node.shared_hand_cancel_probe = True
    callbacks = []
    handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)),
                get_result_async=lambda: NS(add_done_callback=callbacks.append))
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
        add_done_callback=lambda callback: callback(NS(result=lambda: handle)))
    function(node, 'gripper_open', .035, None, lambda: calls.append(('next', None)))
    function.__globals__['time'].monotonic = lambda: 102.101
    timers[-1].callback()
    assert any(kind == 'failed' and 'motion wait timed out' in reason for kind, reason in calls)
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_successful_action_still_requires_fresh_measured_endpoint():
    function, node, calls, timers = execution_node()
    endpoint_calls = [0]

    def endpoint_error(observed, target):
        endpoint_calls[0] += 1
        return ['not reached']

    function.__globals__['shared_hand_endpoint_errors'] = endpoint_error
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert 'next' not in [kind for kind, _ in calls]
    function.__globals__['time'].monotonic = lambda: 106.
    timers[-1].callback()
    assert node.gripper_execution_results[0]['success'] is False
    assert [kind for kind, _ in calls].count('failed') == 1


def test_state_change_during_collision_audit_prevents_sending_goal():
    function, node, calls, _ = execution_node()
    count = [0]

    def check(client, request, received, failed, **kwargs):
        count[0] += 1
        if count[0] == len(audit_samples(HOME + [.035, .034], .024)):
            node.latest_joint_state.position[0] += .002
        received(NS(valid=True, contacts=[]))

    node.call_place_precheck_service = check
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert any(kind == 'failed' and 'state changed' in value for kind, value in calls)
    assert 'goal' not in [kind for kind, _ in calls]


@pytest.mark.parametrize('kind', ['endpoint_stage', 'audit_stage', 'audit_start', 'audit_target'])
def test_native_audit_and_endpoint_cannot_be_swapped_between_stages(kind):
    result = evidence(native=True)
    endpoint, audit = result['execution_events'][2:4]
    if kind == 'endpoint_stage':
        endpoint['stage'] = 'close gripper'
    elif kind == 'audit_stage':
        audit['stage'] = 'close gripper'
    elif kind == 'audit_start':
        audit['measured_positions'] = audit['measured_positions'][:]
        audit['measured_positions'][0] += .01
    else:
        audit['target'] = .024
    assert readback_errors(result, native=True)


@pytest.mark.parametrize('superseded', [False, True])
def test_stopped_or_superseded_audit_cannot_send_goal_or_overwrite_failure(superseded):
    function, node, calls, _ = execution_node()
    callbacks = []
    node.call_place_precheck_service = lambda client, request, received, failed, **kwargs: callbacks.append((received, failed))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    if superseded:
        node.shared_hand_execution_generation += 1
    else:
        node.active = False
    callbacks[0][0](NS(valid=True, contacts=[]))
    callbacks[0][1]('late service failure')
    assert not any(kind in ('goal', 'next', 'failed') for kind, _ in calls)
    assert node.gripper_execution_results[0]['success'] is False


def test_task_stop_cancels_pending_handle_and_ignores_late_result():
    function, node, calls, _ = execution_node()
    callbacks = []
    handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)),
                get_result_async=lambda: NS(add_done_callback=callbacks.append))
    node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
        add_done_callback=lambda callback: callback(NS(result=lambda: handle)))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    node.active = False
    node.shared_hand_cancel_pending()
    node.active = True
    callbacks[0](NS(result=lambda: NS(status=4, result=NS(error_code=0))))
    assert [kind for kind, _ in calls].count('cancel') == 1
    assert not any(kind in ('next', 'failed') for kind, _ in calls)


@pytest.mark.parametrize('phase', ['send', 'acceptance', 'result'])
def test_controller_transport_exception_fails_without_continuing(phase):
    function, node, calls, _ = execution_node()

    def broken():
        raise RuntimeError('transport unavailable')

    if phase == 'send':
        node.gripper_trajectory_client.send_goal_async = lambda goal: broken()
    elif phase == 'acceptance':
        node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
            add_done_callback=lambda callback: callback(NS(result=broken)))
    else:
        handle = NS(accepted=True, cancel_goal_async=lambda: calls.append(('cancel', None)),
                    get_result_async=lambda: NS(add_done_callback=lambda callback: callback(NS(result=broken))))
        node.gripper_trajectory_client.send_goal_async = lambda goal: NS(
            add_done_callback=lambda callback: callback(NS(result=lambda: handle)))
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert [kind for kind, _ in calls].count('failed') == 1
    assert 'next' not in [kind for kind, _ in calls]


def test_native_nonterminal_accepted_status_cannot_be_treated_as_success():
    result = evidence(native=True)
    result['execution_events'][1]['action_status'] = 1
    assert readback_errors(result, native=True)


def test_stale_snapshot_waits_for_fresh_feedback_without_sending_motion():
    function, node, calls, timers = execution_node()
    node.latest_joint_state.header.stamp.sec = 9
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    assert node.gripper_command_history == [] and calls == []
    assert timers[-1].period == .02
    node.latest_joint_state.header.stamp.sec = 10
    timers[-1].callback()
    assert [kind for kind, _ in calls].count('goal') == 1
    assert node.gripper_execution_results[0]['snapshot_rejections'] == 1
    assert node.gripper_execution_results[0]['success'] is True


def test_snapshot_wait_is_wall_bounded_even_if_simulation_clock_stops():
    function, node, calls, timers = execution_node()
    node.latest_joint_state.header.stamp.sec = 9
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    function.__globals__['time'].monotonic = lambda: 111.
    node.latest_joint_state.header.stamp.sec = 10
    timers[-1].callback()
    assert node.gripper_command_history == []
    assert [kind for kind, _ in calls].count('failed') == 1
    assert not any(kind in ('goal', 'next') for kind, _ in calls)


def test_stopped_snapshot_wait_cannot_restart_a_task():
    function, node, calls, timers = execution_node()
    node.latest_joint_state.header.stamp.sec = 9
    function(node, 'gripper_closed', .024, 'grasp_pose', lambda: calls.append(('next', None)))
    node.shared_hand_cancel_pending()
    node.latest_joint_state.header.stamp.sec = 10
    timers[-1].callback()
    assert node.gripper_command_history == [] and calls == []


@pytest.mark.parametrize('clock', [False, 1, None, 'true'])
def test_shared_hand_cannot_start_against_system_clock(clock):
    with pytest.raises(ValueError, match='use_sim_time'):
        validate_feedback_clock(POLICY, clock)
    validate_feedback_clock('legacy', clock)


@pytest.mark.parametrize('policy,expected', [('legacy', False), (POLICY, True)])
def test_actual_gazebo_launch_selects_simulation_clock_only_for_opt_in_policy(policy, expected):
    path = Path(__file__).resolve().parents[1] / 'launch/gazebo_pick.launch.py'
    tree = ast.parse(path.read_text())
    nodes = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'Node']
    node = next(n for n in nodes if any(k.arg == 'executable' and isinstance(k.value, ast.Constant)
                                       and k.value.value == 'pick_plan_pipeline' for k in n.keywords))
    parameters = next(k.value for k in node.keywords if k.arg == 'parameters').elts[0]
    clock = next(value for key, value in zip(parameters.keys, parameters.values) if key.value == 'use_sim_time')
    expression = ''.join(v.value if isinstance(v, ast.Constant) else policy for v in clock.args[0].args[0].elts)
    selected = eval(expression, {'__builtins__': {}}, {})
    assert selected is expected
    validate_feedback_clock(policy, selected)
