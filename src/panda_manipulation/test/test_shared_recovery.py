"""Replay measured failed-lift recovery, including refusal and timer lifecycle."""
from copy import deepcopy
import json
import math
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.shared_recovery import (
    POLICY, SPEC, DISTURBANCE_SPEC, RecoveryObservation, measured_candidate,
    probe_measurement, recovery_result_errors, disturbance_events, recovery_disturbance_errors,
    disturbance_spec, DEFAULT_DISTURBANCE_PROFILE, recovery_disturbance_report,
)
from panda_manipulation.shared_hand_execution import readback_errors as hand_errors, recovery_stages
from panda_manipulation.physical_disturbance_injector import trigger_matches
from test_payload_recovery import evidence, run_session
from test_shared_hand_execution import evidence as hand_evidence


def candidate():
    def point(x, y, z):
        return dict(frame_id='panda_link0', position=dict(x=x, y=y, z=z),
                    orientation=dict(x=0., y=0., z=0., w=1.))
    return dict(object_pose=point(.52, 0., .04), pre_grasp_pose=point(.52, 0., .18),
                grasp_pose=point(.52, 0., .14), lift_pose=point(.52, 0., .24),
                desired_place_object_pose=point(.45, -.08, .041), place_pose=point(.45, -.08, .141),
                candidate_id='unchanged', dimensions=[.05, .05, .08])


def transform():
    return dict(position=dict(x=0., y=0., z=.72), orientation=dict(x=0., y=0., z=0., w=1.))


def probe(start, end, initial_z=.76, current_z=.76):
    initial = dict(sequence=1, received_monotonic_s=start-.01,
                   pose=dict(frame_id='world', position=dict(x=.52, y=0., z=initial_z),
                             orientation=dict(x=0., y=0., z=0., w=1.)))
    current = deepcopy(initial)
    current.update(sequence=2, received_monotonic_s=end-.01)
    current['pose']['position']['z'] = current_z
    return probe_measurement(initial, current, start, end, .015)


def successful_recovery(monkeypatch):
    _, session, _, _ = run_session(monkeypatch)
    for phase in ('ATTACHED_LIFT', 'ATTACHED_TRANSFER', 'ATTACHED_DESCENT', 'RELEASED_CLEARANCE', 'FINISHED_WORLD'):
        session.update(phase, lambda: None)
    result = hand_evidence()
    result.update(final_state='SUCCESS', payload_recovery_policy=POLICY,
                  payload_contact_policy='shared_payload_contacts_v1',
                  payload_recovery_contract=deepcopy(SPEC), grasp_probe_min_object_lift_m=.015,
                  payload_contact_events=deepcopy(session.events), steps=[
                      dict(step='cartesian_grasp_probe', success=True, reason='fraction=1.000, executed'),
                      dict(step='cartesian_grasp_recovery_retreat', success=True, reason='fraction=1.000, executed'),
                      dict(step='cartesian_grasp_recovery_reapproach', success=True, reason='fraction=1.000, executed'),
                      dict(step='cartesian_grasp_probe', success=True, reason='fraction=1.000, executed')])
    result['payload_recovery_motion_results'] = [dict(step=step['step'], step_index=i,
        action_status=4, error_code=1, completed_monotonic_s=clock,
        trajectory_metrics=dict(step=step['step'], fraction=1.),
        contact_phase='ATTACHED_LIFT' if step['step'] == 'cartesian_grasp_probe' else 'APPROACH_WORLD')
        for i, (step, clock) in enumerate(zip(result['steps'], (88.9, 100.8, 101., 101.9)))]
    recovery_open = deepcopy(result['gripper_execution_results'][0])
    recovery_open.update(stage='gripper_recovery_open', completed_monotonic_s=100.)
    open_command = deepcopy(result['gripper_command_history'][0])
    open_command['stage'] = 'gripper_recovery_open'
    result['gripper_command_history'][2:2] = [open_command, deepcopy(result['gripper_command_history'][1])]
    result['gripper_execution_results'][2:2] = [recovery_open, deepcopy(result['gripper_execution_results'][1])]
    event = result['payload_contact_events'][3]
    for key in ('recovery', 'recovery_after'):
        event[key]['open_result'] = deepcopy(recovery_open)
    world = dict(frame_id='world', **event['expected']['world']['collision_objects'][0]['pose'])
    before = candidate()
    after, correction = measured_candidate(before, world, transform())
    result['payload_recovery_attempts'] = [dict(attempt=1, state='RECOVERED', open_result_index=2,
        failed_probe=probe(88., 89.), recovered_probe=probe(101., 102., current_z=.79),
        observation=dict(state='ADMITTED', opened_monotonic_s=100., elapsed_s=.34,
                         last_error='', admission=deepcopy(event['recovery']), failure_measurements=None),
        scene_event_sequence=4, frame_to_world=transform(), candidate_before=before,
        candidate_after=after, correction_m=correction, retreat_step_index=1, reapproach_step_index=2)]
    result['payload_probe_observations'] = [dict(attempt=0, success=False, measurement=probe(88., 89.)),
        dict(attempt=1, success=True, measurement=probe(101., 102., current_z=.79))]
    return result


def logs():
    return ['[physical_disturbance_injector-4] [INFO] [failed_lift_disturbance_injector]: '+json.dumps(
        dict(DISTURBANCE_SPEC, state=state, stamp_ns=stamp, monotonic_ns=monotonic))
        for state, stamp, monotonic in [('ARMED', 1000000000, 88200000000),
                                       ('APPLIED', 1150000000, 88400000000),
                                       ('CLEARED', 1450000000, 88800000000)]]


def test_raw_recovery_replays_hand_scene_projection_and_real_fault(monkeypatch):
    result = successful_recovery(monkeypatch)
    assert recovery_result_errors(result) == []
    assert hand_errors(result) == []
    assert recovery_disturbance_errors(logs(), result) == []
    assert recovery_stages(result) == ['gripper_open', 'gripper_closed', 'gripper_recovery_open',
                                       'gripper_closed', 'gripper_open']


@pytest.mark.parametrize('damage', ['spec', 'spec_type', 'state', 'number', 'unbounded', 'missing_attempt',
    'successful_failed_probe', 'unsuccessful_recovered_probe', 'stale_probe', 'probe_label', 'threshold',
    'open_index', 'open_clock', 'open_binding', 'admission', 'observation', 'scene_sequence', 'candidate',
    'correction', 'frame_transform', 'retreat', 'retreat_fraction', 'reapproach', 'order',
    'controller_abort', 'raw_fraction', 'raw_phase', 'raw_step', 'raw_clock'])
def test_recovery_cannot_be_certified_from_labels_or_modified_evidence(monkeypatch, damage):
    result = successful_recovery(monkeypatch)
    attempt = result['payload_recovery_attempts'][0]
    if damage == 'spec':
        result['payload_recovery_contract']['observation_wall_timeout_s'] = 6.
    elif damage == 'spec_type':
        result['payload_recovery_contract']['strict_controller_results'] = 1
    elif damage == 'state':
        attempt['state'] = 'REPROBING'
    elif damage == 'number':
        attempt['attempt'] = True
    elif damage == 'unbounded':
        result['payload_recovery_attempts'] *= 3
    elif damage == 'missing_attempt':
        result['payload_recovery_attempts'] = []
    elif damage == 'successful_failed_probe':
        attempt['failed_probe'] = probe(88., 89., current_z=.79)
    elif damage == 'unsuccessful_recovered_probe':
        attempt['recovered_probe'] = probe(101., 102.)
    elif damage == 'stale_probe':
        attempt['failed_probe']['current_sample']['received_monotonic_s'] = 88.
    elif damage == 'probe_label':
        attempt['failed_probe']['current_z'] = .5
    elif damage == 'threshold':
        result['grasp_probe_min_object_lift_m'] = .001
    elif damage == 'open_index':
        attempt['open_result_index'] = True
    elif damage == 'open_clock':
        result['gripper_execution_results'][2]['completed_monotonic_s'] = 88.
    elif damage == 'open_binding':
        attempt['observation']['admission']['open_result']['error_code'] = -5
    elif damage == 'admission':
        attempt['observation']['admission']['samples'].pop()
    elif damage == 'observation':
        attempt['observation']['state'] = 'WAITING'
    elif damage == 'scene_sequence':
        attempt['scene_event_sequence'] = 3
    elif damage == 'candidate':
        attempt['candidate_after']['place_pose']['position']['x'] += .01
    elif damage == 'correction':
        attempt['correction_m'][0] += .01
    elif damage == 'frame_transform':
        attempt['frame_to_world']['position']['z'] += .01
    elif damage == 'retreat':
        result['steps'][1]['success'] = False
    elif damage == 'retreat_fraction':
        result['steps'][1]['reason'] = 'fraction=0.900, executed'
    elif damage == 'reapproach':
        result['steps'][2]['reason'] = 'measured_endpoint_after_failure'
    elif damage.startswith('raw_') or damage == 'controller_abort':
        motion = result['payload_recovery_motion_results'][1]
        if damage == 'controller_abort':
            motion['action_status'] = 6
        elif damage == 'raw_fraction':
            motion['trajectory_metrics']['fraction'] = .97
        elif damage == 'raw_phase':
            motion['contact_phase'] = 'ATTACHED_LIFT'
        elif damage == 'raw_step':
            motion['step_index'] = 2
        else:
            motion['completed_monotonic_s'] = 88.
    else:
        attempt['retreat_step_index'] = 2
    assert recovery_result_errors(result)


def test_nominal_mode_does_not_accept_extra_recovery_hand_commands(monkeypatch):
    result = successful_recovery(monkeypatch)
    result['payload_recovery_policy'] = 'none'
    assert hand_errors(result)
    normal = hand_evidence()
    normal.update(payload_recovery_policy=POLICY, payload_recovery_contract=deepcopy(SPEC),
                  payload_recovery_attempts=[], payload_contact_events=[], grasp_probe_min_object_lift_m=.015)
    normal['steps'] = [dict(step='cartesian_grasp_probe', success=True)]
    normal['payload_recovery_motion_results'] = successful_recovery(monkeypatch)['payload_recovery_motion_results'][:1]
    normal['payload_probe_observations'] = [dict(attempt=0, success=True, measurement=probe(88., 89., current_z=.79))]
    assert hand_errors(normal) == recovery_result_errors(normal) == []
    assert recovery_disturbance_errors(logs(), normal)


def test_projection_uses_rotated_base_and_preserves_place_objective_and_input():
    before = candidate()
    raw = transform()
    raw['orientation'] = dict(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5))
    measured = dict(frame_id='world', position=dict(x=0., y=.53, z=.76),
                    orientation=deepcopy(raw['orientation']))
    result, delta = measured_candidate(before, measured, raw)
    assert delta == pytest.approx([.01, 0., 0.])
    assert result['grasp_pose']['position']['x'] == pytest.approx(.53)
    assert result['desired_place_object_pose'] == before['desired_place_object_pose']
    assert result['place_pose'] == before['place_pose']
    assert before == candidate()


@pytest.mark.parametrize('damage', ['far', 'frame', 'waypoint_frame', 'nonfinite', 'rotation'])
def test_candidate_projection_rejects_unsafe_or_malformed_input(damage):
    before = candidate()
    measured = deepcopy(evidence()['reference_pose'])
    raw = transform()
    if damage == 'far':
        measured['position']['x'] = 2.
    elif damage == 'frame':
        measured['frame_id'] = 'camera'
    elif damage == 'waypoint_frame':
        before['grasp_pose']['frame_id'] = 'world'
    elif damage == 'nonfinite':
        raw['position']['x'] = float('nan')
    else:
        raw['orientation']['w'] = 0.
    with pytest.raises(ValueError):
        measured_candidate(before, measured, raw)


@pytest.mark.parametrize('damage', ['stale', 'duplicate', 'time', 'frame', 'nonfinite', 'threshold'])
def test_probe_requires_distinct_fresh_finite_measurements(damage):
    raw = probe(88., 89.)
    a, b, threshold = raw['initial_sample'], raw['current_sample'], .015
    if damage == 'stale':
        b['received_monotonic_s'] = 88.
    elif damage == 'duplicate':
        b['sequence'] = a['sequence']
    elif damage == 'time':
        b['received_monotonic_s'] = 89.1
    elif damage == 'frame':
        b['pose']['frame_id'] = 'panda_link0'
    elif damage == 'nonfinite':
        b['pose']['position']['z'] = float('inf')
    else:
        threshold = 0.
    with pytest.raises(ValueError):
        probe_measurement(a, b, 88., 89., threshold)


def test_observation_stops_timer_before_once_only_ready_callback(monkeypatch):
    ready, failed, destroyed, cancelled = [], [], [], []
    report = evidence()
    timer = NS(cancel=lambda: cancelled.append(True))
    measurements = NS(admission=lambda *args: deepcopy(report), snapshot=lambda: {'raw': True})
    node = NS(active=True, payload_recovery_measurements=measurements,
              create_timer=lambda period, tick, clock: timer, destroy_timer=destroyed.append)
    monkeypatch.setattr('panda_manipulation.shared_recovery.time.monotonic', lambda: 100.34)
    observation = RecoveryObservation(node, report['open_result'], 100., lambda: {}, ready.append, failed.append, object())
    observation.start()
    observation.tick()
    observation.stop()
    assert ready == [report] and not failed and cancelled == [True] and destroyed == [timer]
    with pytest.raises(ValueError):
        observation.start()


@pytest.mark.parametrize('inactive', [False, True])
def test_observation_timeout_or_stopped_task_never_continues_motion(monkeypatch, inactive):
    ready, failed, destroyed = [], [], []
    timer = NS(cancel=lambda: None)
    node = NS(active=True, payload_recovery_measurements=NS(snapshot=lambda: {'raw': True}),
              create_timer=lambda period, tick, clock: timer, destroy_timer=destroyed.append)
    now = [100.1]
    monkeypatch.setattr('panda_manipulation.shared_recovery.time.monotonic', lambda: now[0])
    observation = RecoveryObservation(node, {}, 100., lambda: {}, ready.append, failed.append, object())
    observation.refresh = lambda: (_ for _ in ()).throw(ValueError('no contact/pose data'))
    observation.start()
    assert not ready and not failed
    node.active = not inactive
    now[0] = 103.01
    observation.tick()
    observation.tick()
    assert not ready and len(failed) == (0 if inactive else 1) and destroyed == [timer]
    assert observation.record['state'] == ('STOPPED' if inactive else 'FAILED')


@pytest.mark.parametrize('damage', ['missing', 'duplicate', 'node', 'parameters', 'duration', 'clock', 'late', 'no_attempt'])
def test_fault_capture_requires_actual_bounded_wrench_and_observed_recovery(monkeypatch, damage):
    result = successful_recovery(monkeypatch)
    lines = logs()
    if damage == 'missing':
        lines.pop()
    elif damage == 'duplicate':
        lines.append(lines[-1])
    elif damage == 'node':
        lines = [line.replace('failed_lift_disturbance_injector', 'unrelated_node') for line in lines]
    elif damage == 'no_attempt':
        result['payload_recovery_attempts'] = []
    else:
        event = disturbance_events(lines)[-1]
        if damage == 'parameters':
            event['force_n'] = [0., 0., -30.]
        elif damage == 'duration':
            event['stamp_ns'] += 200000000
        elif damage == 'clock':
            event['monotonic_ns'] = 1
        else:
            event['monotonic_ns'] = 90000000000
        lines[-1] = '[failed_lift_disturbance_injector]: '+json.dumps(event)
    assert recovery_disturbance_errors(lines, result)


def test_named_fault_does_not_trigger_from_approach_or_visualization():
    assert trigger_matches(dict(step='cartesian_grasp_probe', mode='executing'), 'cartesian_grasp_probe', 3)
    assert not trigger_matches(dict(step='cartesian_grasp_probe', mode='visualized'), 'cartesian_grasp_probe', 3)
    assert not trigger_matches(dict(step='cartesian_approach', mode='executing'), 'cartesian_grasp_probe', 3)
    assert trigger_matches(dict(step='servo_place_descent_stage_3_of_4', mode='executing'), '', 3)


@pytest.mark.parametrize('profile,force,duration', [
    (DEFAULT_DISTURBANCE_PROFILE, -3., .3), ('probe_down_8n_v1', -8., .8), ('probe_down_16n_v1', -16., .8)])
def test_only_predeclared_fault_profiles_are_available_and_cannot_mutate_defaults(profile, force, duration):
    spec = disturbance_spec(profile)
    assert spec['force_n'] == [0., 0., force] and spec['duration_s'] == duration
    spec['force_n'][-1] = -100.
    assert disturbance_spec(profile)['force_n'][-1] == force


@pytest.mark.parametrize('profile', ['', None, True, 8, 'probe_down_100n_v1'])
def test_undeclared_or_unbounded_fault_parameters_are_rejected(profile):
    with pytest.raises(ValueError):
        disturbance_spec(profile)


@pytest.mark.parametrize('damage', ['boolean_force', 'boolean_delay', 'boolean_duration', 'profile',
                                   'probe_missing', 'probe_label', 'probe_changed'])
def test_fault_parameters_and_raw_probe_labels_are_not_self_certifying(monkeypatch, damage):
    result = successful_recovery(monkeypatch)
    lines = logs()
    if damage.startswith('probe_'):
        if damage == 'probe_missing':
            result['payload_probe_observations'] = []
        elif damage == 'probe_label':
            result['payload_probe_observations'][0]['success'] = True
        else:
            result['payload_probe_observations'][0]['measurement']['current_z'] += .01
        assert recovery_result_errors(result)
        assert not recovery_disturbance_report(lines, result)['recovery_completed']
    else:
        event = disturbance_events(lines)[0]
        if damage == 'boolean_force':
            event['force_n'][0] = False
        elif damage == 'boolean_delay':
            event['delay_s'] = True
        elif damage == 'boolean_duration':
            event['duration_s'] = True
        else:
            event['profile'] = 'probe_down_16n_v1'
        lines[0] = '[failed_lift_disturbance_injector]: '+json.dumps(event)
        assert recovery_disturbance_errors(lines, result)
        assert not recovery_disturbance_report(lines, result)['injection_verified']


def test_failed_lift_coverage_is_distinct_from_recovery_completion(monkeypatch):
    result = successful_recovery(monkeypatch)
    report = recovery_disturbance_report(logs(), result)
    assert report['injection_verified'] and report['measured_failed_lift_observed'] and report['recovery_completed']
    result['final_state'] = 'FAILED'
    result['payload_recovery_attempts'][0]['state'] = 'OBSERVING'
    report = recovery_disturbance_report(logs(), result)
    assert report['injection_verified'] and report['measured_failed_lift_observed'] and not report['recovery_completed']
    result['payload_probe_observations'][0] = dict(attempt=0, success=True, measurement=probe(88., 89., current_z=.79))
    report = recovery_disturbance_report(logs(), result)
    assert report['injection_verified'] and not report['measured_failed_lift_observed'] and not report['recovery_completed']


def test_larger_profile_must_match_actual_wrench_lifecycle(monkeypatch):
    result = successful_recovery(monkeypatch)
    measured = probe(88., 89.5)
    result['payload_probe_observations'][0]['measurement'] = measured
    result['payload_recovery_attempts'][0]['failed_probe'] = deepcopy(measured)
    events = disturbance_events(logs())
    for event in events:
        event.update(disturbance_spec('probe_down_8n_v1'), profile='probe_down_8n_v1')
    events[-1].update(stamp_ns=1950000000, monotonic_ns=89200000000)
    lines = ['[failed_lift_disturbance_injector]: '+json.dumps(e) for e in events]
    assert recovery_disturbance_errors(lines, result, 'probe_down_8n_v1') == []
    assert recovery_disturbance_errors(lines, result, DEFAULT_DISTURBANCE_PROFILE)


def test_two_measured_recovery_attempts_keep_exact_bounded_hand_and_scene_order(monkeypatch):
    from panda_manipulation.shared_payload_contact import python_readback_errors as contact_errors
    result = successful_recovery(monkeypatch)
    first = result['payload_recovery_attempts'][0]
    failed = probe(101., 102.)
    first.update(state='RETRY_FAILED', retry_failed_probe=deepcopy(failed))
    first.pop('recovered_probe')
    second = deepcopy(first)
    second.update(attempt=2, state='RECOVERED', open_result_index=4, scene_event_sequence=6,
                  failed_probe=deepcopy(failed), recovered_probe=probe(104., 105., current_z=.79),
                  retreat_step_index=4, reapproach_step_index=5)
    second.pop('retry_failed_probe')
    opening = deepcopy(result['gripper_execution_results'][2])
    opening['completed_monotonic_s'] = 103.
    result['gripper_command_history'][4:4] = [deepcopy(result['gripper_command_history'][2]),
                                             deepcopy(result['gripper_command_history'][3])]
    result['gripper_execution_results'][4:4] = [opening, deepcopy(result['gripper_execution_results'][3])]
    rollback = deepcopy(result['payload_contact_events'][3])
    for key in ('recovery', 'recovery_after'):
        report = rollback[key]
        report['open_result'] = deepcopy(opening)
        report['opened_monotonic_s'] += 3.
        report['admitted_monotonic_s'] += 3.
        report['released_contacts']['received_monotonic_s'] += 3.
        for sample in report['samples']:
            sample['received_monotonic_s'] += 3.
            sample['sequence'] += 10
    result['payload_contact_events'][5:5] = [rollback, deepcopy(result['payload_contact_events'][4])]
    for i, event in enumerate(result['payload_contact_events'], 1):
        event['sequence'] = i
    observation = second['observation']
    observation.update(opened_monotonic_s=103., admission=deepcopy(rollback['recovery']))
    second['candidate_before'] = deepcopy(first['candidate_after'])
    second['candidate_after'], second['correction_m'] = measured_candidate(second['candidate_before'],
        dict(frame_id='world', **rollback['expected']['world']['collision_objects'][0]['pose']), transform())
    result['payload_recovery_attempts'].append(second)
    for i, step in enumerate(('cartesian_grasp_recovery_retreat', 'cartesian_grasp_recovery_reapproach',
                              'cartesian_grasp_probe'), 4):
        result['steps'].append(dict(step=step, success=True, reason='fraction=1.000, executed'))
        result['payload_recovery_motion_results'].append(dict(step=step, step_index=i,
            action_status=4, error_code=1, completed_monotonic_s=(103.8, 104., 104.9)[i-4],
            trajectory_metrics=dict(step=step, fraction=1.),
            contact_phase='ATTACHED_LIFT' if step == 'cartesian_grasp_probe' else 'APPROACH_WORLD'))
    result['payload_probe_observations'][1] = dict(attempt=1, success=False, measurement=deepcopy(failed))
    result['payload_probe_observations'].append(dict(attempt=2, success=True, measurement=second['recovered_probe']))
    assert hand_errors(result) == recovery_result_errors(result) == contact_errors(result) == []
    result['payload_recovery_attempts'].append(deepcopy(second))
    assert hand_errors(result) and recovery_result_errors(result)


def test_study_matrix_reports_triggering_separately_without_pooling_rates(monkeypatch):
    import sys
    from pathlib import Path
    import panda_manipulation
    root = Path(panda_manipulation.__file__).resolve().parents[3]
    sys.path.insert(0, str(root/'scripts'))
    try:
        from run_shared_recovery_fault_study import CASES, summary_row
        assert CASES == (('normal', None), ('down_8n', 'probe_down_8n_v1'), ('down_16n', 'probe_down_16n_v1'))
        result = successful_recovery(monkeypatch)
        result['physical_disturbance_report'] = recovery_disturbance_report(logs(), result)
        row = summary_row('fault', DEFAULT_DISTURBANCE_PROFILE, result, 0)
        assert row['failed_lift_observed'] and row['recovery_completed']
        result['final_state'] = 'FAILED'
        result['payload_recovery_attempts'][0]['state'] = 'OBSERVING'
        result['physical_disturbance_report'] = recovery_disturbance_report(logs(), result)
        row = summary_row('fault', DEFAULT_DISTURBANCE_PROFILE, result, 1)
        assert row['failed_lift_observed'] and not row['recovery_completed'] and row['capture_state'] == 'FAILED'
        assert 'success_rate' not in row
    finally:
        sys.path.pop(0)
