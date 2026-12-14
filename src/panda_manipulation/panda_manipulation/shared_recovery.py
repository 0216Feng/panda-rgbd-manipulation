"""Opt-in failed-lift observation lifecycle and measured candidate projection."""
from copy import deepcopy
import math
import json
import re
import time

from .execution_scene_readback import _pose
from .geometry import PoseSpec, relative_pose
from .payload_recovery import SPEC as ADMISSION_SPEC, number, pose, admission_errors, unchanged_release_errors

POLICY = 'shared_failed_lift_recovery_v1'
SPEC = dict(policy=POLICY, maximum_attempts=2, sample_period_s=.02,
            observation_wall_timeout_s=3., minimum_cartesian_fraction=.98,
            minimum_object_lift_m=.015,
            strict_controller_results=True, recovery_goal_retries=0,
            collision_policy_modified=False, nominal_comparison_supported=False)
DISTURBANCE_SPEC = dict(trigger_step='cartesian_grasp_probe', delay_s=.15,
                        duration_s=.3, force_n=[0., 0., -3.], target='target_cube')
DEFAULT_DISTURBANCE_PROFILE = 'probe_down_3n_short_v1'
DISTURBANCE_PROFILES = {
    DEFAULT_DISTURBANCE_PROFILE: DISTURBANCE_SPEC,
    'probe_down_8n_v1': dict(DISTURBANCE_SPEC, duration_s=.8, force_n=[0., 0., -8.]),
    'probe_down_16n_v1': dict(DISTURBANCE_SPEC, duration_s=.8, force_n=[0., 0., -16.]),
    'probe_down_8n_full_probe_v1': dict(DISTURBANCE_SPEC, duration_s=3., force_n=[0., 0., -8.]),
}


def disturbance_spec(profile):
    if not isinstance(profile, str) or profile not in DISTURBANCE_PROFILES:
        raise ValueError('undeclared failed-lift disturbance profile')
    return deepcopy(DISTURBANCE_PROFILES[profile])


def probe_measurement(initial, current, started_s, evaluated_s, minimum_lift_m):
    """Bind a probe delta to two distinct fresh headerless world Pose receipts."""
    start, end = number(started_s), number(evaluated_s)
    if not 0. < start < end or not 0. < number(minimum_lift_m):
        raise ValueError('probe clocks or minimum lift differ')
    for sample, checked_s in ((initial, start), (current, end)):
        pose(sample['pose'])
        if (type(sample['sequence']) is not int or sample['sequence'] < 1
                or not 0. <= checked_s-number(sample['received_monotonic_s']) <= ADMISSION_SPEC['maximum_age_s']):
            raise ValueError('probe pose identity or receipt freshness differs')
    if (current['sequence'] <= initial['sequence']
            or current['received_monotonic_s'] <= initial['received_monotonic_s']):
        raise ValueError('probe must contain distinct forward-time measurements')
    return dict(initial_z=initial['pose']['position']['z'], current_z=current['pose']['position']['z'],
                minimum_lift_m=minimum_lift_m, initial_sample=deepcopy(initial), current_sample=deepcopy(current),
                started_monotonic_s=start, evaluated_monotonic_s=end)


def _probe(report, minimum, passed):
    expected = probe_measurement(report['initial_sample'], report['current_sample'],
                                 report['started_monotonic_s'], report['evaluated_monotonic_s'], minimum)
    if report != expected or (number(report['current_z'])-number(report['initial_z']) >= minimum) is not passed:
        raise ValueError('raw probe measurement or outcome differs')


def recovery_result_errors(result):
    if result.get('payload_recovery_policy', 'none') == 'none':
        return []
    try:
        if (result['payload_recovery_policy'] != POLICY or result['payload_recovery_contract'] != SPEC
                or any(type(result['payload_recovery_contract'][k]) is not type(v) for k, v in SPEC.items())):
            raise ValueError('shared recovery contract differs')
        attempts = result['payload_recovery_attempts']
        events = result['payload_contact_events']
        rollbacks = [event for event in events if 'recovery' in event]
        if (not isinstance(attempts, list) or len(attempts) > SPEC['maximum_attempts']
                or len(rollbacks) != len(attempts)):
            raise ValueError('shared recovery attempts and rollback count differ')
        minimum = number(result['grasp_probe_min_object_lift_m'])
        if minimum != SPEC['minimum_object_lift_m']:
            raise ValueError('declared physical probe lift threshold differs')
        probes = result['payload_probe_observations']
        if not isinstance(probes, list) or len(probes) != len(attempts)+1:
            raise ValueError('complete raw physical probe observations missing')
        for i, probe in enumerate(probes):
            passed = i == len(probes)-1
            if type(probe['attempt']) is not int or probe['attempt'] != i or probe['success'] is not passed:
                raise ValueError('raw physical probe attempt or success label differs')
            _probe(probe['measurement'], minimum, passed)
        motions = result['payload_recovery_motion_results']
        expected_steps = ['cartesian_grasp_probe'] + ['cartesian_grasp_recovery_retreat',
            'cartesian_grasp_recovery_reapproach', 'cartesian_grasp_probe']*len(attempts)
        if not isinstance(motions, list) or [m['step'] for m in motions] != expected_steps:
            raise ValueError('complete measured recovery motion result order differs')
        previous_clock, previous_index = 0., -1
        for motion in motions:
            metrics = motion['trajectory_metrics']
            if (type(motion['action_status']) is not int or motion['action_status'] != 4
                    or type(motion['error_code']) is not int or motion['error_code'] != 1
                    or metrics['step'] != motion['step']
                    or not SPEC['minimum_cartesian_fraction'] <= number(metrics['fraction']) <= 1.
                    or motion['contact_phase'] != ('ATTACHED_LIFT' if motion['step'] == 'cartesian_grasp_probe'
                                                   else 'APPROACH_WORLD')):
                raise ValueError('recovery motion result, checked fraction or contact phase differs')
            clock, index = number(motion['completed_monotonic_s']), motion['step_index']
            if type(index) is not int or index <= previous_index or clock <= previous_clock:
                raise ValueError('recovery motion step or clock ordering differs')
            entry = result['steps'][index]
            if entry['step'] != motion['step'] or entry['success'] is not True:
                raise ValueError('raw recovery controller result lacks its successful motion step')
            previous_clock, previous_index = clock, index
        for i, (attempt, event) in enumerate(zip(attempts, rollbacks)):
            if (type(attempt['attempt']) is not int or attempt['attempt'] != i+1
                    or attempt['state'] != ('RECOVERED' if i == len(attempts)-1 else 'RETRY_FAILED')
                    or type(attempt['scene_event_sequence']) is not int
                    or attempt['scene_event_sequence'] != event['sequence']):
                raise ValueError('shared recovery terminal state or scene binding differs')
            _probe(attempt['failed_probe'], minimum, False)
            if attempt['failed_probe'] != probes[i]['measurement']:
                raise ValueError('failed recovery probe differs from raw observation')
            if motions[3*i]['completed_monotonic_s'] > attempt['failed_probe']['evaluated_monotonic_s']:
                raise ValueError('failed probe was evaluated before motion completed')
            if i < len(attempts)-1:
                if attempt['retry_failed_probe'] != attempts[i+1]['failed_probe']:
                    raise ValueError('repeated failed probe identity differs')
            else:
                _probe(attempt['recovered_probe'], minimum, True)
                if attempt['recovered_probe'] != probes[i+1]['measurement']:
                    raise ValueError('recovered probe differs from raw observation')
                if motions[3*i+3]['completed_monotonic_s'] > attempt['recovered_probe']['evaluated_monotonic_s']:
                    raise ValueError('recovered probe was evaluated before motion completed')
            index = attempt['open_result_index']
            if type(index) is not int or index != 2+2*i:
                raise ValueError('recovery open result index differs from the declared hand protocol')
            outcome = result['gripper_execution_results'][index]
            observation = attempt['observation']
            admitted = observation['admission']
            if (observation['state'] != 'ADMITTED' or observation['last_error'] != ''
                    or observation['failure_measurements'] is not None or admission_errors(admitted)
                    or admitted['open_result'] != outcome
                    or observation['opened_monotonic_s'] != number(outcome['completed_monotonic_s'])
                    or admitted['opened_monotonic_s'] != observation['opened_monotonic_s']
                    or not math.isclose(number(observation['elapsed_s']),
                        admitted['admitted_monotonic_s']-admitted['opened_monotonic_s'], abs_tol=.01)
                    or outcome['completed_monotonic_s'] <= attempt['failed_probe']['evaluated_monotonic_s']
                    or unchanged_release_errors(admitted, event['recovery'])):
                raise ValueError('recovery observation or actual open/scene evidence differs')
            obj = event['expected']['world']['collision_objects'][0]
            measured = dict(frame_id='world', **obj['pose'])
            updated, correction = measured_candidate(attempt['candidate_before'], measured, attempt['frame_to_world'])
            if updated != attempt['candidate_after'] or correction != attempt['correction_m']:
                raise ValueError('recovery candidate projection differs on recomputation')
            for key, step in (('retreat_step_index', 'cartesian_grasp_recovery_retreat'),
                              ('reapproach_step_index', 'cartesian_grasp_recovery_reapproach')):
                step_index = attempt[key]
                if type(step_index) is not int or step_index < 0:
                    raise ValueError('recovery motion step index malformed')
                actual = result['steps'][step_index]
                match = re.fullmatch(r'fraction=(\d+\.\d+), executed', actual['reason'])
                if (actual['step'] != step or actual['success'] is not True or match is None
                        or float(match[1]) < SPEC['minimum_cartesian_fraction']):
                    raise ValueError('recovery motion was not fully checked and executed')
            if attempt['retreat_step_index'] >= attempt['reapproach_step_index']:
                raise ValueError('recovery retreat/reapproach order differs')
            if (attempt['retreat_step_index'] != motions[3*i+1]['step_index']
                    or attempt['reapproach_step_index'] != motions[3*i+2]['step_index']
                    or event['recovery_after']['admitted_monotonic_s'] > motions[3*i+1]['completed_monotonic_s']):
                raise ValueError('measured rollback and actual recovery controller motion binding differs')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['Shared payload recovery evidence: '+str(error)]


def disturbance_events(lines):
    events = []
    for line in lines:
        if '[failed_lift_disturbance_injector]' not in line or '{' not in line:
            continue
        try:
            event = json.loads(line[line.index('{'):])
        except json.JSONDecodeError:
            continue
        if isinstance(event, dict) and event.get('state') in ('ARMED', 'APPLIED', 'CLEARED'):
            events.append(event)
    return events


def disturbance_lifecycle_errors(events, profile):
    try:
        spec = disturbance_spec(profile)
        if [event['state'] for event in events] != ['ARMED', 'APPLIED', 'CLEARED']:
            raise ValueError('one complete real wrench injection was not observed')
        for event in events:
            if (any(event.get(key) != value for key, value in spec.items())
                    or event.get('profile', DEFAULT_DISTURBANCE_PROFILE) != profile
                    or type(event.get('trigger_step')) is not str or type(event.get('target')) is not str
                    or not isinstance(event.get('force_n'), list) or len(event['force_n']) != 3
                    or any(type(value) not in (int, float) or not math.isfinite(value) for value in event['force_n'])
                    or any(type(event.get(key)) not in (int, float) or not math.isfinite(event[key])
                           for key in ('delay_s', 'duration_s'))):
                raise ValueError('real wrench parameters differ from the declared fault')
            if any(type(event.get(key)) is not int or event[key] <= 0 for key in ('stamp_ns', 'monotonic_ns')):
                raise ValueError('real wrench clocks are missing')
        for key in ('stamp_ns', 'monotonic_ns'):
            if not events[0][key] < events[1][key] < events[2][key]:
                raise ValueError('real wrench lifecycle clocks reversed')
        if (events[1]['stamp_ns']-events[0]['stamp_ns'] < spec['delay_s']*1e9
                or not spec['duration_s']*1e9 <= events[2]['stamp_ns']-events[1]['stamp_ns']
                    <= (spec['duration_s']+.1)*1e9):
            raise ValueError('real wrench duration/delay differs')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
        return ['Shared recovery physical disturbance: '+str(error)]


def recovery_disturbance_report(lines, result, profile=DEFAULT_DISTURBANCE_PROFILE):
    events = disturbance_events(lines)
    errors = disturbance_lifecycle_errors(events, profile)
    failed_probe = None
    probes = result.get('payload_probe_observations', [])
    try:
        first = probes[0]
        _probe(first['measurement'], SPEC['minimum_object_lift_m'], False)
        if first['attempt'] != 0 or type(first['attempt']) is not int or first['success'] is not False:
            raise ValueError('first raw probe did not fail')
        measurement = first['measurement']
        open_completed=None
        if profile=='probe_down_8n_full_probe_v1' and result.get('payload_recovery_attempts'):
            open_completed=result['gripper_execution_results'][result['payload_recovery_attempts'][0]['open_result_index']]['completed_monotonic_s']
        if errors or disturbance_probe_window_errors(events,measurement,profile,open_completed):
            raise ValueError('bounded wrench was not inside measured failed probe')
        failed_probe = deepcopy(measurement)
    except (ValueError, KeyError, TypeError, AttributeError, IndexError):
        pass
    recovered = bool(failed_probe is not None and result.get('final_state') == 'SUCCESS'
                     and result.get('payload_recovery_attempts') and not recovery_result_errors(result))
    return dict(profile=profile, events=events, injection_errors=errors,
                injection_verified=not errors, measured_failed_lift_observed=failed_probe is not None,
                failed_probe=failed_probe, recovery_completed=recovered,
                pipeline_state=result.get('final_state'),
                failure_reason=result.get('failure_reason'))


def recovery_disturbance_errors(lines, result, profile=DEFAULT_DISTURBANCE_PROFILE):
    events = disturbance_events(lines)
    errors = disturbance_lifecycle_errors(events, profile)
    if errors:
        return errors
    try:
        attempts = result['payload_recovery_attempts']
        if not attempts or recovery_result_errors(result):
            raise ValueError('actual measured failed lift and successful bounded recovery were not observed')
        failed = attempts[0]['failed_probe']
        open_completed=result['gripper_execution_results'][attempts[0]['open_result_index']]['completed_monotonic_s']
        if disturbance_probe_window_errors(events,failed,profile,open_completed):
            raise ValueError('real wrench did not satisfy the declared measured-probe window')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
        return ['Shared recovery physical disturbance: '+str(error)]


def disturbance_probe_window_errors(events,probe,profile,open_completed=None):
    errors=disturbance_lifecycle_errors(events,profile)
    if errors:return errors
    try:
        started=number(probe['started_monotonic_s'])*1e9;evaluated=number(probe['evaluated_monotonic_s'])*1e9
        armed,applied,cleared=[event['monotonic_ns'] for event in events]
        if not started<=armed<applied<cleared:raise ValueError('wrench does not bind original probe start')
        if profile=='probe_down_8n_full_probe_v1':
            if not applied<=evaluated<=cleared:raise ValueError('full-probe command window ended before evaluation')
            if open_completed is not None and not evaluated<cleared<=number(open_completed)*1e9:
                raise ValueError('full-probe wrench did not clear by recovery open completion')
        elif not cleared<=evaluated:raise ValueError('legacy short pulse exceeded original probe window')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['Shared recovery disturbance window: '+str(error)]


def measured_candidate(candidate, measured_world, frame_to_world):
    """Project world measurement into the candidate frame; never assume aligned axes."""
    frame = candidate['object_pose']['frame_id']
    if frame not in ('world', 'panda_link0') or measured_world['frame_id'] != 'world':
        raise ValueError('unsupported measured recovery frame')
    transform = _pose(frame_to_world)
    actual = _pose(measured_world)
    if frame == 'world':
        transform = _pose(dict(position=dict(x=0., y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.)))
    target = relative_pose(transform, actual, frame)
    nominal = _pose(candidate['object_pose'])
    delta = tuple(getattr(target.position, axis)-getattr(nominal.position, axis) for axis in ('x', 'y', 'z'))
    if math.sqrt(sum(value*value for value in delta)) > ADMISSION_SPEC['maximum_reference_translation_m']:
        raise ValueError('measured candidate correction exceeds recovery envelope')
    result = deepcopy(candidate)
    for key in ('pre_grasp_pose', 'grasp_pose', 'lift_pose'):
        if result[key]['frame_id'] != frame:
            raise ValueError('recovery waypoint frames differ')
        checked = _pose(result[key])
        result[key] = PoseSpec(frame, checked.position, checked.orientation).translated(*delta).as_dict()
    result['object_pose'] = target.as_dict()
    grasp = _pose(result['grasp_pose'])
    result['object_in_hand_pose'] = relative_pose(grasp, target, 'panda_hand').as_dict()
    return result, list(delta)


class RecoveryObservation:
    def __init__(self, node, open_result, opened_s, feedback, ready, failed, clock):
        self.node, self.open_result, self.opened_s = node, deepcopy(open_result), opened_s
        self.feedback, self.ready, self.failed, self.clock = feedback, ready, failed, clock
        self.timer, self.finished = None, False
        self.record = dict(state='WAITING', opened_monotonic_s=opened_s, elapsed_s=0.,
                           last_error='', admission=None, failure_measurements=None)

    def refresh(self):
        if not self.node.active:
            raise ValueError('recovery observation belongs to a stopped task')
        return self.node.payload_recovery_measurements.admission(
            self.open_result, self.feedback(), self.opened_s, time.monotonic())

    def stop(self):
        self.finished = True
        if self.timer is not None:
            self.timer.cancel()
            self.node.destroy_timer(self.timer)
            self.timer = None

    def start(self):
        if self.finished or self.timer is not None:
            raise ValueError('recovery observation cannot be restarted')
        self.timer = self.node.create_timer(SPEC['sample_period_s'], self.tick, clock=self.clock)
        self.tick()

    def tick(self):
        if self.finished:
            return
        if not self.node.active:
            self.record['state'] = 'STOPPED'
            self.stop()
            return
        self.record['elapsed_s'] = time.monotonic()-self.opened_s
        if not 0. <= self.record['elapsed_s'] <= SPEC['observation_wall_timeout_s']:
            self.record['state'] = 'FAILED'
            self.record['failure_measurements'] = self.node.payload_recovery_measurements.snapshot()
            self.stop()
            self.failed('measured release observation timed out: ' + self.record['last_error'])
            return
        try:
            report = self.refresh()
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            self.record['last_error'] = str(error)
            return
        self.record.update(state='ADMITTED', admission=deepcopy(report), last_error='')
        self.stop()
        self.ready(report)
