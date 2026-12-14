"""Verify real native probe/rollback evidence, not a completed recovery loop."""
from copy import deepcopy
import math
import json
from pathlib import Path
import subprocess

import yaml

from .payload_recovery import admission_errors, admitted_scene_pose, unchanged_release_errors, pose as measured_pose
from .shared_recovery import probe_measurement
from .execution_scene_readback import snapshot_errors
from .shared_payload_contact import phase_errors, phase_acm, NATIVE_COMMAND_PHASES

POLICY = 'native_measured_lift_probe_v1'
SPEC = dict(policy=POLICY, probe_distance_m=.03, minimum_object_lift_m=.015,
            settle_wall_s=.5, maximum_pose_age_s=.15, maximum_preclose_drift_m=.002,
            admission_sample_period_s=.03, maximum_attempts=0, controller_failure_promoted=False, task_failure_promoted=False,
            reapproach_implemented=False, native_runtime_recovery_completed=False)
NOMINAL = ['open gripper', 'move to pick', 'approach object', 'close gripper',
           'lift object', 'move to place', 'lower object', 'release gripper', 'retreat', 'return home']
MOTIONS = NOMINAL[:4] + ['cartesian_grasp_probe'] + NOMINAL[4:]
FAILED_MOTIONS = MOTIONS[:5] + ['gripper_recovery_open']
FAILURE = 'native measured lift below 0.015 m; rollback verified; reapproach not implemented'
PROJECTION_POLICY = 'moveit_eigen_world_pose_projection_v1'


def projected_world_pose(admission):
    """Use the installed read-only, build-bound library projection, never an epsilon."""
    if admission_errors(admission):
        raise ValueError('native representation input was not admitted')
    try:
        from ament_index_python.packages import get_package_prefix
        binary = Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/recovery_admission_audit'
        completed = subprocess.run([str(binary)], input=json.dumps(admission, allow_nan=False),
                                   text=True, capture_output=True, timeout=5)
        if len(completed.stdout.encode('utf-8')) > 500000:
            raise ValueError('native representation output exceeds bound')
        result = json.loads(completed.stdout)
        if (completed.returncode != 0 or result['valid'] is not True or result['errors'] != []
                or result['scope'] != 'native_recovery_admission_component_v1'
                or result['controller_command'] is not False or result['scene_write'] is not False
                or result['native_runtime_recovery_completed'] is not False
                or result['world_pose_projection_policy'] != PROJECTION_POLICY
                or result['canonical_scene_pose'] != admitted_scene_pose(admission)):
            raise ValueError('native read-only representation oracle differs')
        projected = result['projected_world_scene_pose']
        measured_pose(projected)
        if (projected['frame_id'] != 'world'
                or projected['position'] != result['canonical_scene_pose']['position']):
            raise ValueError('native representation changed world translation or frame')
        return projected
    except (OSError, subprocess.SubprocessError, LookupError, ImportError, TypeError, AttributeError, json.JSONDecodeError) as error:
        raise ValueError('native read-only representation unavailable or malformed') from error


def hand_stages(result):
    if result.get('native_lift_probe_policy') == POLICY and result.get('final_state') == 'FAILED':
        return ['open gripper', 'close gripper', 'gripper_recovery_open']
    return ['open gripper', 'close gripper', 'release gripper']


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('native probe number missing or nonfinite')
    return value


def clock_alignment_errors(result):
    try:
        if result['native_recovery_clock_alignment_policy'] != 'immutable_clock_catchup_v1':
            raise ValueError('clock-aligned producer policy missing')
        records = result['native_recovery_clock_waits']
        if not isinstance(records, list) or len(records) > 128:
            raise ValueError('clock diagnostic count differs')
        for entry in records:
            stamp, initial, accepted, received, completed, waited = (
                number(entry[key]) for key in ('stamp_s', 'initial_ros_s', 'accepted_ros_s',
                                               'received_wall_s', 'accepted_wall_s', 'wait_wall_s'))
            if (not 0 < stamp <= accepted or initial <= 0 or accepted-stamp > .15
                    or not 0 <= completed-received <= .15 or not .001 < waited <= .15
                    or entry['message_modified'] is not False):
                raise ValueError('clock sample changed its stamp, accepted future/stale data or exceeded receipt bound')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['native recovery clock alignment: '+str(error)]


def readback_errors(result, failed=False, pending=False, source_failed=False):
    try:
        if (result['native_lift_probe_policy'] != POLICY or result['native_lift_probe_contract'] != SPEC
                or any(type(result['native_lift_probe_contract'][k]) is not type(v) for k, v in SPEC.items())):
            raise ValueError('native lift probe contract differs')
        state = 'FAILED' if failed else 'SUCCESS'
        expected = FAILED_MOTIONS if failed else MOTIONS
        if (result['final_state'] != state or result['execute_task_requested'] is not True
                or result['execution_performed'] is not True or result['physical_execution_verified'] is not False
                or result['controller_stop_unconfirmed'] is not False or result['controller_cancellations'] != []
                or result['payload_contact_policy'] != 'shared_payload_contacts_v1'
                or result['verify_execution_scene'] is not True
                or result['executed_stage_names'] != expected or result['stage_names'] != MOTIONS
                or result['executed_home_verified'] is not (not failed)):
            raise ValueError('native probe execution scope or command continuation differs')
        events = result['execution_events']
        commands = [e for e in events if e.get('event') == 'controller_command']
        if [e['stage'] for e in commands] != expected:
            raise ValueError('native probe ordered controller evidence differs')
        phases = dict(NATIVE_COMMAND_PHASES, cartesian_grasp_probe='ATTACHED_LIFT', gripper_recovery_open='ATTACHED_LIFT')
        for guard in (e for e in events if e.get('event') == 'execution_scene_readback'):
            if guard.get('checkpoint') == 'before_command':
                phase = phases.get(guard['stage'])
                if (guard.get('payload_contact_phase') != phase
                        or any(phase_errors(yaml.safe_load(guard[k]), phase) for k in ('expected_yaml', 'observed_yaml'))):
                    raise ValueError('native probe command collision phase differs')
        guards = [e['stage'] for e in events if e.get('event') == 'execution_scene_readback' and e.get('checkpoint') == 'before_command']
        endpoints = [e for e in events if e.get('event') == 'measured_endpoint']
        arm_results = [e for e in events if e.get('event') == 'arm_controller_result']
        arm_stages = [s for s in expected if s not in hand_stages(result)]
        if (guards != expected or [e['stage'] for e in endpoints] != expected
                or any(len(e['positions']) != 9 or any(number(v) != v for v in e['positions']) for e in endpoints)
                or [e['stage'] for e in arm_results] != arm_stages
                or any(type(e['action_status']) is not int or e['action_status'] != 4
                       or type(e['error_code']) is not int or e['error_code'] != 1 for e in arm_results)):
            raise ValueError('native probe strict arm terminals, guards or measured endpoints differ')
        drift = result['native_preclose_drift']
        sample = drift['sample']
        measured_pose(sample['pose'])
        measured_pose(drift['reference'])
        checked = number(drift['checked_monotonic_s'])
        if (sample['pose']['frame_id'] != 'world' or drift['reference']['frame_id'] != 'world'
                or type(sample['sequence']) is not int or sample['sequence'] <= 0):
            raise ValueError('native drift frame differs')
        delta = math.dist([number(sample['pose']['position'][k]) for k in ('x', 'y', 'z')],
                          [number(drift['reference']['position'][k]) for k in ('x', 'y', 'z')])
        if (drift['valid'] is not True or not math.isclose(number(drift['drift_m']), delta, rel_tol=0., abs_tol=1e-15) or delta > .002
                or not 0. <= checked-number(sample['received_monotonic_s']) <= .15):
            raise ValueError('native preclose drift or receipt freshness differs')
        probes = result['native_payload_probe_observations']
        if not isinstance(probes, list) or len(probes) != 1:
            raise ValueError('one measured native probe required at this no-retry boundary')
        probe = probes[0]
        raw = probe_measurement(probe['initial_sample'], probe['current_sample'],
                                probe['started_monotonic_s'], probe['evaluated_monotonic_s'], .015)
        delta = raw['current_z'] - raw['initial_z']
        if (number(probe['minimum_lift_m']) != .015 or number(probe['delta_m']) != delta or probe['success'] is not (not failed)
                or (delta >= .015) is not (not failed)
                or not raw['started_monotonic_s'] < number(probe['motion_completed_monotonic_s'])
                or raw['evaluated_monotonic_s']-probe['motion_completed_monotonic_s'] < .5):
            raise ValueError('native lift outcome or post-motion settling differs from raw observations')
        if not failed:
            if result['native_recovery_rollback'] is not None:
                raise ValueError('normal native probe unexpectedly changed ownership')
            return []
        if source_failed:
            if (pending or result.get('native_source_fault_profile') not in (
                    'source_absent_v1', 'source_timeout_v1', 'source_diff_v1', 'source_acm_v1')
                    or result.get('native_source_failure_handled') is not True
                    or result['native_recovery_rollback'] != {'state': 'SOURCE_REJECTED', 'verified': False}
                    or result['execution_stage'] != 'gripper_recovery_open'):
                raise ValueError('source rejection is not the scoped stopped pre-rollback boundary')
            return []
        failure = FAILURE
        if pending:
            if (result.get('native_recovery_policy') != 'native_failed_lift_recovery_v1'
                    or type(result.get('native_recovery_attempt')) is not int or result['native_recovery_attempt'] != 0):
                raise ValueError('pending recovery is not the bounded first-attempt checkpoint')
            failure = 'native measured lift below 0.015 m; rollback verified; recovery pending'
        if result['failure_reason'] != failure or result['execution_stage'] != 'native recovery rollback':
            raise ValueError('failed lift was promoted or task continued after rollback')
        rollback = result['native_recovery_rollback']
        if (rollback['state'] != 'ROLLED_BACK' or rollback['verified'] is not True
                or rollback['reapproach_implemented'] is not False or rollback['source_components'] != 1023
                or type(rollback['source_components']) is not int or not 0. <= number(rollback['source_wall_s']) <= 2.05):
            raise ValueError('native rollback scope or authoritative source differs')
        admitted, before, after = (rollback[k] for k in ('admission', 'before_apply', 'after_apply'))
        if (admission_errors(admitted) or unchanged_release_errors(admitted, before)
                or unchanged_release_errors(admitted, after)
                or admitted['opened_monotonic_s'] <= raw['evaluated_monotonic_s']):
            raise ValueError('native rollback raw post-open admission differs')
        source = yaml.safe_load(rollback['source_yaml'])
        desired = yaml.safe_load(rollback['expected_yaml'])
        if phase_errors(source, 'ATTACHED_LIFT') or phase_errors(desired, 'READY_WORLD'):
            raise ValueError('native rollback payload contact policy differs')
        obj = desired['world']['collision_objects'][0]
        merged = deepcopy(source)
        merged['robot_state']['attached_collision_objects'] = []
        merged['world']['collision_objects'] = [deepcopy(obj)]
        merged['allowed_collision_matrix'] = phase_acm(source['allowed_collision_matrix'], 'READY_WORLD')
        if snapshot_errors(merged, desired):
            raise ValueError('native rollback changed geometry/ACM beyond declared ownership and phase')
        pose = admitted_scene_pose(admitted)
        if 'representation' in rollback:
            representation = rollback['representation']
            if (representation['policy'] != PROJECTION_POLICY or representation['canonical_pose'] != pose
                    or representation['projected_pose'] != projected_world_pose(admitted)):
                raise ValueError('native admitted-to-MoveIt representation proof differs')
            pose = representation['projected_pose']
        if (obj['header']['frame_id'] != 'world' or obj['pose'] != {
                'position': pose['position'], 'orientation': pose['orientation']}):
            raise ValueError('native rollback object does not exactly bind admitted scene pose')
        reads = [e for e in events if e.get('event') == 'execution_scene_readback'
                 and e.get('sequence') == rollback['readback_sequence']]
        if (len(reads) != 1 or reads[0]['stage'] != 'native recovery rollback'
                or reads[0]['checkpoint'] != 'after_apply' or reads[0]['match'] is not True
                or reads[0]['errors'] != [] or reads[0]['payload_contact_phase'] != 'READY_WORLD'
                or snapshot_errors(desired, yaml.safe_load(reads[0]['expected_yaml']))
                or snapshot_errors(desired, yaml.safe_load(reads[0]['observed_yaml']))):
            raise ValueError('native acknowledged rollback lacks bound independent scene readback')
        open_results = [e for e in events if e.get('event') == 'hand_controller_result'
                        and e.get('stage') == 'gripper_recovery_open']
        if len(open_results) != 1 or any(open_results[0][k] != admitted['open_result'][k]
                                       for k in ('action_status', 'error_code')):
            raise ValueError('native admitted open differs from actual controller terminal')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError, yaml.YAMLError) as error:
        return ['native physical probe/rollback evidence: '+str(error)]


STOP_SPEC = dict(window_s=1., maximum_window_s=2., maximum_receipt_age_s=.5,
                 arm_speed_limit_rad_s=.02, finger_speed_limit_m_s=.002,
                 arm_displacement_limit_rad=.001, finger_displacement_limit_m=.0001)
JOINT_NAMES = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']


def stationarity_errors(report, terminal):
    try:
        if (report['spec'] != STOP_SPEC
                or any(type(report['spec'][k]) is not type(v) for k, v in STOP_SPEC.items())
                or report['joint_names'] != JOINT_NAMES or report['execution_modified'] is not False
                or report['terminal_state'] != terminal['final_state'] or report['reason'] != terminal['failure_reason']
                or not 1. <= number(report['elapsed_s']) <= 2.
                or not 0. <= number(report['latest_receipt_age_s']) <= .5):
            raise ValueError('post-rollback stationarity scope or window differs')
        samples = report['samples']
        if not isinstance(samples, list) or not 8 <= len(samples) <= 21:
            raise ValueError('post-rollback stationary sample count differs')
        for sample in samples:
            if (type(sample['stamp_ns']) is not int or sample['stamp_ns'] <= 0
                    or not 0. <= number(sample['header_age_s']) <= .5
                    or not 0. <= number(sample['elapsed_s']) <= report['elapsed_s']
                    or any(not isinstance(sample[k], list) or len(sample[k]) != 9 for k in ('positions', 'velocities'))):
                raise ValueError('post-rollback feedback malformed, stale or pre-terminal')
            for value in sample['positions'] + sample['velocities']: number(value)
        if any(a['elapsed_s'] >= b['elapsed_s'] or a['stamp_ns'] >= b['stamp_ns'] for a, b in zip(samples, samples[1:])):
            raise ValueError('post-rollback stationary clocks repeat or reverse')
        tail = samples[-3:]
        if tail[-1]['elapsed_s'] - tail[0]['elapsed_s'] < .2:
            raise ValueError('post-rollback stationary tail is too short')
        for index in range(9):
            if (max(abs(s['velocities'][index]) for s in tail) > (.02 if index < 7 else .002)
                    or max(s['positions'][index] for s in tail)-min(s['positions'][index] for s in tail) > (.001 if index < 7 else .0001)):
                raise ValueError('post-rollback robot is still moving')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['native independent rollback stationarity: '+str(error)]


class RollbackStationarityObserver:
    def __init__(self):
        self.terminal, self.started, self.latest, self.samples, self.report = None, None, None, [], None

    def on_result(self, terminal, now):
        if self.started is None:
            self.terminal, self.started = deepcopy(terminal), now

    def on_joint(self, message, now, ros_now):
        if self.started is None or self.report is not None or self.latest is not None and now-self.latest < .1:
            return
        self.latest = now
        names = JOINT_NAMES
        stamp = message.header.stamp.sec*1000000000 + message.header.stamp.nanosec
        complete = len(message.name) == len(message.position) == len(message.velocity) == len(set(message.name)) and set(names).issubset(message.name)
        pairs = dict(zip(message.name, zip(message.position, message.velocity)))
        def finite_or_none(value):
            return value if type(value) in (int, float) and math.isfinite(value) else None
        self.samples.append(dict(stamp_ns=stamp, elapsed_s=now-self.started, header_age_s=ros_now-stamp*1e-9,
                                 positions=[finite_or_none(pairs[n][0]) for n in names] if complete else [],
                                 velocities=[finite_or_none(pairs[n][1]) for n in names] if complete else []))

    def tick(self, now):
        if self.report is None and self.started is not None and now-self.started >= 1.:
            self.report = self.finish(now)
        return self.report

    def finish(self, now):
        if self.report is not None: return self.report
        report = dict(spec=deepcopy(STOP_SPEC), joint_names=list(JOINT_NAMES), execution_modified=False,
                      terminal_state=(self.terminal or {}).get('final_state'), reason=(self.terminal or {}).get('failure_reason'),
                      elapsed_s=None if self.started is None else now-self.started,
                      latest_receipt_age_s=None if self.latest is None else now-self.latest, samples=deepcopy(self.samples))
        report['errors'] = stationarity_errors(report, self.terminal or {})
        report['final_state'] = 'FAILED' if report['errors'] else 'SUCCESS'
        return report
