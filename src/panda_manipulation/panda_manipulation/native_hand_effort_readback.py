"""Replay the native bounded-hand archive without a running ROS graph."""
import os
from pathlib import Path
import re
from types import SimpleNamespace as Fields

from . import bounded_hand_effort as effort, hand_effort_observation as observe
from .hand_effort_runtime import POLICY
from .shared_hand_execution import endpoint_errors, finite

TARGETS = {'open gripper': .035, 'close gripper': .024,
           'release gripper': .035, 'gripper_recovery_open': .035}


def runtime_maps(lines, installed):
    """Check that the direct Gazebo child loaded the pinned controller and PID."""
    from .sensor_runtime import SensorRuntimePending
    paths = {role: Path(name) for role, name in installed['library_paths'].items()}
    stems = {path.name.split('.so', 1)[0]: role for role, path in paths.items()}
    found = {}
    for line in lines:
        fields = line.split(None, 5)
        if len(fields) != 6:
            continue
        name = fields[5]
        stem = Path(name.removesuffix(' (deleted)')).name.split('.so', 1)[0]
        if stem not in stems:
            continue
        role = stems[stem]
        path = paths[role]
        if name.endswith(' (deleted)') or Path(name).resolve(strict=True) != path:
            raise ValueError('Gazebo mapped unexpected bounded hand library: ' + name)
        identity = path.stat()
        major, minor = (int(v, 16) for v in fields[3].split(':'))
        if (os.makedev(major, minor), int(fields[4])) != (identity.st_dev, identity.st_ino):
            raise ValueError('bounded hand mapped library inode differs: ' + name)
        found[role] = dict(path=str(path), sha256=installed['files_sha256'][str(path)],
                           device=identity.st_dev, inode=identity.st_ino)
    if found.keys() != paths.keys():
        raise SensorRuntimePending('bounded hand controller or PID library not yet mapped')
    return found


def _sample(row, terminal):
    stamp, received, now = (row[k] for k in ('stamp_ns', 'received_steady_ns', 'observed_steady_ns'))
    if any(type(value) is not int for value in (stamp, received, now)) or not terminal <= received <= now:
        raise ValueError('hold sample receipt does not follow the action terminal')
    sec, nanosec = divmod(stamp, 1000000000)

    def point(prefix):
        return Fields(positions=row[prefix + '_positions_m'],
                      velocities=row[prefix + '_velocities_m_s'], effort=[])

    msg = Fields(header=Fields(stamp=Fields(sec=sec, nanosec=nanosec)), joint_names=effort.JOINTS,
                 reference=point('reference'), feedback=point('feedback'), error=point('error'),
                 output=Fields(effort=row['commanded_output_effort_n']))
    return observe.sample(msg, row['observed_ros_ns'], (now - received) * 1e-9, (now - terminal) * 1e-9)


def verify_hold_interruption(result):
    """Explain an observed refusal; this cannot promote a failed task."""
    runtime = result['native_bounded_hand_runtime']
    refusal = runtime['hold_interruption']
    token, terminal = refusal['goal_uuid_hex'], refusal['terminal_steady_ns']
    stage = result['execution_stage']
    target, ff = refusal['target_m'], refusal['feedforward_n']
    events = [e for e in result['execution_events'] if e['event'] == 'hand_controller_result'
              and e.get('goal_uuid_hex') == token]
    if (result['final_state'] != 'FAILED' or result['reason'] != 'bounded hand terminal hold was interrupted'
            or runtime['restoration_verified'] is not False or len(events) != 1
            or events[0]['stage'] != stage or events[0]['action_status'] != 4 or events[0]['error_code'] != 0
            or target != TARGETS[stage] or ff != (-3. if target == .024 else 0.)):
        raise ValueError('hold interruption does not bind exactly one successful native action before refusal')
    count = refusal['accepted_samples']
    if type(count) is not int or not 1 <= count <= 4096 or type(terminal) is not int or terminal <= 0:
        raise ValueError('hold interruption clock or accepted prefix length invalid')
    first, previous, rejected = (_sample(refusal[k], terminal) for k in ('first', 'previous', 'rejected'))
    if (not refusal['terminal_ros_ns'] <= first['stamp_ns'] <= previous['stamp_ns'] < rejected['stamp_ns']
            or (first['stamp_ns'] == previous['stamp_ns']) != (count == 1)
            or not first['observed_monotonic_s'] <= previous['observed_monotonic_s']
                < rejected['observed_monotonic_s'] <= 5.):
        raise ValueError('hold interruption is not after the qualifying samples and within the original deadline')

    limits = [('reference_positions_m', target, 1e-9), ('reference_velocities_m_s', 0., 1e-8),
              ('feedback_positions_m', target, .004), ('feedback_velocities_m_s', 0., .002),
              ('reconstructed_feedforward_n', ff, 1e-6)]

    def violations(row):
        return [[i for i, (k, expected, limit) in enumerate(limits) if abs(row[k][j] - expected) > limit]
                for j in range(2)]

    bad = violations(rejected)
    if (any(violations(first)) or any(violations(previous))
            or refusal['violation_masks'] != [sum(1 << i for i in fields) for fields in bad]
            or not (any(bad) or count == 4096)):
        raise ValueError('replayed release hold interruption does not match the raw values')
    return dict(stage=stage, goal_uuid_hex=token, qualifying_sample_count=count,
                feedback_speed_m_s=rejected['feedback_velocities_m_s'],
                feedforward_n=rejected['reconstructed_feedforward_n'],
                violated_fields=[[limits[i][0] for i in fields] for fields in bad],
                capacity_exhausted=count == 4096, failure_promoted=False)


def _verify_first_open_clock_alignment(runtime, reserved_ns, dispatched_ns):
    if 'first_open_clock_alignment' not in runtime:
        return
    window = 150_000_000
    report = runtime['first_open_clock_alignment']
    if (not isinstance(report, dict) or set(report) != {'window_ns', 'quarantined', 'replacement', 'admitted'}
            or type(report['window_ns']) is not int or report['window_ns'] != window
            or runtime.get('timing_rejection') is not None):
        raise ValueError('first-open clock alignment evidence differs')

    def clocks(name):
        row = report[name]
        fields = ('stamp_ns', 'observed_ros_ns', 'received_steady_ns', 'observed_steady_ns')
        if (not isinstance(row, dict) or set(row) != set(fields)
                or any(type(value) is not int or not 0 < value < 2**63 for value in row.values())):
            raise ValueError('first-open clock alignment receipt malformed')
        return tuple(row[key] for key in fields)

    qs, qr, qw, qo = clocks('quarantined')
    rs, rr, rw, ro = clocks('replacement')
    ads, adr, adw, ado = clocks('admitted')
    if not (
        reserved_ns <= qo and 0 < qs - qr <= window and 0 <= qo - qw <= window
        and qs < rs <= ads and qr <= rr <= adr
        and qo < rw <= ro <= ado <= dispatched_ns and rw <= adw <= ado
        and (rs == ads) == (rw == adw)
        and 0 <= rr - rs <= 500_000_000 and 0 <= adr - ads <= 500_000_000
        and 0 <= ro - rw <= 500_000_000 and 0 <= ado - adw <= 500_000_000
        and ado - qo < window
    ):
        raise ValueError('first-open clock alignment lacks fresh bounded replacement evidence')


def readback_errors(result,*,initial_open_stop=False):
    try:
        runtime = result['native_bounded_hand_runtime']
        waveform=runtime.get('release_waveform',effort.LINEAR_RELEASE)
        if waveform not in effort.RELEASE_WAVEFORMS:raise ValueError('unknown native release waveform')
        if initial_open_stop and not (result.get('native_arm_cancel_probe') is True
                and result.get('final_state')=='FAILED' and result.get('controller_stop_unconfirmed') is False
                and waveform==effort.QUINTIC_RELEASE):
            raise ValueError('bounded initial-open evidence requires the canceled arm probe')
        if (result['gripper_execution_policy'] != POLICY or runtime['policy'] != POLICY
                or runtime['reservation_applied'] is not True or runtime['restoration_verified'] is not (not initial_open_stop)
                or runtime['contact_force_measured'] is not False or runtime['holding_feedforward_n'] != 0.
                or runtime.get('hold_interruption') is not None):
            raise ValueError('bounded hand identity, reservation or zero-effort restoration missing')
        events = runtime['events']
        kinds = [e['kind'] for e in events]
        times = [e['steady_ns'] for e in events]
        if (not all(type(t) is int and t > 0 for t in times)
                or any(a > b for a, b in zip(times, times[1:]))):
            raise ValueError('runtime event order differs')
        prefix = ['controller_identity_verified', 'original_parameters_verified', 'reservation_acknowledged',
                  'reserved_parameters_verified', 'reserved_and_verified']
        suffix = ['controller_identity_verified', 'reserved_parameters_verified', 'restoration_acknowledged',
                  'original_parameters_verified', 'restored_after_zero']
        if initial_open_stop:suffix=['reservation_retained_for_arm_stop']
        action = ['hand_command_dispatched', 'hand_command_acknowledged', 'post_terminal_hold_verified']
        holds = runtime['holds']
        expected = prefix + action + (['controller_identity_verified', 'reserved_parameters_verified'] + action) * (
            len(holds) - 1) + suffix
        if not ((len(holds)==1 if initial_open_stop else 3<=len(holds)<=9) and kinds==expected):
            raise ValueError('runtime lifecycle does not exactly bind reservation, action holds and restoration')
        _verify_first_open_clock_alignment(runtime, times[len(prefix)-1], times[len(prefix)])

        rows = [[] for _ in range(4)]
        stages = {'hand_path_audit': 0, 'controller_command': 1,
                  'hand_controller_result': 2, 'measured_endpoint': 3}
        order = []
        for e in result['execution_events']:
            event = e['event']
            if event in stages and (e.get('stage') in TARGETS or event in ('hand_path_audit', 'hand_controller_result')):
                slot = stages[event]
                rows[slot].append(e)
                order.append(slot)
        if order != [0, 1, 2, 3] * len(holds):
            raise ValueError('expected a path audit, dispatch, acknowledged result and endpoint per hold')
        names = [command['stage'] for command in rows[1]]
        expected_names=(names==['open gripper'] if initial_open_stop else
            names[:2]==['open gripper','close gripper'] and names[-1]=='release gripper'
            and names[2:-1]==['gripper_recovery_open','close gripper']*((len(names)-3)//2))
        if not expected_names:
            raise ValueError('unexpected task hand stage sequence')
        seen, previous_ff, highest = set(), 0., 0.
        timeline = {kind: [t for k, t in zip(kinds, times) if k == kind] for kind in action}
        for i, (audit, command, outcome, endpoint, hold) in enumerate(zip(*rows, holds)):
            stage, target = names[i], TARGETS[names[i]]
            token = outcome['goal_uuid_hex']
            if (any(e['stage'] != stage for e in (audit, outcome, endpoint))
                    or not re.fullmatch(r'[0-9a-f]{32}', token) or token == '0' * 32 or token in seen
                    or hold['goal_uuid_hex'] != token or outcome['action_status'] != 4 or outcome['error_code'] != 0
                    or hold['target_m'] != target or command['execution_policy'] != POLICY):
                raise ValueError('acknowledged action UUID, stage, result or target differs')
            seen.add(token)
            measured = command['measured_positions']
            velocities = command['measured_velocities']
            if (not finite(measured, 9) or endpoint_errors(endpoint, target)
                    or any(not finite(row, 9) or any(abs(v) > (.02 if j < 7 else .002)
                           for j, v in enumerate(row)) for row in (velocities, endpoint['velocities']))
                    or any(not effort.finite(row[k]) or not 0 <= row[k] <= .5
                           for row in (command, endpoint) for k in ('header_age_s', 'receipt_age_s'))):
                raise ValueError('hand command or endpoint feedback is missing, moving or stale')
            ref = command['points'][0]['positions']
            goal = effort.command(measured[-2:], target, previous_ff, previous_reference=ref,
                quintic_release=waveform==effort.QUINTIC_RELEASE and stage=='release gripper')
            samples = effort.audit_reference_samples(measured, ref, target)
            captured = audit['samples']
            if (any(command[k] != value for k, value in goal.items())
                    or audit['collision_policy_modified'] is not False or audit['measured_positions'] != measured
                    or audit['target'] != target or audit['validated_samples'] != len(samples)
                    or len(captured) != len(samples) or any(not finite(row, 9) or
                        any(abs(a - b) > 1e-12 for a, b in zip(row, q)) for row, q in zip(captured, samples))):
                raise ValueError('hand command, tolerances or measured/reference collision envelope differs')
            terminal = hold['terminal_steady_ns']
            verified = timeline[action[2]][i]
            raw = hold['samples']
            if (type(terminal) is not int or not 10 <= len(raw) <= 4096
                    or not timeline[action[0]][i] <= timeline[action[1]][i] <= terminal <= verified
                    or verified - terminal > 5000000000 or raw[-1]['observed_steady_ns'] > verified):
                raise ValueError('hold terminal timing or original endpoint budget differs')
            values = [_sample(row, terminal) for row in raw]
            previous_ff = -3. if target == .024 else 0.
            errors = observe.hold_errors(values, target, hold['feedforward_n'],
                                        terminal_ros_ns=hold['terminal_ros_ns'], terminal_monotonic_s=0.)
            if hold['feedforward_n'] != previous_ff or errors:
                raise ValueError('; '.join(errors) or 'hold effort differs from commanded target')
            highest = max(highest, *(abs(v) for row in values for v in row['commanded_output_effort_n']))
        if (not effort.finite(runtime['maximum_command_output_n'])
                or not highest <= runtime['maximum_command_output_n'] <= 20.000001):
            raise ValueError('maximum observed controller output differs')
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, OverflowError) as error:
        return ['Native bounded hand evidence: ' + str(error)]
    return []
