"""Opt-in physical hand waveform and strict result contract, not full task parity."""
from math import ceil, isfinite


POLICY = 'shared_hand_execution_v1'
JOINTS = ['panda_finger_joint1', 'panda_finger_joint2']
ARM_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
SPEC = dict(policy=POLICY, start_time_s=.1, end_time_s=2.1,
            snapshot_wait_s=10.,
            goal_time_tolerance_s=4., result_wall_timeout_s=15.,
            endpoint_wait_s=5., maximum_feedback_age_s=.5,
            endpoint_tolerance_m=.004, path_position_tolerance_m=.04,
            stopped_velocity_tolerance_m_s=.02, audit_step_m=.001,
            audit_wall_timeout_s=5., action_failure_promoted=False,
            hand_goal_retries=0, collision_policy_modified=False)


def finite(values, count):
    return (isinstance(values, list) and len(values) == count and
            all(type(v) in (int, float) and isfinite(v) for v in values))


def validate_feedback_clock(policy, use_sim_time):
    if policy in (POLICY,'shared_hand_effort_execution_v2') and use_sim_time is not True:
        raise ValueError('shared hand simulation feedback requires use_sim_time=true')


def command(start, target):
    if (not finite(start, 2) or any(not 0. <= v <= .040001 for v in start)
            or type(target) not in (int, float) or target not in (.035, .024)):
        raise ValueError('shared hand command has invalid measured start or target')
    tolerance = lambda position, velocity: [dict(name=name, position=position, velocity=velocity,
                                                acceleration=0.) for name in JOINTS]
    return dict(joint_names=JOINTS[:], points=[dict(positions=start[:], velocities=[], accelerations=[],
                                                  effort=[], time_from_start_s=.1),
                                             dict(positions=[target, target], velocities=[], accelerations=[],
                                                  effort=[], time_from_start_s=2.1)],
                goal_time_tolerance_s=4., path_tolerance=tolerance(.04, 0.),
                goal_tolerance=tolerance(.004, .02))


class FeedbackAdmissionError(ValueError):
    def __init__(self, evidence):
        super().__init__('shared hand requires complete fresh joint feedback')
        self.evidence = evidence


def feedback_input_errors(evidence):
    errors = []
    names = evidence['joint_names']
    if len(names) != evidence['position_count'] or len(names) != evidence['velocity_count']:
        errors.append('incomplete_joint_arrays')
    if len(set(names)) != len(names):
        errors.append('duplicate_joint_names')
    if not set(ARM_JOINTS + JOINTS).issubset(names):
        errors.append('missing_required_joints')
    receipt = evidence['receipt_age_s']
    if receipt is None or not 0. <= receipt <= .5:
        errors.append('invalid_receipt_age')
    now = evidence['ros_now_s']
    sec, nanosec = evidence['stamp_sec'], evidence['stamp_nanosec']
    stamp = sec + nanosec * 1e-9
    if now is None or now <= 0.:
        errors.append('invalid_ros_clock')
    if sec < 0 or not 0 <= nanosec < 1000000000 or stamp <= 0.:
        errors.append('invalid_header_stamp')
    if now is not None:
        if now < stamp:
            errors.append('header_ahead_of_ros_clock')
        elif now - stamp > .5:
            errors.append('stale_header')
    return errors


def _feedback_snapshot(message, now_s, receipt_age_s, stationary):
    names, positions, velocities = list(message.name), list(message.position), list(message.velocity)
    required = ARM_JOINTS + JOINTS
    stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    header_age_s = now_s - stamp_s
    if (len(names) != len(positions) or len(names) != len(velocities)
            or len(set(names)) != len(names) or not set(required).issubset(names)
            or type(receipt_age_s) not in (int, float) or not isfinite(receipt_age_s)
            or not 0. <= receipt_age_s <= .5 or not isfinite(now_s) or now_s <= 0.
            or message.header.stamp.sec < 0 or not 0 <= message.header.stamp.nanosec < 1000000000
            or stamp_s <= 0. or not 0. <= header_age_s <= .5):
        evidence = dict(joint_names=names, position_count=len(positions), velocity_count=len(velocities),
                        stamp_sec=message.header.stamp.sec, stamp_nanosec=message.header.stamp.nanosec,
                        ros_now_s=now_s if isfinite(now_s) else None,
                        receipt_age_s=receipt_age_s if type(receipt_age_s) in (int, float)
                        and isfinite(receipt_age_s) else None)
        raise FeedbackAdmissionError(dict(evidence, errors=feedback_input_errors(evidence)))
    by_name = dict(zip(names, zip(positions, velocities)))
    selected = [by_name[name] for name in required]
    for i, (p, v) in enumerate(selected):
        position_finite = type(p) in (int, float) and isfinite(p)
        velocity_finite = type(v) in (int, float) and isfinite(v)
        speed_limit = .02 if i < 7 else .002
        if not position_finite or not velocity_finite or stationary and abs(v) > speed_limit:
            raise ValueError(
                'shared hand feedback is nonfinite or moving: '
                f'joint={required[i]}, position={p!r}, velocity={v!r}, '
                f'speed_limit={speed_limit!r}, position_finite={position_finite}, '
                f'velocity_finite={velocity_finite}, stamp_ns='
                f'{message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec}')
    return dict(joint_names=required, positions=[float(p) for p, _ in selected],
                velocities=[float(v) for _, v in selected], header_age_s=header_age_s,
                receipt_age_s=receipt_age_s,
                stamp_ns=message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec)


def measured_feedback(message, now_s, receipt_age_s):
    return _feedback_snapshot(message, now_s, receipt_age_s, True)


def settling_motion_feedback(message, now_s, receipt_age_s):
    """Observation only: retain finite velocities; never use for command admission."""
    value = _feedback_snapshot(message, now_s, receipt_age_s, False)
    if abs(value['positions'][7]-value['positions'][8]) > .001:
        raise ValueError('settling observation fingers are not symmetric')
    return value


def audit_samples(positions, target):
    if not finite(positions, 9):
        raise ValueError('shared hand audit requires nine measured joints')
    command(positions[-2:], target)
    intervals = max(1, ceil(max(abs(target - p) for p in positions[-2:]) / .001))
    return [positions[:7] + [p + (target - p) * i / intervals for p in positions[-2:]]
            for i in range(intervals + 1)]


def endpoint_errors(feedback, target):
    positions = feedback.get('positions')
    if (not finite(positions, 9) or any(abs(p - target) > .004 for p in positions[-2:])):
        return ['shared hand measured endpoint differs from target']
    return []


def recovery_stages(result):
    policy = result.get('payload_recovery_policy', 'none')
    nominal = ['gripper_open', 'gripper_closed', 'gripper_open']
    if policy == 'none':
        return nominal
    if policy != 'shared_failed_lift_recovery_v1':
        raise ValueError('unsupported shared recovery hand protocol')
    attempts = result['payload_recovery_attempts']
    if not isinstance(attempts, list) or not 0 <= len(attempts) <= 2:
        raise ValueError('recovery hand attempts are missing or unbounded')
    return nominal[:2] + ['gripper_recovery_open', 'gripper_closed'] * len(attempts) + nominal[-1:]


def readback_errors(result, native=False, scope='full_task'):
    """Check actual goals and measured controller results, not just a policy label."""
    if result.get('gripper_execution_policy', 'legacy') == 'legacy':
        return [] if scope=='full_task' else ['initial-open scope requires the strict shared hand policy']
    try:
        if scope not in ('full_task','initial_open','stopped_prefix_hold'):
            raise ValueError('unsupported hand evidence scope')
        if scope=='stopped_prefix_hold' and not (not native and result.get('stopped_prefix_sha256')
                and result['final_state']=='FAILED' and result['calibrated_suffix_audit'].get('stopped_prefix_probe')):
            raise ValueError('held hand scope requires a reached stopped-prefix probe')
        if (result['gripper_execution_policy'] != POLICY or result['shared_hand_execution_contract'] != SPEC):
            raise ValueError('shared hand execution specification differs')
        for name, value in SPEC.items():
            actual = result['shared_hand_execution_contract'][name]
            if type(value) in (int, bool, str) and type(actual) is not type(value):
                raise ValueError('shared hand execution specification type differs')
            if type(value) is float and type(actual) not in (int, float):
                raise ValueError('shared hand execution numeric specification type differs')
        if native:
            native_stages = ['open gripper', 'close gripper', 'release gripper']
            if scope=='initial_open':native_stages=['open gripper']
            elif (result.get('native_lift_probe_policy') == 'native_measured_lift_probe_v1'
                    and result.get('final_state') == 'FAILED'):
                native_stages = ['open gripper', 'close gripper', 'gripper_recovery_open']
            commands = [e for e in result['execution_events'] if e.get('event') == 'controller_command'
                        and e.get('stage') in native_stages]
            results = [e for e in result['execution_events'] if e.get('event') == 'hand_controller_result']
            endpoints = [e for e in result['execution_events'] if e.get('event') == 'measured_endpoint'
                         and e.get('stage') in native_stages]
            audits = [e for e in result['execution_events'] if e.get('event') == 'hand_path_audit']
            stages, status = ['open gripper', 'close gripper', 'release gripper'], 4
            stages = native_stages
        else:
            commands = result['gripper_command_history']
            results = result['gripper_execution_results']
            endpoints = [e.get('measured_feedback', {}) for e in results]
            audits = [e['path_audit'] for e in commands]
            stages, status = (['gripper_open'] if scope=='initial_open' else recovery_stages(result)), 4
            if scope=='stopped_prefix_hold':stages=stages[:-1]
        if ([c['stage'] for c in commands] != stages or [r['stage'] for r in results] != stages
                or len(endpoints) != len(stages) or len(audits) != len(stages)):
            raise ValueError('shared hand command/result/audit ordering incomplete or retried')
        if native and ([e['stage'] for e in endpoints] != stages or [a['stage'] for a in audits] != stages):
            raise ValueError('shared hand endpoint or audit stage binding differs')
        targets = ((.035, .024, .035) if native else
                   tuple(.024 if stage == 'gripper_closed' else .035 for stage in stages))
        for entry, outcome, endpoint, audit, target in zip(commands, results, endpoints, audits, targets):
            measured = entry['measured_positions'] if native else audit['measured_feedback']['positions']
            if not finite(measured, 9):
                raise ValueError('shared hand measured start missing')
            if native and (audit['measured_positions'] != measured or audit['target'] != target):
                raise ValueError('shared hand audit start or target binding differs')
            expected = command(measured[-2:], target)
            if any(entry[k] != value for k, value in expected.items()):
                raise ValueError('actual shared hand waveform or tolerances differ')
            if type(entry['goal_time_tolerance_s']) not in (int, float) or any(
                    type(t[k]) not in (int, float) for field in ('path_tolerance', 'goal_tolerance')
                    for t in entry[field] for k in ('position', 'velocity', 'acceleration')):
                raise ValueError('shared hand tolerance types differ')
            if entry['execution_policy'] != POLICY:
                raise ValueError('hand command execution policy differs')
            start_feedback = (dict(positions=measured, velocities=entry['measured_velocities'],
                                   header_age_s=entry['header_age_s'], receipt_age_s=entry['receipt_age_s'])
                              if native else audit['measured_feedback'])
            for feedback in (start_feedback, endpoint):
                if (not finite(feedback.get('positions'), 9) or not finite(feedback.get('velocities'), 9)
                        or any(abs(v) > (.02 if i < 7 else .002) for i, v in enumerate(feedback['velocities']))
                        or any(type(feedback.get(k)) not in (int, float) or not isfinite(feedback[k])
                               or not 0 <= feedback[k] <= .5 for k in ('header_age_s', 'receipt_age_s'))):
                    raise ValueError('shared hand measured feedback missing, stale or moving')
            if (type(outcome.get('action_status')) is not int or outcome['action_status'] != status
                    or type(outcome.get('error_code')) is not int or outcome['error_code'] != 0
                    or endpoint_errors(endpoint, target)):
                raise ValueError('shared hand action or endpoint did not pass')
            count = audit['validated_samples']
            if (type(count) is not int or not 2 <= count <= 42
                    or audit['collision_policy_modified'] is not False
                    or max(abs(p - target) for p in measured[-2:]) / (count - 1) > .001 + 1e-9):
                raise ValueError('shared hand path audit is incomplete')
            if not native and (audit['success'] is not True or audit['samples'] != audit_samples(measured, target)
                               or count != len(audit['samples']) or outcome['success'] is not True
                               or outcome['action_failure_promoted'] is not False):
                raise ValueError('shared hand raw audit/result differs')
    except (KeyError, TypeError, AttributeError, ValueError, IndexError) as error:
        return ['Shared hand execution evidence: ' + str(error)]
    return []
