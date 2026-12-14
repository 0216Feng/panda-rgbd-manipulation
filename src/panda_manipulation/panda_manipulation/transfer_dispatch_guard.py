"""Opt-in refusal of audited transfer commands before the controller sees them."""

from math import isfinite

from .carry_time_law import ARM, time_ns
from .loaded_transfer_duration import MAXIMUM_DURATION_NS


POLICY = 'staged_transfer_dispatch_guard_v1'
PATH_LIMIT_RAD = 4.5


def rejection_reasons(record):
    duration = record['duration_ns']
    length = record['joint_path_rad']
    if (record['policy'] != POLICY or type(duration) is not int or duration <= 0
            or type(length) not in (int, float) or not isfinite(length) or length < 0.):
        raise ValueError('invalid audited transfer duration or path length')
    reasons = []
    if duration > MAXIMUM_DURATION_NS:
        reasons.append('retimed transfer exceeds 40 simulated seconds')
    if length > PATH_LIMIT_RAD:
        reasons.append('retimed transfer exceeds 4.5 rad joint path limit')
    return reasons


def record_path(event, trajectory):
    from .pick_plan_pipeline import joint_path_length
    from .shared_arm_timing import trajectory_digest
    path = trajectory.joint_trajectory
    positions = [list(point.positions) for point in path.points]
    stamps = [time_ns(point) for point in path.points]
    if (event['phase'] != 'ATTACHED_TRANSFER' or list(path.joint_names) != list(ARM)
            or not 2 <= len(stamps) <= 4096 or stamps[0] < 0
            or any(a >= b for a, b in zip(stamps, stamps[1:]))
            or any(len(row) != 7 or not all(isfinite(q) for q in row) for row in positions)):
        raise ValueError('retimed transfer is not a finite ordered Panda arm path')
    record = dict(policy=POLICY, duration_ns=stamps[-1], joint_path_rad=joint_path_length(positions))
    reasons = rejection_reasons(record)
    event['transfer_dispatch_guard'] = record
    event['retimed_trajectory_sha256'] = trajectory_digest(trajectory)
    if reasons:
        event['transfer_dispatch_refusal'] = POLICY
    return reasons


def valid_refusal(event, enabled):
    """Only a successful retiming audit can produce a retryable unsent refusal."""
    from .command_clearance import metric_errors
    from .execution_scene_readback import snapshot_errors
    from .shared_arm_timing import _report_errors
    from .shared_payload_contact import phase_errors
    try:
        reasons = rejection_reasons(event['transfer_dispatch_guard'])
        if (enabled is not True or event['transfer_dispatch_refusal'] != POLICY or not reasons
                or event['phase'] != 'ATTACHED_TRANSFER' or event['executed'] is not False
                or event['controller_commanded'] is not False or 'execution_trajectory_sha256' in event
                or 'action_status' in event or event['errors'] != reasons
                or not 0. <= event['wall_time_s'] <= 6.15
                or metric_errors(event['clearance'], event['validated_samples'])
                or snapshot_errors(event['source_expected'], event['source_observed'])
                or phase_errors(event['source_observed'], event['phase'])):
            return False
        _report_errors(event['timing'], event['phase'])
        return all(isinstance(event[key], str) and len(event[key]) == 64
                   and set(event[key]) <= set('0123456789abcdef')
                   for key in ('input_trajectory_sha256', 'retimed_trajectory_sha256'))
    except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
        return False


def readback_errors(task, enabled):
    try:
        from .calibrated_bridge_probe import STEP as BRIDGE, TAIL, verify_record
        if task.get('enable_transfer_duration_guard', False) is not enabled:
            raise ValueError('actual transfer dispatch guard differs')
        for event in task.get('arm_timing_events', []):
            if 'transfer_dispatch_refusal' in event:
                if not valid_refusal(event, enabled):
                    raise ValueError('invalid unsent transfer refusal')
            elif enabled and event['phase'] == 'ATTACHED_TRANSFER' and event['controller_commanded']:
                if event.get('step') in (BRIDGE,TAIL):
                    verify_record(task,task['calibrated_suffix_audit'])
                    continue
                if (rejection_reasons(event['transfer_dispatch_guard'])
                        or event['execution_trajectory_sha256'] != event['retimed_trajectory_sha256']):
                    raise ValueError('transfer command bypassed its duration or path limit')
            elif not enabled and 'transfer_dispatch_guard' in event:
                raise ValueError('unrequested transfer dispatch guard')
        return []
    except (KeyError, TypeError, ValueError, AttributeError) as error:
        return ['transfer dispatch guard: ' + str(error)]
