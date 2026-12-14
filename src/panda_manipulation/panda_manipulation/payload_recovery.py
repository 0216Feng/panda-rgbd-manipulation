"""Measured failed-lift rollback admission; no controller or scene writes."""
from copy import deepcopy
from collections import deque
import math

from .execution_scene_readback import _pose
from .shared_hand_execution import ARM_JOINTS, JOINTS, finite, endpoint_errors

POLICY = 'failed_lift_world_recovery_v1'
SPEC = dict(policy=POLICY, frame='world', sample_count=10, minimum_window_s=.2,
            maximum_window_s=1., maximum_sample_gap_s=.1, maximum_age_s=.15,
            maximum_wait_s=3., maximum_position_spread_m=.001,
            maximum_orientation_spread_rad=math.radians(1.),
            maximum_reference_translation_m=.1, maximum_support_height_error_m=.005,
            maximum_reference_rotation_rad=math.radians(5.),
            maximum_tilt_rad=math.radians(5.), open_target_m=.035,
            collision_policy_modified=False)


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('recovery value is not finite numeric data')
    return value


def pose(value):
    if value['frame_id'] != 'world':
        raise ValueError('recovery measurement must be world-frame data')
    return _pose(value)


def rotation_distance(first, second):
    a, b = first.orientation.normalized(), second.orientation.normalized()
    dot = abs(a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w)
    return 2. * math.acos(max(-1., min(1., dot)))


def hand_feedback(value, maximum_age):
    if (value['joint_names'] != ARM_JOINTS + JOINTS
            or not finite(value['positions'], 9) or not finite(value['velocities'], 9)
            or any(abs(v) > (.02 if i < 7 else .002) for i, v in enumerate(value['velocities']))
            or any(not 0. <= number(value[key]) <= maximum_age
                   for key in ('header_age_s', 'receipt_age_s'))
            or endpoint_errors(value, SPEC['open_target_m'])):
        raise ValueError('recovery hand feedback is incomplete, stale, moving or not open')


def admission_errors(evidence):
    """Recompute every admission criterion from raw evidence, not pass labels."""
    try:
        if not isinstance(evidence, dict) or evidence['contract'] != SPEC:
            raise ValueError('recovery admission contract differs')
        # bool equals 0/1 in Python; preserve specification types as well.
        if any(type(evidence['contract'][key]) is not type(value) for key, value in SPEC.items()):
            raise ValueError('recovery admission contract type differs')
        opened, now = number(evidence['opened_monotonic_s']), number(evidence['admitted_monotonic_s'])
        if not 0. < opened < now <= opened + SPEC['maximum_wait_s']:
            raise ValueError('recovery observation exceeded its wall deadline')
        outcome = evidence['open_result']
        if (outcome['stage'] != 'gripper_recovery_open'
                or type(outcome['action_status']) is not int or outcome['action_status'] != 4
                or type(outcome['error_code']) is not int or outcome['error_code'] != 0
                or outcome['success'] is not True or outcome['action_failure_promoted'] is not False):
            raise ValueError('recovery requires strict terminal open success')
        hand_feedback(outcome['measured_feedback'], .5)
        hand_feedback(evidence['hand_feedback'], SPEC['maximum_age_s'])
        contacts = evidence['released_contacts']
        receipt = number(contacts['received_monotonic_s'])
        if (not opened < receipt <= now or now - receipt > SPEC['maximum_age_s']
                or contacts['left'] != [] or contacts['right'] != []):
            raise ValueError('fresh bilateral no-contact evidence is required after opening')
        samples = evidence['samples']
        if not isinstance(samples, list) or len(samples) != SPEC['sample_count']:
            raise ValueError('ten distinct measured recovery poses are required')
        timestamps, sequences, poses = [], [], []
        for sample in samples:
            timestamp = number(sample['received_monotonic_s'])
            sequence = sample['sequence']
            if type(sequence) is not int or sequence < 1 or not opened < timestamp <= now:
                raise ValueError('recovery sample predates opening or has invalid identity')
            timestamps.append(timestamp)
            sequences.append(sequence)
            poses.append(pose(sample['pose']))
        if (any(b <= a or b-a > SPEC['maximum_sample_gap_s'] for a, b in zip(timestamps, timestamps[1:]))
                or any(b <= a for a, b in zip(sequences, sequences[1:]))
                or not SPEC['minimum_window_s'] <= timestamps[-1]-timestamps[0] <= SPEC['maximum_window_s']
                or now-timestamps[-1] > SPEC['maximum_age_s']):
            raise ValueError('recovery observation window is repeated, stale, sparse or too short')
        reference = pose(evidence['reference_pose'])
        final = poses[-1]
        for measured in poses:
            xyz = tuple(measured.position.as_dict().values())
            if (math.dist(xyz, tuple(reference.position.as_dict().values())) > SPEC['maximum_reference_translation_m']
                    or abs(measured.position.z-reference.position.z) > SPEC['maximum_support_height_error_m']
                    or rotation_distance(reference, measured) > SPEC['maximum_reference_rotation_rad']):
                raise ValueError('recovery object moved outside the support/reference envelope')
            q = measured.orientation.normalized()
            tilt = math.acos(max(-1., min(1., 1.-2.*(q.x*q.x+q.y*q.y))))
            if tilt > SPEC['maximum_tilt_rad']:
                raise ValueError('recovery object is not upright')
            if (math.dist(xyz, tuple(final.position.as_dict().values())) > SPEC['maximum_position_spread_m']
                    or rotation_distance(measured, final) > SPEC['maximum_orientation_spread_rad']):
                raise ValueError('recovery object has not settled')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return [str(error)]


def admitted_world_pose(evidence, now=None):
    errors = admission_errors(evidence)
    if now is not None and not errors:
        if not 0. <= number(now)-evidence['admitted_monotonic_s'] <= SPEC['maximum_age_s']:
            errors.append('recovery admission is stale at the scene transaction')
    if errors:
        raise ValueError('; '.join(errors))
    return deepcopy(evidence['samples'][-1]['pose'])


def admitted_scene_pose(evidence):
    """Serialize once, exactly as the collision-object message expects."""
    result = pose(admitted_world_pose(evidence)).as_dict()
    result['frame_id'] = 'world'
    return result


def unchanged_release_errors(before, after):
    errors = admission_errors(before) + admission_errors(after)
    if errors:
        return errors
    if (after['opened_monotonic_s'] != before['opened_monotonic_s']
            or after['open_result'] != before['open_result']
            or after['reference_pose'] != before['reference_pose']
            or after['admitted_monotonic_s'] < before['admitted_monotonic_s']):
        return ['recovery release/reference identity changed during scene update']
    a, b = pose(admitted_world_pose(before)), pose(admitted_world_pose(after))
    if (math.dist(tuple(a.position.as_dict().values()), tuple(b.position.as_dict().values()))
            > SPEC['maximum_position_spread_m']
            or rotation_distance(a, b) > SPEC['maximum_orientation_spread_rad']):
        return ['recovery object changed during scene update']
    return []


class RecoveryMeasurements:
    """Bound receipt-clock evidence without inventing stamps for headerless Pose."""
    def __init__(self):
        self.reference_pose = None
        self.samples = deque(maxlen=32)
        self.contacts = None
        self.sequence = 0

    def observe_pose(self, value, receipt_s):
        pose(value)
        receipt_s = number(receipt_s)
        if receipt_s <= 0. or self.samples and receipt_s <= self.samples[-1]['received_monotonic_s']:
            raise ValueError('recovery pose receipt clock is invalid or reversed')
        self.sequence += 1
        if self.reference_pose is None:
            self.reference_pose = deepcopy(value)
        self.samples.append(dict(sequence=self.sequence, received_monotonic_s=receipt_s, pose=deepcopy(value)))

    def observe_contacts(self, left, right, receipt_s):
        if (any(not isinstance(side, list) or any(not isinstance(name, str) or not name for name in side)
                for side in (left, right)) or number(receipt_s) <= 0.
                or self.contacts is not None and receipt_s <= self.contacts['received_monotonic_s']):
            raise ValueError('recovery contact receipt or identities are malformed')
        self.contacts = dict(left=deepcopy(left), right=deepcopy(right), received_monotonic_s=receipt_s)

    def snapshot(self):
        return dict(reference_pose=deepcopy(self.reference_pose), samples=deepcopy(list(self.samples)),
                    released_contacts=deepcopy(self.contacts))

    def admission(self, open_result, feedback, opened_s, now_s):
        result = dict(contract=deepcopy(SPEC), opened_monotonic_s=opened_s, admitted_monotonic_s=now_s,
                      open_result=deepcopy(open_result), hand_feedback=deepcopy(feedback),
                      reference_pose=deepcopy(self.reference_pose), released_contacts=deepcopy(self.contacts),
                      samples=deepcopy([sample for sample in self.samples
                                        if sample['received_monotonic_s'] > opened_s][-SPEC['sample_count']:]))
        admitted_world_pose(result, now_s)
        return result
