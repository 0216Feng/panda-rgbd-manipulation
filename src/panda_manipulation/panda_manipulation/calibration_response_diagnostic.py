"""Read-only, receipt-based wrench response; never a recovery or force proof."""
from math import atan2, degrees, dist, sqrt

from .attachment_calibration import number
from .execution_scene_readback import _pose
from .geometry import Quaternion, quaternion_multiply
from .physical_pose_trace import trace_errors

POLICY = 'calibration_receipt_response_v1'


def rotation_vector(reference, sample):
    """Shortest active rotation, expressed in the common parent frame (not RPY)."""
    frame = reference['frame_id']
    if not isinstance(frame, str) or not frame or sample['frame_id'] != frame:
        raise ValueError('rotation diagnostic requires the same explicit parent frame')
    a = _pose(reference).orientation.normalized()
    b = _pose(sample).orientation.normalized()
    q = quaternion_multiply(b, Quaternion(-a.x, -a.y, -a.z, a.w)).normalized()
    components = [q.x, q.y, q.z, q.w]
    # At pi the axis has two equivalent signs; use a deterministic tie break.
    if q.w < 0 or (q.w == 0 and next((v for v in components[:3] if v != 0), 0) < 0):
        components = [-v for v in components]
    length = sqrt(sum(v * v for v in components[:3]))
    angle = 2 * atan2(length, components[3])
    axis = [v / length for v in components[:3]] if length > 1e-12 else None
    vector = [v * angle / length for v in components[:3]] if length else [0., 0., 0.]
    return dict(frame_id=frame, angle_rad=angle, angle_deg=degrees(angle),
                axis=axis, vector_rad=vector)


def response_report(trace, reference, *, begin, applied, cleared, end, torque_world_nm):
    errors = trace_errors(trace)
    if errors:
        raise ValueError('; '.join(errors))
    begin, applied, cleared, end = (number(v) for v in (begin, applied, cleared, end))
    if not 0 <= begin <= applied < cleared <= end or reference['frame_id'] != 'world':
        raise ValueError('response requires an ordered world-frame observation window')
    _pose(reference)
    if not isinstance(torque_world_nm, (list, tuple)) or len(torque_world_nm) != 3:
        raise ValueError('one finite nonzero world torque vector required')
    torque = [number(v) for v in torque_world_nm]
    norm = sqrt(sum(v * v for v in torque))
    if not 0 < norm < float('inf'):
        raise ValueError('one finite nonzero world torque vector required')
    direction = [v / norm for v in torque]
    groups = {name: [] for name in ('before_apply', 'while_commanded', 'after_clear')}
    times = []
    for index, sample in enumerate(trace['samples']):
        at = sample['receipt_steady_ns'] / 1000000000
        if not begin <= at <= end:
            continue
        pose = dict(frame_id='world', position=dict(zip('xyz', sample['position'])),
                    orientation=dict(zip('xyzw', sample['quaternion'])))
        rotation = rotation_vector(reference, pose)
        phase = 'before_apply' if at < applied else 'while_commanded' if at < cleared else 'after_clear'
        groups[phase].append(dict(sample_index=index, receipt_monotonic_s=at,
            rotation=rotation, signed_torque_axis_projection_rad=sum(
                a * b for a, b in zip(rotation['vector_rad'], direction)),
            translation_m=dist([reference['position'][k] for k in 'xyz'], sample['position'])))
        times.append(at)
    phases = {}
    boundaries = dict(before_apply=(begin, applied), while_commanded=(applied, cleared), after_clear=(cleared, end))
    for name, rows in groups.items():
        peak = max(rows, key=lambda row: row['rotation']['angle_rad'], default=None)
        low, high = boundaries[name]
        phases[name] = dict(sample_count=len(rows), samples=rows, peak=peak,
            maximum_translation_m=max((r['translation_m'] for r in rows), default=None),
            leading_unobserved_s=rows[0]['receipt_monotonic_s']-low if rows else None,
            trailing_unobserved_s=high-rows[-1]['receipt_monotonic_s'] if rows else None)
    warnings = ['receipt times are not acquisition times; no continuous or causal response proof']
    warnings += [name + ': no retained samples; response unknown' for name, rows in groups.items() if not rows]
    if trace['minimum_interval_ns'] * 1e-9 + 1e-12 >= cleared-applied:
        warnings.append('retention interval is at least the commanded pulse duration')
    return dict(policy=POLICY, phases=phases, commanded_torque_world_nm=torque,
        window=dict(begin=begin, applied=applied, cleared=cleared, end=end),
        retained_window_samples=len(times),
        maximum_receipt_gap_s=max((b-a for a, b in zip(times, times[1:])), default=None),
        warnings=warnings, receipt_timestamps_are_acquisition_stamps=False,
        transferred_torque_measured=False, contact_force_measured=False,
        continuous_motion_verified=False, physical_refresh_verified=False,
        qualification_passed=False, execution_modified=False, historical_verdicts_modified=False)
