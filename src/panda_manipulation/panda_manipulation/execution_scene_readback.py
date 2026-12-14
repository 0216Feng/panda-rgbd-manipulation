"""Independent replay of native payload/ACM snapshots, not a continuous lock."""
import math

import yaml

from .geometry import PoseSpec, Quaternion, Vector3, compose_pose

POLICY = 'payload_acm_readback_v1'


def _pose(value):
    p, q = value['position'], value['orientation']
    numbers = [p[key] for key in ('x', 'y', 'z')] + [q[key] for key in ('x', 'y', 'z', 'w')]
    if any(type(number) not in (int, float) or not math.isfinite(number) for number in numbers):
        raise ValueError('nonfinite payload pose')
    if abs(math.sqrt(sum(number * number for number in numbers[3:])) - 1) > 1e-4:
        raise ValueError('nonunit payload quaternion')
    return PoseSpec('readback', Vector3(*numbers[:3]), Quaternion(*numbers[3:]))


def _acm(value):
    names, rows = value['entry_names'], value['entry_values']
    defaults, flags = value['default_entry_names'], value['default_entry_values']
    if (not isinstance(names, list) or not 1 <= len(names) <= 128
            or any(not isinstance(name, str) or not name for name in names)
            or len(set(names)) != len(names) or len(rows) != len(names)
            or len(defaults) != len(flags) or len(defaults) > 128
            or any(not isinstance(name, str) or not name for name in defaults)
            or len(set(defaults)) != len(defaults) or any(type(flag) is not bool for flag in flags)):
        raise ValueError('malformed ACM')
    for row in rows:
        if len(row['enabled']) != len(names) or any(type(flag) is not bool for flag in row['enabled']):
            raise ValueError('ragged or nonboolean ACM')
    entries = {}
    for i, first in enumerate(names):
        for j, second in enumerate(names):
            if rows[i]['enabled'][j] != rows[j]['enabled'][i]:
                raise ValueError('asymmetric ACM')
            entries[first, second] = rows[i]['enabled'][j]
    return entries, dict(zip(defaults, flags))


def _snapshot(value):
    world = [obj for obj in value['world']['collision_objects'] if obj['id'] == 'target_cube']
    attachments = value['robot_state']['attached_collision_objects']
    if (len(world) + len(attachments) != 1 or any(obj['object']['id'] != 'target_cube' for obj in attachments)):
        raise ValueError('payload ownership is missing, duplicated, or foreign')
    attachment = attachments[0] if attachments else None
    obj = attachment['object'] if attachment else world[0]
    links = attachment['touch_links'] if attachment else []
    if attachment and (attachment['link_name'] != 'panda_hand' or obj['header']['frame_id'] != 'panda_hand'
                       or len(set(links)) != len(links)
                       or any(not isinstance(link, str) or not link for link in links)):
        raise ValueError('malformed attachment')
    if (type(obj['operation']) is not int or obj['operation'] != 0
            or not isinstance(obj['header']['frame_id'], str) or not obj['header']['frame_id'] or len(obj['primitives']) != 1
            or len(obj['primitive_poses']) != 1
            or any(obj[key] for key in ('meshes', 'mesh_poses', 'planes', 'plane_poses', 'subframe_names', 'subframe_poses'))):
        raise ValueError('payload is not one complete ADD box')
    shape = obj['primitives'][0]
    if type(shape['type']) is not int or shape['type'] != 1 or len(shape['dimensions']) != 3:
        raise ValueError('unexpected payload shape')
    for actual, expected in zip(shape['dimensions'], (0.05, 0.05, 0.08)):
        if type(actual) not in (float, int) or not math.isfinite(actual) or abs(actual - expected) > 1e-9:
            raise ValueError('payload dimensions differ')
    pose = compose_pose(_pose(obj['pose']), _pose(obj['primitive_poses'][0]), 'readback')
    if any(not math.isfinite(number) for number in pose.position.as_dict().values()):
        raise ValueError('nonfinite composed payload pose')
    return bool(attachment), obj['header']['frame_id'], set(links), pose, _acm(value['allowed_collision_matrix'])


def _acm_equal(first, second):
    a, defaults = first
    b, other_defaults = second
    if defaults != other_defaults:
        return False
    names = {name for pair in set(a) | set(b) for name in pair} | set(defaults)
    for x in names:
        for y in names:
            fallback = all(defaults[name] for name in (x, y) if name in defaults) if x in defaults or y in defaults else False
            if x == y:
                # Constructor ignores diagonals; check raw flags independently.
                if a.get((x, x), False) != b.get((x, x), False):
                    return False
                continue
            if a.get((x, y), fallback) != b.get((x, y), fallback):
                return False
    return True


def snapshot_errors(expected, observed):
    try:
        first, second = _snapshot(expected), _snapshot(observed)
        errors = []
        if first[:3] != second[:3]:
            errors.append('payload owner, frame, or touch links differ')
        a, b = first[3], second[3]
        if math.dist(tuple(a.position.as_dict().values()), tuple(b.position.as_dict().values())) > 1e-6:
            errors.append('payload position differs')
        dot = abs(sum(x * y for x, y in zip(a.orientation.as_dict().values(), b.orientation.as_dict().values())))
        if 2 * math.acos(max(-1, min(1, dot))) > 1e-5:
            errors.append('payload orientation differs')
        if not _acm_equal(first[4], second[4]):
            errors.append('ACM entries or defaults differ')
        return errors
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return [f'malformed scene snapshot: {error}']


def guard_errors(result):
    """Replay scene update/command guards only; task scope must be checked separately."""
    if not isinstance(result, dict):
        return ['native scene readback result missing']
    errors = []
    if result.get('verify_execution_scene') is not True or result.get('execution_scene_readback_policy') != POLICY:
        errors.append('native scene readback policy missing')
    events = result.get('execution_events')
    if not isinstance(events, list) or any(not isinstance(event, dict) for event in events):
        return errors + ['native execution events malformed']
    guards = [event for event in events if event.get('event') == 'execution_scene_readback']
    if not 1 <= len(guards) <= 64 or result.get('execution_scene_readback_count') != len(guards):
        errors.append('native scene readback count differs')
    commands = 0
    for index, event in enumerate(events):
        kind = event.get('event')
        previous = events[index - 1] if index else {}
        if kind == 'scene_applied' and (index + 1 >= len(events) or events[index + 1].get('event') != 'execution_scene_readback'
                                       or events[index + 1].get('checkpoint') != 'after_apply'
                                       or events[index + 1].get('stage') != event.get('stage')):
            errors.append('scene update lacks immediate readback')
        if kind == 'controller_command':
            commands += 1
            if (previous.get('event') != 'execution_scene_readback' or previous.get('checkpoint') != 'before_command'
                    or previous.get('stage') != event.get('stage') or previous.get('match') is not True):
                errors.append('controller command lacks immediate matched scene guard')
        if kind != 'execution_scene_readback':
            continue
        calibration_guard = (event.get('checkpoint') == 'before_calibration'
            and result.get('native_payload_calibration_policy') in (
                'native_measured_attachment_suffix_v1', 'native_measured_attachment_pose_suffix_v2')
            and event.get('stage') == 'calibrated attachment' and event.get('payload_contact_phase') == 'ATTACHED_LIFT'
            and index+1 < len(events) and events[index+1].get('event') == 'scene_applied'
            and events[index+1].get('stage') == 'calibrated attachment')
        if (type(event.get('sequence')) is not int or not isinstance(event.get('stage'), str)
                or event.get('checkpoint') not in ('after_apply', 'before_command') and not calibration_guard):
            errors.append('scene readback identity malformed')
        if event.get('checkpoint') == 'after_apply' and (previous.get('event') != 'scene_applied'
                                                       or previous.get('stage') != event.get('stage')):
            errors.append('scene readback lacks its acknowledged update')
        elapsed = event.get('elapsed_s')
        if (type(elapsed) not in (int, float) or not math.isfinite(elapsed) or not 0 <= elapsed <= 2.05
                or event.get('match') is not True or event.get('errors') != []):
            errors.append('scene readback failed or exceeded wall budget')
        try:
            snapshots = []
            for key in ('expected_yaml', 'observed_yaml'):
                text = event[key]
                if not isinstance(text, str) or not 1 <= len(text) <= 500000:
                    raise ValueError('scene YAML missing or oversized')
                snapshots.append(yaml.safe_load(text))
            errors.extend(snapshot_errors(*snapshots))
        except (KeyError, ValueError, TypeError, yaml.YAMLError) as error:
            errors.append(f'scene readback cannot be replayed: {error}')
    if [guard.get('sequence') for guard in guards] != list(range(1, len(guards) + 1)):
        errors.append('scene readback sequence differs')
    return errors


def readback_errors(result):
    """Grade normal execution or scoped native rollback; never promote task failure."""
    errors = guard_errors(result)
    if not isinstance(result, dict) or not isinstance(result.get('execution_events'), list):
        return errors
    commands = sum(isinstance(e, dict) and e.get('event') == 'controller_command'
                   for e in result['execution_events'])
    probe = result.get('native_lift_probe_policy') == 'native_measured_lift_probe_v1'
    if probe:
        from .native_lift_probe import readback_errors as probe_errors
        failed = result.get('final_state') == 'FAILED'
        if commands != (6 if failed else 11):
            errors.append('native probe/rollback command coverage differs')
        errors.extend(probe_errors(result, failed=failed))
    elif commands != 10 or result.get('final_state') != 'SUCCESS':
        errors.append('complete ten-motion task did not pass')
    return errors
