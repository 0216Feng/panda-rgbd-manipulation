"""Target-preserving phase contract, independently replayable without ROS."""
from copy import deepcopy
import math
import yaml

from .execution_scene_readback import _acm, _snapshot, snapshot_errors, readback_errors as scene_readback_errors
from .payload_recovery import admitted_scene_pose, unchanged_release_errors
from .shared_recovery import recovery_result_errors, recovery_disturbance_errors, recovery_disturbance_report

POLICY = 'shared_payload_contacts_v1'
TARGET = 'target_cube'
FINGERS = ('panda_leftfinger', 'panda_rightfinger')
SUPPORT = 'table'
# attached owner, explicit finger permission, explicit support permission
PHASES = {
    'READY_WORLD': (False, False, False),
    'APPROACH_WORLD': (False, True, False),
    'ATTACHED_LIFT': (True, True, True),
    'ATTACHED_TRANSFER': (True, True, False),
    'ATTACHED_DESCENT': (True, True, True),
    'RELEASED_CLEARANCE': (False, True, True),
    'FINISHED_WORLD': (False, False, False),
}
NEXT = {
    None: {'READY_WORLD'},
    'READY_WORLD': {'READY_WORLD', 'APPROACH_WORLD'},
    'APPROACH_WORLD': {'APPROACH_WORLD', 'READY_WORLD', 'ATTACHED_LIFT'},
    'ATTACHED_LIFT': {'ATTACHED_LIFT', 'ATTACHED_TRANSFER'},
    'ATTACHED_TRANSFER': {'ATTACHED_TRANSFER', 'ATTACHED_DESCENT'},
    'ATTACHED_DESCENT': {'ATTACHED_DESCENT', 'RELEASED_CLEARANCE'},
    'RELEASED_CLEARANCE': {'RELEASED_CLEARANCE', 'FINISHED_WORLD'},
    'FINISHED_WORLD': {'FINISHED_WORLD'},
}
NATIVE_COMMAND_PHASES = {
    'open gripper': 'READY_WORLD', 'move to pick': 'READY_WORLD',
    'approach object': 'APPROACH_WORLD', 'close gripper': 'APPROACH_WORLD',
    'lift object': 'ATTACHED_LIFT', 'move to place': 'ATTACHED_TRANSFER',
    'lower object': 'ATTACHED_DESCENT', 'release gripper': 'ATTACHED_DESCENT',
    'retreat': 'RELEASED_CLEARANCE', 'return home': 'FINISHED_WORLD',
}


def transition(previous, phase):
    if phase not in NEXT.get(previous, set()):
        raise ValueError(f'payload contact transition rejected: {previous} -> {phase}')


def permission(acm, first, second):
    entries, defaults = acm
    if first == second:
        return entries.get((first, second), False)
    flags = [defaults[name] for name in (first, second) if name in defaults]
    return entries.get((first, second), all(flags) if flags else False)


def phase_errors(scene, phase):
    try:
        attached, fingers, support = PHASES[phase]
        actual_owner, frame, touch, _, acm = _snapshot(scene)
        errors = []
        if actual_owner != attached or frame not in (('panda_hand',) if attached else ('world', 'panda_link0')):
            errors.append('phase payload owner or frame differs')
        if touch:
            errors.append('implicit touch links are forbidden by shared contact policy')
        entries, defaults = acm
        if defaults.get(TARGET, False):
            errors.append('positive payload default is forbidden')
        names = {name for pair in entries for name in pair} | set(defaults) | {TARGET, SUPPORT, *FINGERS}
        for name in sorted(names):
            expected = fingers if name in FINGERS else support if name == SUPPORT else False
            if permission(acm, TARGET, name) != expected:
                errors.append(f'phase payload contact differs: {name}')
        return errors
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return [f'malformed payload phase: {error}']


def phase_acm(matrix, phase):
    """Only modify three named pairs; retain all unrelated effective permissions."""
    _, fingers, support = PHASES[phase]
    old = _acm(matrix)
    entries, defaults = old
    names = {name for pair in entries for name in pair} | set(defaults)
    if defaults.get(TARGET, False) or any(
            permission(old, TARGET, name) for name in names - {*FINGERS, SUPPORT}):
        raise ValueError('unmanaged payload collision permission already present')
    result = deepcopy(matrix)
    expanded = list(result['entry_names'])
    for name in (TARGET, *FINGERS, SUPPORT):
        if name not in expanded:
            expanded.append(name)
    if len(expanded) > 128:
        raise ValueError('expanded ACM exceeds bounded scope')
    result['entry_names'] = expanded
    result['entry_values'] = [dict(enabled=[permission(old, a, b) for b in expanded]) for a in expanded]
    for partner in (*FINGERS, SUPPORT):
        i, j = expanded.index(TARGET), expanded.index(partner)
        flag = fingers if partner in FINGERS else support
        result['entry_values'][i]['enabled'][j] = flag
        result['entry_values'][j]['enabled'][i] = flag
    _acm(result)
    return result


def native_phase_after(stage, previous):
    return {
        'allow finger contact': 'APPROACH_WORLD',
        'attach payload': 'ATTACHED_LIFT',
        'clear support contact': 'ATTACHED_TRANSFER',
        'allow place support contact': 'ATTACHED_DESCENT',
        'detach payload': 'RELEASED_CLEARANCE',
        'clear finger contact': 'FINISHED_WORLD',
    }.get(stage, previous)


def native_readback_errors(result):
    if not isinstance(result, dict) or result.get('payload_contact_policy') != POLICY:
        return ['shared payload contact policy missing']
    errors = scene_readback_errors(result)
    previous = None
    seen = []
    commands = []
    probe = result.get('native_lift_probe_policy') == 'native_measured_lift_probe_v1'
    command_phases = dict(NATIVE_COMMAND_PHASES)
    if probe:
        command_phases = {k: v for k, v in NATIVE_COMMAND_PHASES.items()}
        command_phases = dict(list(command_phases.items())[:4] + [('cartesian_grasp_probe', 'ATTACHED_LIFT')]
                              + list(command_phases.items())[4:])
    for event in result.get('execution_events', []):
        if not isinstance(event, dict):
            errors.append('native payload contact event malformed')
            continue
        if event.get('event') == 'controller_command':
            commands.append(event.get('stage'))
            if previous != command_phases.get(event.get('stage')):
                errors.append('controller command does not use its shared contact phase')
        if event.get('event') != 'execution_scene_readback':
            continue
        expected_phase = 'READY_WORLD' if previous is None else (
            native_phase_after(event.get('stage'), previous)
            if event.get('checkpoint') == 'after_apply' else previous)
        phase = event.get('payload_contact_phase')
        try:
            transition(previous, phase)
            if phase != expected_phase:
                raise ValueError('native phase does not match stage order')
            for key in ('expected_yaml', 'observed_yaml'):
                text = event[key]
                if not isinstance(text, str) or not 1 <= len(text) <= 500000:
                    raise ValueError('payload phase YAML missing or oversized')
                errors.extend(phase_errors(yaml.safe_load(text), phase))
        except (ValueError, KeyError, TypeError, yaml.YAMLError) as error:
            errors.append(str(error))
        if phase != previous:
            seen.append(phase)
        previous = phase
    if seen != list(PHASES):
        errors.append('complete ordered payload contact phases missing')
    if commands != list(command_phases):
        errors.append('complete shared-phase command order differs')
    return errors


def python_readback_errors(result):
    if not isinstance(result, dict) or result.get('payload_contact_policy') != POLICY:
        return ['shared payload contact policy missing']
    events = result.get('payload_contact_events')
    if not isinstance(events, list) or not 7 <= len(events) <= 64:
        return ['bounded payload contact evidence missing']
    errors, previous, seen = [], None, set()
    for index, event in enumerate(events, 1):
        try:
            if not isinstance(event, dict) or type(event.get('sequence')) is not int or event['sequence'] != index:
                raise ValueError('payload contact sequence differs')
            phase = event['phase']
            if 'calibration' in event:
                event_errors=globals().get('_owned_attachment_event_checker')
                if event_errors is None:
                    from .attachment_calibration import event_errors
                if previous!='ATTACHED_LIFT' or phase!='ATTACHED_LIFT' or 'recovery' in event:
                    raise ValueError('calibration must preserve the attached-lift ownership phase')
                errors.extend(event_errors(event,events[index-2]['observed']))
            if 'recovery' not in event:
                transition(previous, phase)
            else:
                if previous != 'ATTACHED_LIFT' or phase != 'APPROACH_WORLD':
                    raise ValueError('replayed rollback phase order differs')
                measured = admitted_scene_pose(event['recovery'])
                errors.extend(phase_errors(event['before'], previous))
                errors.extend(snapshot_errors(events[index-2]['observed'], event['before']))
                errors.extend(unchanged_release_errors(event['recovery'], event['recovery_after']))
                expected = event['expected']['world']['collision_objects'][0]
                if expected['header']['frame_id'] != 'world' or expected['pose'] != {
                        'position': measured['position'], 'orientation': measured['orientation']}:
                    raise ValueError('rollback world geometry differs from admitted measurement')
                if any(expected['primitive_poses'][0]['position'][key] != 0. for key in ('x', 'y', 'z')):
                    raise ValueError('rollback box has an extra primitive translation')
                if expected['primitive_poses'][0]['orientation'] != dict(x=0., y=0., z=0., w=1.):
                    raise ValueError('rollback box has an extra primitive rotation')
                merged = deepcopy(event['before'])
                merged['world']['collision_objects'] = [deepcopy(expected)]
                merged['robot_state']['attached_collision_objects'] = []
                merged['allowed_collision_matrix'] = phase_acm(event['before']['allowed_collision_matrix'], phase)
                errors.extend(snapshot_errors(merged, event['expected']))
            elapsed = event['elapsed_s']
            if (type(elapsed) not in (int, float) or not math.isfinite(elapsed) or not 0 <= elapsed <= 6.15
                    or event.get('apply_acknowledged') is not True or event.get('errors') != []):
                raise ValueError('payload contact update failed or exceeded budget')
            snapshots = [event[key] for key in ('expected', 'observed')]
            errors.extend(snapshot_errors(*snapshots))
            for snapshot in snapshots:
                errors.extend(phase_errors(snapshot, phase))
            seen.add(phase)
            previous = phase
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            errors.append(str(error))
    if seen != set(PHASES) or previous != 'FINISHED_WORLD' or result.get('final_state') != 'SUCCESS':
        errors.append('complete target-preserving physical task did not pass')
    calibrations=[event for event in events if 'calibration' in event]
    CALIBRATION_POLICIES=('python_owned_attachment_calibration_v1','python_owned_attachment_pose_calibration_v2')
    if calibrations or result.get('owned_attachment_calibration_policy') in CALIBRATION_POLICIES:
        if (result.get('owned_attachment_calibration_policy') not in CALIBRATION_POLICIES or
                type(result.get('owned_attachment_calibration_count')) is not int or
                result['owned_attachment_calibration_count']!=len(calibrations) or not 1<=len(calibrations)<=3
                or any(not isinstance(event.get('calibration'),dict)
                    or event['calibration'].get('policy')!=result['owned_attachment_calibration_policy'] for event in calibrations)):
            errors.append('actual owned attachment calibration transaction coverage differs')
    sampling=result.get('calibration_sampling_policy','none')
    if sampling not in ('none','shared_measured_fk_sampling_v1','shared_measured_fk_sampling_v2'):
        errors.append('unknown calibration sampling policy')
    if sampling!='none' and (not calibrations or any(
            event.get(key,{}).get('sampling_policy')!=sampling for event in calibrations
            for key in ('calibration_before','calibration_after')) or any(
            event.get('calibration',{}).get('observation',{}).get('sampling_policy')!=sampling for event in calibrations)):
        errors.append('actual shared FK sampling coverage missing from calibration transaction')
    if result.get('home_scene_ack_policy', 'none') != 'none' or any(
            isinstance(event, dict) and 'home_scene_ack' in event for event in events):
        from .payload_contact_session import home_ack_errors
        errors.extend(home_ack_errors(result))
    errors.extend(recovery_result_errors(result))
    return errors


python_readback_errors.recovery_disturbance_errors = recovery_disturbance_errors
python_readback_errors.recovery_disturbance_report = recovery_disturbance_report
