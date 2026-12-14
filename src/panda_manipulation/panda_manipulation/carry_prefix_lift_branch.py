"""Use a private nominal lift to screen the intended carry branch before closing."""
from math import dist

from .carry_prefix_admission import JOINTS
from .carry_prefix_join import MAX_ARC_RAD, target_positions
from .carry_time_law import ARM
from .loaded_transfer_hint import POLICY as POSITION_HINT_POLICY,scope_errors
from .shared_hand_execution import finite

POLICY = 'frozen_carry_nominal_lift_branch_v1'
HINT_POLICY = 'geometric_hint_nominal_lift_branch_v1'
FIELD = 'carry_prefix_lift_branch'
ENDPOINT = 'carry_prefix_lift_endpoint'
REJECTION = 'nominal lift endpoint is outside the frozen carry branch envelope'
HINT_REJECTION = 'nominal lift endpoint is outside the geometric hint branch envelope'


def policy_for(fixture):
    return HINT_POLICY if fixture.get('policy')==POSITION_HINT_POLICY else POLICY


def rejection_for(fixture):
    return HINT_REJECTION if policy_for(fixture)==HINT_POLICY else REJECTION


def verify_scope(fixture,identity,candidate_id):
    if policy_for(fixture)==HINT_POLICY and scope_errors(fixture,identity,candidate_id):
        raise ValueError('geometric hint nominal screen does not match the admitted scene and candidate')


def fixture_for(node, candidate, stage):
    fixture = getattr(node, 'carry_prefix_fixture', None)
    if fixture is None and getattr(node,'enable_geometric_hint_lift_screen',False):
        fixture=getattr(node,'transfer_geometric_hint',None)
    if stage == 'lift' and fixture is not None and candidate['candidate_id'] == fixture['candidate_id']:
        return fixture
    return None


def endpoint(response):
    path = response.trajectory.joint_trajectory
    joints = response.solution.joint_state
    names = list(joints.name)
    positions = list(joints.position)
    if (list(path.joint_names) != ARM or len(path.points) < 2 or len(names) != len(JOINTS)
            or set(names) != set(JOINTS) or not finite(positions, len(JOINTS))):
        raise ValueError('invalid nominal lift endpoint evidence')
    values = dict(zip(names, positions))
    result = [values[name] for name in ARM]
    if list(path.points[-1].positions) != result:
        raise ValueError('nominal lift solution differs from its returned trajectory')
    return result


def record_endpoint(events, report, response):
    sequence = report['private_prediction_sequence']
    if type(sequence) is not int or not 1 <= sequence <= len(events):
        raise ValueError('nominal lift prediction sequence differs')
    event = events[sequence - 1]
    if ENDPOINT in event:
        raise ValueError('nominal lift response already recorded')
    event[ENDPOINT] = endpoint(response)


def proof(fixture, candidate, report, events):
    sequence = report['private_prediction_sequence']
    if type(sequence) is not int or not 1 <= sequence <= len(events):
        raise ValueError('nominal lift prediction sequence differs')
    event = events[sequence - 1]
    request = event['request']
    pose = candidate['lift_pose']
    end = event[ENDPOINT]
    if (candidate['candidate_id'] != fixture['candidate_id'] or report['stage'] != 'lift'
            or report['executed'] is not False or report['nominal_payload_attached'] is not True
            or report['moveit_error_code'] != 1 or report['fraction'] != 1. or report['required_fraction'] != 1.
            or event['sequence'] != sequence or event['mode'] != 1 or request['mode'] != 1
            or event['phase'] != 'ATTACHED_LIFT' or request['phase'] != 'ATTACHED_LIFT'
            or event['source_phase'] != 'APPROACH_WORLD' or request['source_phase'] != 'APPROACH_WORLD'
            or event['executed'] is not False or event['fraction'] != 1. or event['errors'] != []
            or event['source_validation_errors'] != [] or event['source_acquisition_report']['valid'] is not True
            or request['header']['frame_id'] != pose['frame_id']
            or request['waypoints'] != [dict(position=pose['position'], orientation=pose['orientation'])]
            or not finite(end, len(ARM))):
        raise ValueError('nominal lift branch does not bind the fresh private candidate check')
    policy=policy_for(fixture)
    target = fixture['joint_positions'][0] if policy==HINT_POLICY else target_positions(fixture)
    arc = dist(end, target)
    return dict(policy=policy, joint_names=ARM[:], predicted_positions=end[:], target_positions=target[:],
                joint_arc_rad=arc, maximum_arc_rad=MAX_ARC_RAD, passed=arc <= MAX_ARC_RAD)


def rejected(node, result, report):
    try:
        fixture = fixture_for(node, result['candidate'], report['stage'])
        if fixture is None:
            return False
        verify_scope(fixture,getattr(node,'start_scene_admission',None),result['candidate']['candidate_id'])
        return (report['success'] is False and report['reason'] == rejection_for(fixture)
                and report[FIELD] == proof(fixture, result['candidate'], report, node.private_prediction_events)
                and report[FIELD]['passed'] is False)
    except (ValueError, KeyError, TypeError, IndexError, AttributeError):
        return False


def readback_errors(task, fixture):
    """Recompute each seed decision; a commanded close must have a passing selected seed."""
    try:
        if task.get('carry_prefix_lift_branch_policy') != policy_for(fixture):
            raise ValueError('carry nominal branch screen policy missing')
        rejection=rejection_for(fixture)
        events = task['private_prediction_events']
        audited = set()
        admitted = set()
        for audit in task['open_reverse_branch_audits']:
            candidate = audit['candidate']
            for attempt in audit['attempts']:
                forward = attempt.get('forward')
                if not forward:
                    continue
                for lift in (r for r in (forward.get('loaded_path_checks') or []) if r['stage'] == 'lift'):
                    if FIELD not in lift:
                        if lift['success'] or lift.get('reason') == rejection:
                            raise ValueError('nominal lift decision missing')
                        continue
                    sequence = lift['private_prediction_sequence']
                    verify_scope(fixture,task.get('start_scene_admission') or {},candidate['candidate_id'])
                    expected = proof(fixture, candidate, lift, events)
                    preclose_sequence = forward['preclose_approach_check']['private_prediction_sequence']
                    if (type(preclose_sequence) is not int or not 0 < preclose_sequence < sequence
                            or sequence in audited or lift[FIELD] != expected
                            or not expected['passed'] and (lift['success'] is not False or lift.get('reason') != rejection)
                            or expected['passed'] and lift.get('reason') == rejection):
                        raise ValueError('nominal lift decision or sequence differs')
                    audited.add(sequence)
                    if audit.get('success') is True and attempt['seed_index'] == audit['selected_seed_index']:
                        if expected['passed'] is not True or lift['success'] is not True:
                            raise ValueError('rejected nominal lift seed selected')
                        admitted.add(candidate['candidate_id'])
        returned = {row['sequence'] for row in events if ENDPOINT in row}
        if returned != audited:
            raise ValueError('nominal lift replies and branch decisions differ')
        if task['loaded_reverse_execution_audits'] or any(
                row.get('stage') == 'gripper_closed' for row in task['gripper_command_history']):
            if admitted != {fixture['candidate_id']} or task['selected_grasp_candidate_id'] != fixture['candidate_id']:
                raise ValueError('closed hand lacks the selected compatible nominal lift')
        return []
    except (ValueError, KeyError, TypeError, IndexError, AttributeError) as error:
        return ['frozen carry lift branch: '+str(error)]
