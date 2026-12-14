"""A bounded Python-only perturbation of validated shared tilted grasps."""
from copy import deepcopy
from math import dist

from .geometry import Vector3, pose_from_dict, relative_pose, rotate_vector
from .shared_grasp_candidates import shared_payload

OFFSET_M = .004
PAD_CASE_ID = 'shared_palm_v1_pitch-20_yaw00'
# Frozen model-derived center trial: lateral only, in panda_link0.
CENTER_SHIFT_X_M = -.004309453805903432
POSE_KEYS = ('pre_grasp_pose', 'grasp_pose', 'lift_pose', 'place_pose', 'retreat_pose')


def adjust(candidates,*,pad_case='none'):
    """Change hand depth without moving either object goal or changing the slot order."""
    if pad_case not in ('none','original','centered'):raise ValueError('unknown center pad comparison')
    result = deepcopy(candidates)
    for candidate in result:
        if abs(candidate['grasp_pitch_offset_deg']) != 20.:
            continue
        hand = pose_from_dict(candidate['grasp_pose'])
        delta = rotate_vector(Vector3(0., 0., -OFFSET_M), hand.orientation)
        if pad_case=='centered' and candidate['candidate_id']==PAD_CASE_ID:
            delta=Vector3(delta.x+CENTER_SHIFT_X_M,delta.y,delta.z)
        for key in POSE_KEYS:
            pose = pose_from_dict(candidate[key])
            candidate[key] = pose.translated(delta.x, delta.y, delta.z).as_dict()
        candidate['object_in_hand_pose'] = relative_pose(
            pose_from_dict(candidate['grasp_pose']), pose_from_dict(candidate['object_pose']), 'panda_hand').as_dict()
        candidate['tilted_grasp_standoff_m'] = OFFSET_M
    return result


def readback_errors(task, enabled):
    """Check used approach waypoints and nominal payload against the frozen perturbation."""
    try:
        if task.get('enable_tilted_grasp_standoff', False) is not enabled:
            raise ValueError('requested and effective options differ')
        if not enabled:
            return []
        if task['enable_continuous_loaded_descent'] is not True:
            raise ValueError('standoff requires continuous guarded descent')
        contract = task['shared_grasp_contract']
        source = shared_payload(pose_from_dict(contract['target_center']),
                                pose_from_dict(contract['place_center']), contract['task_geometry_policy'])
        if source['shared_grasp_contract'] != contract:
            raise ValueError('unperturbed input geometry differs')
        pad_case=task.get('center_pad_case','none')
        candidates = {c['candidate_id']: c for c in adjust(source['candidates'],pad_case=pad_case)}
        events = task['private_prediction_events']
        checked = set()
        for row in task['grasp_candidate_prevalidation_results']:
            check = row.get('preclose_approach_check')
            if check is None:
                continue
            candidate = candidates[row['candidate_id']]
            sequence = check['private_prediction_sequence']
            if type(sequence) is not int or not 1 <= sequence <= len(events):
                raise ValueError('approach prediction sequence is invalid')
            event = events[sequence - 1]
            request = event['request']
            targets = [candidate[key] for key in ('pre_grasp_pose', 'grasp_pose')]
            if (event['sequence'] != sequence or event['mode'] != 1 or event['phase'] != 'READY_WORLD'
                    or event['executed'] is not False or request['header']['frame_id'] != targets[0]['frame_id']
                    or request['waypoints'] != [dict(position=p['position'], orientation=p['orientation'])
                                                for p in targets]):
                raise ValueError('approach did not use its declared standoff geometry')
            if check['success'] is True:
                checked.add(row['candidate_id'])
            if pad_case!='none':
                from .attachment_calibration import rotation_distance
                for endpoint in row.get('place_endpoint_checks',[]):
                    if 'private_prediction_sequence' not in endpoint:continue
                    seq=endpoint['private_prediction_sequence']
                    if type(seq)!=int or not 1<=seq<=len(events):raise ValueError('invalid pad placement query')
                    ev=events[seq-1];req=ev['request'];goal,=req['waypoints']
                    hand=candidate['place_pose']
                    if (ev['sequence']!=seq or ev['executed'] or ev['mode']!=0 or ev['phase']!='ATTACHED_DESCENT'
                            or req['header']['frame_id']!=hand['frame_id'] or
                            not dist([hand['position'][k] for k in 'xyz'],[goal['position'][k] for k in 'xyz'])<=1e-8
                            or not rotation_distance(hand,goal)<=1e-7):
                        raise ValueError('placement IK did not use the paired hand transform')
            loaded = row.get('loaded_path_checks', [])
            if loaded and loaded[0]['stage'] == 'lift' and 'private_prediction_sequence' in loaded[0]:
                lift = loaded[0]['private_prediction_sequence']
                if type(lift) is not int or not sequence < lift <= len(events):
                    raise ValueError('loaded pose prediction sequence is invalid')
                payload = events[lift - 1]['request']['payload']
                local = candidate['object_in_hand_pose']
                if (payload['id'] != 'target_cube' or payload['header']['frame_id'] != local['frame_id']
                        or payload['primitive_poses'] != [dict(position=local['position'], orientation=local['orientation'])]):
                    raise ValueError('nominal payload does not bind the adjusted hand transform')
        selected = task.get('selected_grasp_candidate_id')
        if selected and selected not in checked:
            raise ValueError('selected standoff route lacks its checked approach')
        if selected and pad_case!='none' and selected!=PAD_CASE_ID:
            raise ValueError('center comparison selected a different grasp')
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:
        return ['tilted grasp standoff: ' + str(error)]
