"""One opt-in object-frame palm candidate set for Python and native MTC."""

from copy import deepcopy
from math import isfinite, pi, radians

from .geometry import (
    PoseSpec, Quaternion, Vector3, compose_pose, quaternion_from_euler,
    quaternion_multiply, relative_pose, rotate_vector,
)
from .grasp import GraspSequence
from .shared_nominal_geometry import POLICY as GEOMETRY_POLICY, SPEC as GEOMETRY_SPEC, validate_policy


POLICY = 'shared_palm_v1'
PITCHES_DEG = (0.0, -20.0, 20.0)
YAWS_DEG = tuple(float(index * 45) for index in range(8))
PALM_OFFSET_M = 0.115


def object_frame_candidates():
    rows = []
    for pitch in PITCHES_DEG:
        for index, yaw in enumerate(YAWS_DEG):
            rotation = quaternion_multiply(
                quaternion_from_euler(pi, 0.0, radians(yaw)),
                quaternion_from_euler(0.0, radians(pitch), 0.0),
            ).normalized()
            offset = rotate_vector(Vector3(0.0, 0.0, -PALM_OFFSET_M), rotation)
            rows.append((f'{POLICY}_pitch{int(pitch):+d}_yaw{index:02d}', yaw, pitch,
                         PoseSpec('target_cube', offset, rotation)))
    return rows


def native_parameters():
    rows = object_frame_candidates()
    return {
        'shared_grasp_ids': [row[0] for row in rows],
        'shared_grasp_pose_values': [value for row in rows for value in (
            row[3].position.x, row[3].position.y, row[3].position.z,
            row[3].orientation.x, row[3].orientation.y, row[3].orientation.z,
            row[3].orientation.w,
        )],
    }


def center_pose(pose):
    if pose.frame_id != 'panda_link0' or any(
            type(value) not in (int, float) or not isfinite(value)
            for value in (pose.position.x, pose.position.y, pose.position.z,
                          pose.orientation.x, pose.orientation.y, pose.orientation.z,
                          pose.orientation.w)):
        raise ValueError('shared grasp requires finite panda_link0 center coordinates')
    if sum(value * value for value in (pose.orientation.x, pose.orientation.y,
                                      pose.orientation.z, pose.orientation.w)) < 1e-12:
        raise ValueError('shared grasp input quaternion is invalid')
    # This is an upright-box prior, not an observed six-dimensional orientation.
    return PoseSpec(pose.frame_id, pose.position, Quaternion(0.0, 0.0, 0.0, 1.0))


def shared_payload(target, place, geometry_policy='legacy'):
    validate_policy(geometry_policy)
    target, place = center_pose(target), center_pose(place)
    candidates = []
    for identifier, yaw, pitch, local in object_frame_candidates():
        grasp = compose_pose(target, local, target.frame_id)
        backward = rotate_vector(Vector3(0.0, 0.0, -0.08), grasp.orientation)
        pre = grasp.translated(backward.x, backward.y, backward.z)
        lift = grasp.translated(0.0, 0.0, GEOMETRY_SPEC['lift_total_m'] if geometry_policy == GEOMETRY_POLICY else 0.10)
        placed_hand = compose_pose(place, local, place.frame_id)
        retreat = (placed_hand.translated(0., 0., GEOMETRY_SPEC['retreat_m']) if geometry_policy == GEOMETRY_POLICY
                   else placed_hand.translated(backward.x, backward.y, backward.z))
        candidate = GraspSequence(
            identifier, target, relative_pose(grasp, target, 'panda_hand'),
            pre, grasp, lift, placed_hand, retreat, 1.0,
        ).as_dict()
        candidate.update(shared_grasp_policy=POLICY, orientation_yaw_offset_deg=yaw,
                         grasp_pitch_offset_deg=pitch)
        candidates.append(candidate)
    payload = {
        'selected_candidate_id': candidates[0]['candidate_id'],
        'candidates': candidates,
        'shared_grasp_contract': {'schema_version': 1, 'policy': POLICY,
                                  'target_center': target.as_dict(), 'place_center': place.as_dict(),
                                  **native_parameters()},
    }
    if geometry_policy == GEOMETRY_POLICY:
        payload['shared_grasp_contract'].update(task_geometry_policy=geometry_policy,
                                               shared_geometry_contract=deepcopy(GEOMETRY_SPEC))
    return payload


def controlled_shared_payload(message, ros_now_s, received_age_s, snapshot, place, geometry_policy):
    """Use the live sample only to admit the already-bound target snapshot."""
    from .controlled_target_snapshot import live_guard_record, target_pose

    guard = live_guard_record(message, ros_now_s, received_age_s, snapshot)
    payload = shared_payload(target_pose(snapshot), place, geometry_policy)
    payload.update(controlled_target_snapshot=snapshot, controlled_live_guard=guard)
    return payload


def validate_shared_payload(payload):
    from .geometry import pose_from_dict
    try:
        payload=deepcopy(payload)
        snapshot=payload.pop('controlled_target_snapshot',None)
        guard=payload.pop('controlled_live_guard',None)
        if snapshot is not None or guard is not None:
            from .controlled_target_snapshot import validate_snapshot,validate_live_guard,target_pose
            validate_snapshot(snapshot)
            validate_live_guard(guard,snapshot)
            if pose_from_dict(payload['shared_grasp_contract']['target_center'])!=center_pose(target_pose(snapshot)):
                raise ValueError('controlled input does not bind shared candidate center')
        def validate_values(value):
            if isinstance(value, dict):
                for item in value.values():
                    validate_values(item)
            elif isinstance(value, list):
                for item in value:
                    validate_values(item)
            elif type(value) in (int, float):
                if not isfinite(value):
                    raise ValueError('nonfinite shared candidate value')
            elif type(value) is not str:
                raise ValueError('invalid shared candidate value type')
        validate_values(payload)
        contract = payload['shared_grasp_contract']
        if type(contract['schema_version']) is not int or contract['schema_version'] != 1:
            raise ValueError('shared grasp schema must be one')
        expected = shared_payload(pose_from_dict(contract['target_center']),
                                  pose_from_dict(contract['place_center']), contract.get('task_geometry_policy', 'legacy'))
        if payload != expected:
            raise ValueError('shared grasp candidates differ from the frozen geometry')
        return deepcopy(expected['candidates'])
    except (KeyError, TypeError, AttributeError, OverflowError) as error:
        raise ValueError('shared grasp payload is malformed') from error


def native_readback_errors(result):
    expected = native_parameters()
    values = result.get('shared_grasp_pose_values')
    if (result.get('grasp_candidate_policy') != POLICY or
            result.get('shared_grasp_ids') != expected['shared_grasp_ids'] or
            not isinstance(values, list) or len(values) != 168 or
            any(type(value) not in (int, float) or not isfinite(value) for value in values) or
            any(abs(actual - wanted) > 1e-8 for actual, wanted in zip(values, expected['shared_grasp_pose_values'])) or
            result.get('shared_grasp_endpoint_verified') is not True or
            result.get('shared_grasp_selected_id') not in expected['shared_grasp_ids']):
        return ['native shared candidate readback or approach endpoint differs']
    return []
