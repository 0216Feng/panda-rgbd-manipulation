"""Audit the hypothetical detached, open-hand retreat start; never a command."""
from math import isfinite
from sys import float_info

from .execution_scene_readback import snapshot_errors
from .shared_payload_contact import phase_acm, phase_errors
from .velocity_limited_descent import MIN_SUFFIX_CLEARANCE

STAGE = 'release_start_clearance'
REASON = 'private nominal release start clearance below 5 mm'
FINGERS = ('panda_finger_joint1', 'panda_finger_joint2')
JOINTS = {f'panda_joint{i}' for i in range(1, 8)} | set(FINGERS)


def record(response):
    return dict(distance_m=response.release_start_clearance_m,
                robot_body=response.release_start_clearance_robot_body,
                world_object=response.release_start_clearance_world_object,
                moveit_code=int(response.error_code.val),
                trajectory_returned=bool(response.trajectory.joint_trajectory.points
                                         or response.trajectory.multi_dof_joint_trajectory.points))


def errors(event):
    """Regrade the server witness and bind it to the exact predicted ownership."""
    try:
        request = event['request']
        enabled = request.get('measure_release_start_clearance', False)
        value = event.get(STAGE)
        audit = event['source_acquisition_report']
        declined = audit['failure_stage'] == STAGE
        if type(enabled) is not bool:
            raise ValueError('request flag is not boolean')
        if not enabled:
            if value is not None or declined:
                raise ValueError('unrequested release start measurement')
            return []
        from .calibrated_suffix import SERVICE
        source = 'ATTACHED_TRANSFER' if event.get('service') == SERVICE else 'APPROACH_WORLD'
        if (event['mode'] != 2 or request['mode'] != 2
                or event['source_phase'] != source or request['source_phase'] != source
                or event['phase'] != 'RELEASED_CLEARANCE' or request['phase'] != 'RELEASED_CLEARANCE'
                or event['executed'] is not False or request['start_state']['attached_collision_objects']):
            raise ValueError('release start is not the nominal detached retreat')
        joint = request['start_state']['joint_state']
        names, positions = joint['name'], joint['position']
        if (len(names) != 9 or len(positions) != 9 or set(names) != JOINTS
                or any(type(p) not in (int, float) or not isfinite(p) for p in positions)):
            raise ValueError('release start requires nine finite Panda joints')
        fingers = dict(zip(names, positions))
        if not 0 < fingers['panda_finger_joint1'] == fingers['panda_finger_joint2'] <= .04:
            raise ValueError('release start fingers are not planned open')
        if value is None:
            if audit['valid'] or declined or audit['planning_budget_s'] > 0.:
                raise ValueError('nominal retreat proceeded without release start clearance')
            return []
        expected = dict(world=dict(collision_objects=[request['payload']]),
                        robot_state=dict(attached_collision_objects=[]),
                        allowed_collision_matrix=phase_acm(event['source']['allowed_collision_matrix'],
                                                           'RELEASED_CLEARANCE'))
        if snapshot_errors(expected, event['predicted']) or phase_errors(event['predicted'], 'RELEASED_CLEARANCE'):
            raise ValueError('clearance measurement changed the predicted released target or ACM')
        distance = value['distance_m']
        if (type(distance) not in (int, float) or not isfinite(distance)
                or not 0. <= distance < float_info.max
                or any(type(value[k]) is not str or not value[k] for k in ('robot_body', 'world_object'))
                or type(value['moveit_code']) is not int or type(value['trajectory_returned']) is not bool):
            raise ValueError('invalid release start distance or closest pair')
        if declined != (distance < MIN_SUFFIX_CLEARANCE):
            raise ValueError('release start decision differs from the unchanged 5 mm floor')
        if declined and (audit['valid'] is not False or audit['planning_budget_s'] != 0.
                         or event['fraction'] != 0. or value['moveit_code'] != 99999
                         or value['trajectory_returned'] or event['errors'] != [REASON]):
            raise ValueError('refused release start returned planning or trajectory evidence')
        if audit['valid'] and (value['moveit_code'] != 1 or not value['trajectory_returned']):
            raise ValueError('accepted release start has no successful retreat path')
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['nominal release start clearance: ' + str(error)]


def refusal(event):
    from .prediction_source_contract import acquisition_errors
    try:
        return (event['source_acquisition_report']['failure_stage'] == STAGE
                and not acquisition_errors(event['source_acquisition_report'])
                and not snapshot_errors(event['source_expected'], event['source'])
                and not phase_errors(event['source'], 'APPROACH_WORLD')
                and event['source_validation_errors'] == []
                and event['diagnostic_validation_errors'] == []
                and event['goal_clearance_validation_errors'] == []
                and 0. <= event['wall_time_s'] <= 6.15 and not errors(event))
    except (KeyError, ValueError, TypeError, AttributeError):
        return False
