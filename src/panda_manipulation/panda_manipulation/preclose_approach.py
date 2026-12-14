"""Unmasked planned-open approach admission, distinct from allowed grasp contact."""
from copy import deepcopy
from math import isfinite
from types import SimpleNamespace
import time

from .shared_hand_policy import POLICY as HAND_POLICY, GOALS_M, validate_goals
from .payload_recovery import hand_feedback, SPEC as RECOVERY_ADMISSION

POLICY = 'planned_open_preclose_v1'
RECOVERY_POLICY = 'planned_open_recovery_v1'
ARM = tuple(f'panda_joint{i}' for i in range(1, 8))
FINGERS = ('panda_finger_joint1', 'panda_finger_joint2')
SPEC = dict(policy=POLICY, private_phase='READY_WORLD', finger_position_m=GOALS_M[0],
            required_fraction=1.0, global_scene_modified=False,
            all_candidates_retained=True, physical_success_implied=False)


def required(node):
    return (getattr(node, 'gripper_command_policy', 'legacy') == HAND_POLICY
            and getattr(node, 'payload_contact_policy', 'legacy') != 'legacy')


def planned_open_state(state, opening):
    from moveit_msgs.msg import RobotState
    if type(opening) not in (int, float) or not isfinite(opening) or opening != GOALS_M[0]:
        raise ValueError('preclose admission requires the declared shared open goal')
    names, values = state.joint_state.name, state.joint_state.position
    if (len(names) != len(values) or len(set(names)) != len(names)
            or not set(ARM) <= set(names) <= set(ARM + FINGERS)
            or not all(isfinite(value) for value in values)
            or state.attached_collision_objects or state.multi_dof_joint_state.joint_names):
        raise ValueError('preclose seed must contain all seven finite arm joints and no payload')
    positions = dict(zip(names, values))
    result = RobotState(is_diff=True)
    result.joint_state.header = deepcopy(state.joint_state.header)
    result.joint_state.name = list(ARM + FINGERS)
    result.joint_state.position = [positions[name] for name in ARM] + [opening, opening]
    return result


def request_for(node, state, cartesian):
    from moveit_msgs.msg import CollisionObject
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    from rosidl_runtime_py.set_message import set_message_fields
    from .payload_contact_session import ros_scene_fields
    from .payload_prediction import prediction_request
    if not required(node):
        raise ValueError('planned-open admission requires shared hand and contact policies')
    validate_goals(node.gripper_command_policy, node.gripper_open_position, node.gripper_closed_position)
    seed = planned_open_state(state, node.gripper_open_position)
    session = node.payload_contact_session
    if session is None or session.expected is None:
        raise ValueError('preclose source scene is unavailable')
    fields = ros_scene_fields(session.expected)
    objects = fields['world']['collision_objects']
    if len(objects) != 1 or objects[0]['id'] != 'target_cube' or fields['robot_state']['attached_collision_objects']:
        raise ValueError('preclose requires one verified world payload')
    payload = CollisionObject()
    set_message_fields(payload, deepcopy(objects[0]))
    return prediction_request(node, seed, payload, 'READY_WORLD',
                              EvaluatePayloadPrediction.Request.CARTESIAN, cartesian=cartesian)


def checked_response(request, response):
    """Do not promote a near-complete path that stops before an interfering endpoint."""
    if (response.valid is not True or response.error_code.val != 1
            or not isfinite(response.fraction) or response.fraction != SPEC['required_fraction']):
        raise ValueError(f'unmasked planned-open approach incomplete: fraction={response.fraction}')
    joints = response.solution.joint_state
    if (len(joints.name) != 9 or set(joints.name) != set(ARM + FINGERS)
            or len(joints.position) != 9 or not all(isfinite(v) for v in joints.position)
            or response.solution.attached_collision_objects):
        raise ValueError('preclose endpoint is not a complete world-payload joint state')
    values = dict(zip(joints.name, joints.position))
    if any(values[name] != GOALS_M[0] for name in FINGERS):
        raise ValueError('preclose endpoint fingers differ from the planned open goal')
    path = response.trajectory.joint_trajectory
    if (len(path.joint_names) != 7 or set(path.joint_names) != set(ARM) or len(path.points) < 2
            or any(len(point.positions) != 7 or not all(isfinite(v) for v in point.positions)
                   for point in path.points)
            or any(values[name] != position for name, position in zip(path.joint_names, path.points[-1].positions))):
        raise ValueError('preclose trajectory endpoint differs from complete checked state')
    if request.phase != 'READY_WORLD' or request.start_state != planned_open_state(request.start_state, GOALS_M[0]):
        raise ValueError('preclose request does not bind the planned open state and unmasked phase')
    return SimpleNamespace(fraction=response.fraction, error_code=response.error_code,
                           solution=response.trajectory, preclose_end_state=deepcopy(response.solution),
                           start_state=deepcopy(request.start_state))


def recovery_request_for(node, cartesian):
    """Only the freshly rolled-back world owner may seed a recovery approach."""
    from moveit_msgs.msg import RobotState
    from .shared_hand_execution import measured_feedback
    attempt = node.payload_recovery_attempts[-1]
    session = node.payload_contact_session
    if (attempt['state'] != 'REPROBING' or session.phase != 'APPROACH_WORLD'
            or attempt['candidate_after'] != node.candidate
            or attempt['scene_event_sequence'] != session.events[-1]['sequence']
            or 'recovery' not in session.events[-1]
            or len(cartesian.waypoints) != 1):
        raise ValueError('recovery preclose requires refreshed candidate and verified rollback owner')
    message = deepcopy(node.latest_joint_state)
    feedback = measured_feedback(message, node.get_clock().now().nanoseconds*1e-9,
                                 time.monotonic()-node.latest_joint_state_received_monotonic_s)
    hand_feedback(feedback, RECOVERY_ADMISSION['maximum_age_s'])
    state = RobotState(is_diff=True)
    state.joint_state.header = deepcopy(message.header)
    state.joint_state.name = list(feedback['joint_names'])
    state.joint_state.position = list(feedback['positions'])
    return request_for(node, state, cartesian), feedback


def endpoint_record(request, response):
    value = checked_response(request, response)
    return value, dict(success=True, fraction=float(response.fraction), reason='unmasked complete approach',
        endpoint_joint_names=list(response.solution.joint_state.name),
        endpoint_joint_positions=list(response.solution.joint_state.position),
        trajectory_end_names=list(response.trajectory.joint_trajectory.joint_names),
        trajectory_end_positions=list(response.trajectory.joint_trajectory.points[-1].positions))


def eligible(node, result):
    if not required(node):
        return True
    check = result.get('preclose_approach_check', {})
    return (result.get('preclose_approach_valid') is True and check.get('policy') == POLICY
            and check.get('success') is True and check.get('fraction') == SPEC['required_fraction'])


def _record_event(check, events, waypoint_count):
    if any(type(check.get(key)) is not type(value) or check[key] != value for key, value in SPEC.items()):
        raise ValueError('preclose geometry contract differs')
    sequence = check['private_prediction_sequence']
    if type(sequence) is not int or not 1 <= sequence <= len(events):
        raise ValueError('preclose prediction binding missing')
    event = events[sequence - 1]
    request = event['request']
    state = request['start_state']
    joints = state['joint_state']
    names, positions = joints['name'], joints['position']
    if (event['sequence'] != sequence or event['mode'] != 1 or request['mode'] != 1
            or event['phase'] != 'READY_WORLD' or request['phase'] != 'READY_WORLD'
            or event['executed'] is not False or check['executed'] is not False
            or state['is_diff'] is not True or state['attached_collision_objects']
            or state['multi_dof_joint_state']['joint_names']
            or names != list(ARM + FINGERS) or len(positions) != 9
            or any(type(v) not in (int, float) or not isfinite(v) for v in positions)
            or positions[-2:] != [GOALS_M[0]] * 2 or len(request['waypoints']) != waypoint_count):
        raise ValueError('preclose request state, path or unmasked phase differs')
    if check['success'] is True:
        if (check['fraction'] != 1.0 or event['fraction'] != 1.0 or event['errors']
                or event['source_validation_errors'] or event['source_acquisition_report']['valid'] is not True):
            raise ValueError('rejected or incomplete preclose was promoted')
        endpoint_names, endpoint_positions = check['endpoint_joint_names'], check['endpoint_joint_positions']
        path_names, path_positions = check['trajectory_end_names'], check['trajectory_end_positions']
        if (len(endpoint_names) != 9 or set(endpoint_names) != set(ARM + FINGERS)
                or len(endpoint_positions) != 9 or len(path_names) != 7 or set(path_names) != set(ARM)
                or len(path_positions) != 7 or any(type(v) not in (int, float) or not isfinite(v)
                                                  for v in endpoint_positions + path_positions)):
            raise ValueError('preclose complete endpoint record differs')
        endpoint = dict(zip(endpoint_names, endpoint_positions))
        if (any(endpoint[name] != GOALS_M[0] for name in FINGERS)
                or any(endpoint[name] != value for name, value in zip(path_names, path_positions))):
            raise ValueError('preclose endpoint hand/path consistency differs')
    elif check['success'] is not False or not check.get('reason'):
        raise ValueError('failed preclose result lost its rejection')
    return event


def recovery_readback_errors(result):
    if result.get('payload_recovery_policy', 'none') == 'none':
        return []
    try:
        if result['recovery_preclose_approach_policy'] != RECOVERY_POLICY:
            raise ValueError('refreshed recovery admission policy missing or differs')
        checks, attempts = result['recovery_preclose_approach_checks'], result['payload_recovery_attempts']
        if not isinstance(checks, list) or not isinstance(attempts, list):
            raise ValueError('recovery admission records missing')
        for index, check in enumerate(checks):
            event = _record_event(check, result['private_prediction_events'], 1)
            attempt_number = check['attempt']
            if type(attempt_number) is not int or not 1 <= attempt_number <= len(attempts):
                raise ValueError('recovery admission attempt binding differs')
            attempt = attempts[attempt_number - 1]
            sequence = attempt['scene_event_sequence']
            if type(sequence) is not int or not 1 <= sequence <= len(result['payload_contact_events']):
                raise ValueError('recovery rollback scene sequence differs')
            rollback = result['payload_contact_events'][sequence - 1]
            target = attempt['candidate_after']['grasp_pose']
            feedback = check['measured_feedback']
            hand_feedback(feedback, RECOVERY_ADMISSION['maximum_age_s'])
            start_joints = event['request']['start_state']['joint_state']
            stamp = start_joints['header']['stamp']
            if (check['candidate_id'] != attempt['candidate_after']['candidate_id']
                    or check['scene_event_sequence'] != sequence or rollback['sequence'] != sequence
                    or 'recovery' not in rollback or event['source_scene_event_sequence'] != sequence
                    or event['source_phase'] != 'APPROACH_WORLD'
                    or event['request']['source_phase'] != 'APPROACH_WORLD'
                    or event['request']['payload'] != rollback['expected']['world']['collision_objects'][0]
                    or start_joints['position'][:7] != feedback['positions'][:7]
                    or stamp['sec']*1000000000+stamp['nanosec'] != feedback['stamp_ns']
                    or event['request']['header']['frame_id'] != target['frame_id']
                    or event['request']['waypoints'] != [dict(position=target['position'], orientation=target['orientation'])]):
                raise ValueError('recovery admission uses stale candidate, payload or rollback source')
            if 'motion_step_index' in check:
                step_index = check['motion_step_index']
                if (type(step_index) is not int or step_index < 0 or check['success'] is not True
                        or attempt['preclose_check_index'] != index or attempt['reapproach_step_index'] != step_index
                        or result['steps'][step_index]['step'] != 'cartesian_grasp_recovery_reapproach'
                        or result['steps'][step_index]['success'] is not True
                        or result['steps'][step_index]['reason'] != 'fraction=1.000, executed'):
                    raise ValueError('recovery admission controller motion binding differs')
        if result['final_state'] == 'SUCCESS':
            for attempt in attempts:
                index = attempt['preclose_check_index']
                if (type(index) is not int or not 0 <= index < len(checks)
                        or checks[index]['attempt'] != attempt['attempt']
                        or checks[index]['success'] is not True
                        or checks[index]['motion_step_index'] != attempt['reapproach_step_index']):
                    raise ValueError('successful recovery lacks fresh complete preclose admission')
        return []
    except (KeyError, TypeError, AttributeError, ValueError, IndexError) as error:
        return ['planned-open recovery evidence: ' + str(error)]


def readback_errors(result):
    """Bind successful admission to recorded unmasked private requests, not labels alone."""
    try:
        if result['preclose_approach_policy'] != POLICY:
            raise ValueError('planned-open admission policy missing or differs')
        validate_goals(result['gripper_command_policy'], result['gripper_open_position'], result['gripper_closed_position'])
        records = result['grasp_candidate_prevalidation_results']
        events = result['private_prediction_events']
        if not isinstance(records, list) or not isinstance(events, list):
            raise ValueError('preclose result or prediction records missing')
        passed = []
        for row in records:
            check = row.get('preclose_approach_check')
            if check is None:
                continue  # An OMPL failure may not reach Cartesian admission.
            _record_event(check, events, 2)
            if check['success'] is True:
                if row.get('preclose_approach_valid') is not True:
                    raise ValueError('rejected or incomplete preclose was promoted')
                passed.append(row.get('candidate_id'))
            elif row.get('preclose_approach_valid') is not False:
                raise ValueError('failed preclose result lost its rejection')
        if result['final_state'] == 'SUCCESS' and (result['selected_grasp_candidate_id'] not in passed
                or result['selected_grasp_candidate_metrics'].get('preclose_approach_valid') is not True):
            raise ValueError('selected candidate lacks successful planned-open admission')
        return recovery_readback_errors(result)
    except (KeyError, TypeError, AttributeError, ValueError, IndexError) as error:
        return ['planned-open preclose evidence: ' + str(error)]
