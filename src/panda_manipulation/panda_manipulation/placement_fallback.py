"""Request-local descent validation after a loaded OMPL transfer candidate."""
from copy import deepcopy
from math import dist, isfinite

from .payload_contact_session import ros_scene_fields
from .shared_payload_contact import phase_errors


def goal_endpoint_residual(target, actual):
    from .attachment_calibration import rotation_distance
    from .execution_scene_readback import _pose
    _pose(target); _pose(actual)
    if target.get('frame_id') != 'panda_link0' or actual.get('frame_id') != 'panda_link0':
        raise ValueError('direct goal residual requires matching base frames')
    translation = dist(tuple(target['position'][k] for k in 'xyz'),
                       tuple(actual['position'][k] for k in 'xyz'))
    rotation = rotation_distance(target, actual)
    if not isfinite(translation) or not isfinite(rotation):
        raise ValueError('direct goal residual is nonfinite')
    return dict(translation_m=translation, rotation_rad=rotation,
                scope='planned_hand_endpoint_fk_not_measured_physical_pose',
                acceptance_gate_awarded=False)


def owned_loaded_state(node):
    from moveit_msgs.msg import AttachedCollisionObject
    from rosidl_runtime_py.set_message import set_message_fields

    session = node.payload_contact_session
    if (session is None or session.phase != 'ATTACHED_TRANSFER' or session.expected is None
            or session.busy or phase_errors(session.expected, 'ATTACHED_TRANSFER')):
        raise ValueError('placement fallback requires the verified attached-transfer owner')
    fields = ros_scene_fields(session.expected)
    bodies = fields['robot_state']['attached_collision_objects']
    if (fields['world']['collision_objects'] or len(bodies) != 1
            or bodies[0]['object']['id'] != 'target_cube'):
        raise ValueError('placement fallback requires one owned attached target')
    body = AttachedCollisionObject()
    set_message_fields(body, deepcopy(bodies[0]))
    # Keep measured fingers; arm-only OMPL endpoints must not invent an opening.
    base = node.measured_robot_state() if node.execute_trajectories and not node.visualize_only_execution else node.current_start_state
    if base is None:
        raise ValueError('placement fallback joint seed is unavailable')
    names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
    joints = base.joint_state
    if (len(joints.name) != 9 or set(joints.name) != set(names) or len(joints.position) != 9
            or not all(isfinite(p) for p in joints.position) or base.multi_dof_joint_state.joint_names):
        raise ValueError('placement fallback requires nine finite Panda joint positions')
    state = deepcopy(base)
    state.attached_collision_objects = [body]
    return state, body.object


def _owned_endpoint(node, trajectory):
    from .loaded_path_precheck import advance_predicted_state
    state, payload = owned_loaded_state(node)
    path = trajectory.joint_trajectory
    if len(path.joint_names) != 7 or set(path.joint_names) != {f'panda_joint{i}' for i in range(1,8)}:
        raise ValueError('placement fallback trajectory must contain exactly seven arm joints')
    return advance_predicted_state(state, trajectory), payload


def descent_request_for(node, trajectory, cartesian):
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    from .payload_prediction import prediction_request
    if len(cartesian.waypoints) != 2:
        raise ValueError('placement fallback requires alignment and descent waypoints')
    state, payload = _owned_endpoint(node, trajectory)
    return prediction_request(node, state, payload, 'ATTACHED_DESCENT',
                              EvaluatePayloadPrediction.Request.CARTESIAN, cartesian=cartesian)


def prevalidate_direct_retreat(node, trajectory, cartesian, report, complete, failed):
    from moveit_msgs.srv import GetPositionFK
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    from .execution_scene_readback import _pose
    from .geometry import compose_pose
    from .payload_prediction import prediction_request, call_prediction

    state, payload = _owned_endpoint(node, trajectory)
    if len(cartesian.waypoints) != 1 or cartesian.header.frame_id != 'panda_link0':
        raise ValueError('direct retreat requires one base-frame waypoint')
    opening = node.gripper_open_position
    if type(opening) not in (int, float) or not isfinite(opening) or not 0. <= opening <= .04:
        raise ValueError('direct retreat requires a finite bounded finger opening')
    request = GetPositionFK.Request()
    request.header.frame_id = 'panda_link0'
    request.fk_link_names = ['panda_hand']
    request.robot_state = deepcopy(state)

    def received(value):
        if not node.active:
            return
        try:
            if (value.error_code.val != 1 or len(value.pose_stamped) != 1
                    or list(value.fk_link_names) != ['panda_hand']
                    or value.pose_stamped[0].header.frame_id != 'panda_link0'):
                raise ValueError('direct retreat endpoint FK identity failed')
            def pose_data(pose):
                return dict(position={k:getattr(pose.position, k) for k in ('x','y','z')},
                    orientation={k:getattr(pose.orientation, k) for k in ('x','y','z','w')})
            hand = _pose(pose_data(value.pose_stamped[0].pose))
            actual_hand = dict(frame_id='panda_link0', **pose_data(value.pose_stamped[0].pose))
            residual = goal_endpoint_residual(report['target_hand_pose'], actual_hand)
            local = _pose(pose_data(payload.pose))
            placed = compose_pose(hand, local, 'panda_link0')
            released = deepcopy(payload)
            released.header.frame_id = 'panda_link0'
            released.pose = node.to_pose(placed.as_dict())
            predicted = deepcopy(state)
            predicted.attached_collision_objects = []
            for index, name in enumerate(predicted.joint_state.name):
                if name in ('panda_finger_joint1', 'panda_finger_joint2'):
                    predicted.joint_state.position[index] = opening
            query = prediction_request(node, predicted, released, 'RELEASED_CLEARANCE',
                EvaluatePayloadPrediction.Request.CARTESIAN, cartesian=cartesian)
            report.update(release_finger_position_m=opening, actual_hand_pose=dict(
                frame_id='panda_link0', **pose_data(value.pose_stamped[0].pose)),
                released_payload_frame=query.payload.header.frame_id, goal_endpoint_residual=residual)
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            node.finish_failed('direct-place retreat source: ' + str(error))
            return
        call_prediction(node, query, report, complete, failed)

    node.call_place_precheck_service(node.precheck_fk_client, request, received,
        lambda reason: node.finish_failed('direct-place retreat FK: ' + str(reason)))


def direct_retreat_readback(task, *, require_goal_records=False):
    """Report actual query coverage separately from physical task success."""
    errors, completed, seen = [], 0, set()
    checks = task.get('placement_fallback_checks', [])
    events = task.get('private_prediction_events', [])
    if require_goal_records and 'direct_place_goal_requests' not in task:
        errors.append('direct-place goal records missing from current diagnostic')
    if (task.get('direct_place_diagnostic') is not True
            or task.get('use_ompl_for_place') is not True
            or task.get('use_cartesian_pre_place_transfer') is not False
            or task.get('pre_place_goal_requests') != []):
        errors.append('direct-place diagnostic actual route differs')
    if not isinstance(checks, list) or not isinstance(events, list):
        checks, events = [], []
        errors.append('direct-place diagnostic records malformed')
    if not 1 <= len(checks) <= 4:
        errors.append('direct-place diagnostic private query count differs')
    for check in checks:
        try:
            sequence = check['private_prediction_sequence']
            if type(sequence) is not int or not 1 <= sequence <= len(events) or sequence in seen:
                raise ValueError('private sequence differs')
            seen.add(sequence)
            event = events[sequence - 1]; request = event['request']
            if 'direct_place_goal_requests' in task:
                goals = task['direct_place_goal_requests']
                attempt = check['goal_attempt']
                if (not isinstance(goals, list) or not 1 <= len(goals) <= 4
                        or type(attempt) is not int or not 1 <= attempt <= len(goals)):
                    raise ValueError('direct goal attempt binding differs')
                goal = goals[attempt - 1]
                if (type(goal['attempt']) is not int or goal['attempt'] != attempt or goal['executed'] is not False
                        or goal['target_hand_pose'] != check['target_hand_pose']
                        or check['goal_endpoint_residual'] != goal_endpoint_residual(
                            goal['target_hand_pose'], check['actual_hand_pose'])):
                    raise ValueError('direct goal/FK residual binding differs')
                constraints = goal['request']['goal_constraints']
                if (len(constraints) != 1 or len(constraints[0]['position_constraints']) != 1
                        or len(constraints[0]['orientation_constraints']) != 1):
                    raise ValueError('direct pose goal constraints differ')
                position = constraints[0]['position_constraints'][0]
                orientation = constraints[0]['orientation_constraints'][0]
                target = goal['target_hand_pose']
                region = position['constraint_region']
                from .execution_scene_readback import _pose
                _pose(dict(position=target['position'],orientation=orientation['orientation']))
                for pose in region['primitive_poses']:
                    _pose(pose)
                if (position['header']['frame_id'] != target['frame_id']
                        or orientation['header']['frame_id'] != target['frame_id']
                        or position['link_name'] != 'panda_hand' or orientation['link_name'] != 'panda_hand'
                        or region['primitive_poses'] != [dict(position=target['position'],orientation=target['orientation'])]
                        or orientation['orientation'] != target['orientation']
                        or any(type(orientation[f'absolute_{a}_axis_tolerance']) not in (int,float)
                               or not isfinite(orientation[f'absolute_{a}_axis_tolerance'])
                               or orientation[f'absolute_{a}_axis_tolerance'] <= 0. for a in 'xyz')):
                    raise ValueError('direct requested target differs from recorded pose')
            fraction = event['fraction']
            if type(fraction) not in (int,float) or not isfinite(fraction) or not 0. <= fraction <= 1.:
                raise ValueError('private fraction differs')
            joints = request['start_state']['joint_state']
            names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1','panda_finger_joint2']
            if (len(joints['name']) != 9 or set(joints['name']) != set(names)
                    or len(joints['position']) != 9
                    or any(type(v) not in (int,float) or not isfinite(v) for v in joints['position'])):
                raise ValueError('predicted joints differ')
            positions = dict(zip(joints['name'], joints['position']))
            opening = check['release_finger_position_m']
            if (type(opening) not in (int,float) or opening != task['gripper_open_position']
                    or not 0. <= opening <= .04
                    or any(positions[n] != opening for n in names[-2:])):
                raise ValueError('predicted opening differs')
            if (check['stage'] != 'direct_place_retreat' or check['executed'] is not False
                    or type(check['required_fraction']) not in (int,float) or check['required_fraction'] != 1.
                    or type(event['sequence']) is not int or event['sequence'] != sequence
                    or type(event['mode']) is not int or event['mode'] != 1
                    or event['source_phase'] != 'ATTACHED_TRANSFER' or event['phase'] != 'RELEASED_CLEARANCE'
                    or request['source_phase'] != 'ATTACHED_TRANSFER' or request['phase'] != 'RELEASED_CLEARANCE'
                    or request['start_state']['attached_collision_objects'] != []
                    or request['payload']['id'] != 'target_cube'
                    or request['payload']['header']['frame_id'] != 'world'
                    or len(request['waypoints']) != 1 or event['source_validation_errors'] != []
                    or event['source_acquisition_report']['source_snapshot_received'] is not True):
                raise ValueError('released retreat query binding differs')
            if check['success'] is True:
                if (type(check.get('fraction')) not in (int,float) or check['fraction'] != fraction
                        or type(check.get('moveit_error_code')) is not int or check['moveit_error_code'] != 1
                        or fraction != 1. or event['errors'] != []):
                    raise ValueError('completion label differs from private result')
                completed += 1
        except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            errors.append('direct-place diagnostic: ' + str(error))
    exercised = bool(checks and not errors)
    if not completed:
        errors.append('direct-place released retreat did not complete')
    return dict(requested_route='direct_place', private_query_count=len(checks),
        changed_branch_exercised=exercised, changed_branch_completed=exercised and completed > 0,
        completed_private_queries=completed, errors=errors, qualification=False)
