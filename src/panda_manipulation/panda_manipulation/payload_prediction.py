"""Checked client for the read-only, private MoveIt scene prediction service."""
from copy import deepcopy
from math import isfinite

from .execution_scene_readback import snapshot_errors, _pose
from .payload_contact_session import scene_snapshot
from .shared_payload_contact import PHASES, phase_acm, phase_errors
from .prediction_source_contract import acquisition_errors, transfer_capacity_errors, TRANSFER_CAPACITY_STAGE


def prediction_request(node, state, payload, phase, mode, *, cartesian=None, plan=None):
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    request = EvaluatePayloadPrediction.Request()
    session = node.payload_contact_session
    if session is None or session.phase is None or session.expected is None or session.busy:
        raise ValueError('verified source contact phase is unavailable')
    request.mode = mode
    request.source_phase = session.phase
    request.phase = phase
    request.start_state = deepcopy(state)
    request.payload = deepcopy(payload)
    if not PHASES[phase][0] and request.payload.header.frame_id == 'panda_link0':
        from rclpy.time import Time
        from .geometry import compose_pose
        transform = node.tf_buffer.lookup_transform('world', 'panda_link0', Time()).transform
        def pose_data(value):
            return dict(position={axis: getattr(value.position, axis) for axis in ('x', 'y', 'z')},
                        orientation={axis: getattr(value.orientation, axis) for axis in ('x', 'y', 'z', 'w')})
        mounting = dict(position={axis: getattr(transform.translation, axis) for axis in ('x', 'y', 'z')},
                        orientation={axis: getattr(transform.rotation, axis) for axis in ('x', 'y', 'z', 'w')})
        normalized = compose_pose(_pose(mounting), _pose(pose_data(request.payload.pose)), 'world')
        for axis in ('x', 'y', 'z'):
            setattr(request.payload.pose.position, axis, getattr(normalized.position, axis))
        for axis in ('x', 'y', 'z', 'w'):
            setattr(request.payload.pose.orientation, axis, getattr(normalized.orientation, axis))
        request.payload.header.frame_id = 'world'
    if cartesian is not None:
        request.header = deepcopy(cartesian.header)
        request.waypoints = deepcopy(cartesian.waypoints)
        request.max_step = cartesian.max_step
        request.velocity_scaling = cartesian.max_velocity_scaling_factor
        request.acceleration_scaling = cartesian.max_acceleration_scaling_factor
    elif plan is not None:
        request.motion_plan_request = deepcopy(plan)
        request.motion_plan_request.num_planning_attempts = 1
        request.motion_plan_request.allowed_planning_time = min(5.0, plan.allowed_planning_time)
        request.velocity_scaling = plan.max_velocity_scaling_factor
        request.acceleration_scaling = plan.max_acceleration_scaling_factor
    else:
        request.velocity_scaling = request.acceleration_scaling = 0.1
    return request


def prediction_response_errors(request, response, source_expected, *, service=None):
    from moveit_msgs.msg import PlanningScene, AttachedCollisionObject
    from rosidl_runtime_py.set_message import set_message_fields
    source = scene_snapshot(response.source_scope)
    predicted = scene_snapshot(response.predicted_scope)
    errors = (_source_reply_errors(request,response,service)
              + snapshot_errors(source_expected, source) + phase_errors(source, request.source_phase))
    expected = PlanningScene()
    set_message_fields(expected.allowed_collision_matrix, deepcopy(phase_acm(source['allowed_collision_matrix'], request.phase)))
    if PHASES[request.phase][0]:
        body = AttachedCollisionObject(link_name='panda_hand')
        body.object = deepcopy(request.payload)
        expected.robot_state.attached_collision_objects = [body]
    else:
        expected.world.collision_objects = [deepcopy(request.payload)]
    errors += snapshot_errors(scene_snapshot(expected), predicted) + phase_errors(predicted, request.phase)
    if (not isfinite(response.wall_time_s) or not 0 <= response.wall_time_s <= 6.15):
        errors.append('private prediction exceeded wall budget')
    if not response.valid or response.error_code.val != 1:
        errors.append(response.reason or 'private prediction rejected')
        return errors
    if not isfinite(response.fraction) or not 0.98 <= response.fraction <= 1:
        errors.append('private prediction is incomplete')
    solution = response.solution
    names = [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2']
    if (len(solution.joint_state.name) != 9 or set(solution.joint_state.name) != set(names) or
            len(solution.joint_state.position) != 9 or
            not all(isfinite(value) for value in solution.joint_state.position)):
        errors.append('private prediction endpoint joint state is invalid')
    endpoint = deepcopy(expected)
    endpoint.robot_state.attached_collision_objects = deepcopy(solution.attached_collision_objects)
    errors += snapshot_errors(scene_snapshot(expected), scene_snapshot(endpoint))
    return errors


def source_acquisition_report(response):
    return {key: getattr(response, key) for key in (
        'source_acquisition', 'source_snapshot_received', 'source_is_diff', 'source_components',
        'source_acquisition_wall_s', 'planning_budget_s', 'failure_stage', 'valid')}


def _source_reply_errors(request,response,service=None):
    audit=source_acquisition_report(response)
    from .prediction_source_contract import reachable_seed_failure
    seed_refused=(audit['failure_stage']=='pre_place_seed' and response.error_code.val==99999
        and not response.trajectory.joint_trajectory.points and not response.trajectory.multi_dof_joint_trajectory.points
        and reachable_seed_failure(service,int(request.mode),request.source_phase,request.phase,response.reason,response.fraction))
    errors=acquisition_errors(audit,seed_refused=seed_refused)+transfer_capacity_errors(audit,mode=int(request.mode),phase=request.phase,
        source_phase=request.source_phase,fraction=response.fraction,wall_s=response.wall_time_s,reason=response.reason)
    if audit['failure_stage']==TRANSFER_CAPACITY_STAGE and (response.error_code.val!=99999
            or response.trajectory.joint_trajectory.points or response.trajectory.multi_dof_joint_trajectory.points):
        errors.append('sample-cap reply must be a failure with no returned trajectory')
    return errors


def call_prediction(node, request, report, complete, failed, *, velocity_limited=False, grasp_quality_ik=False,
                    calibrated_suffix=False, low_attitude=False, reachable_pre_place=False,outside_segment=False):
    from rosidl_runtime_py.convert import message_to_ordereddict
    events = node.private_prediction_events
    if len(events) >= 256:
        failed('private prediction request budget exceeded')
        return
    if getattr(node,'numeric_limits_policy','none')!='none' and request.mode==2:
        from .shared_numeric_limits import record_python_call
        request.motion_plan_request.allowed_planning_time=min(5.,request.motion_plan_request.allowed_planning_time,
            node.computation_budget.check())
        record_python_call(node,request.motion_plan_request,node.computation_budget,'private_prediction',len(events)+1)
    source_expected = deepcopy(node.payload_contact_session.expected)
    event = dict(sequence=len(events) + 1, mode=int(request.mode), source_phase=request.source_phase,
                 phase=request.phase, executed=False, errors=[], source=None, predicted=None,
                 source_expected=deepcopy(source_expected), source_validation_errors=[],
                 source_scene_event_sequence=node.payload_contact_session.events[-1]['sequence'])
    if velocity_limited:
        from .velocity_limited_descent import RESPONSE, service_name
        event['service'] = service_name(node)
    if grasp_quality_ik:
        from .prediction_ik_diagnostics import QUALITY_SERVICE
        event['service'] = QUALITY_SERVICE
    if calibrated_suffix:
        from .calibrated_suffix import SERVICE
        event['service'] = SERVICE
    if low_attitude:
        from .low_attitude_transfer import SERVICE
        event['service'] = SERVICE
    if reachable_pre_place:
        from .neutral_pre_place import REACHABLE_SERVICE
        event['service'] = REACHABLE_SERVICE
    if outside_segment:
        from .outside_route import SERVICE,path_hash
        event['service']=SERVICE
        ref,=request.motion_plan_request.reference_trajectories;path,=ref.joint_trajectory
        event['outside_reference']=dict(fields_sha256=path_hash(path),knots=len(path.points),
            first=list(path.points[0].positions),last=list(path.points[-1].positions),
            encoding='reference array omitted from request summary; typed fields digest retained')
        summary=deepcopy(request);summary.motion_plan_request.reference_trajectories=[]
        raw_request=message_to_ordereddict(summary)
    else:raw_request = deepcopy(message_to_ordereddict(request))

    def normalize(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == 'operation' and isinstance(child, str) and len(child) == 1:
                    value[key] = ord(child)
                else:
                    normalize(child)
        elif isinstance(value, list):
            for child in value:
                normalize(child)

    normalize(raw_request)
    event['request'] = raw_request
    events.append(event)
    report['private_prediction_sequence'] = event['sequence']

    def received(response):
        if not node.active:
            return
        try:
            source = scene_snapshot(response.source_scope)
            audit = source_acquisition_report(response)
            source_errors = (_source_reply_errors(request,response,event.get('service')) + snapshot_errors(source_expected, source)
                             + phase_errors(source, request.source_phase))
            event.update(source=scene_snapshot(response.source_scope),
                         predicted=scene_snapshot(response.predicted_scope),
                         wall_time_s=float(response.wall_time_s), fraction=float(response.fraction),
                         source_acquisition_report=audit, source_validation_errors=source_errors,
                         errors=prediction_response_errors(request, response, source_expected,service=event.get('service')))
            from .prediction_diagnostics import observation, errors as diagnostic_errors
            event['cartesian_diagnostics']=observation(response)
            event['diagnostic_validation_errors']=diagnostic_errors(event['cartesian_diagnostics'],int(request.mode))
            event['errors']+=event['diagnostic_validation_errors']
            from .prediction_ik_diagnostics import observation as ik_observation, errors as ik_errors
            event['ik_diagnostics'] = ik_observation(response)
            event['ik_diagnostic_validation_errors'] = ik_errors(event['ik_diagnostics'], int(request.mode), audit)
            event['errors'] += event['ik_diagnostic_validation_errors']
            from .ik_consistency import observation as consistency_observation,errors as consistency_errors
            event['ik_consistency']=consistency_observation(response)
            solved=dict(zip(response.solution.joint_state.name,response.solution.joint_state.position))
            event['ik_consistency_validation_errors']=consistency_errors(event['ik_consistency'],event['request'],audit,
                event['ik_diagnostics']['available'],solved.get('panda_joint7') if response.valid else None,
                model=getattr(node,'wrist_seed_model',None))
            if response.valid and event['request'].get('ik_joint7_consistency_rad',0.) and 'panda_joint7' not in solved:
                event['ik_consistency_validation_errors'].append('consistent returned RobotState missing joint7')
            event['errors']+=event['ik_consistency_validation_errors']
            from .loaded_placement_margin import observation as goal_observation, observation_errors as goal_errors
            event['palm_goal_clearance']=goal_observation(response)
            event['goal_clearance_validation_errors']=goal_errors(event['palm_goal_clearance'],
                request.measure_palm_goal_clearance,response.valid,int(request.mode),request.phase)
            event['errors']+=event['goal_clearance_validation_errors']
            from .nominal_release_clearance import STAGE, errors as release_errors, record as release_record
            if getattr(response, 'release_start_clearance_available', False):
                event[STAGE] = release_record(response)
            event['release_start_validation_errors'] = release_errors(event)
            if outside_segment:
                reason=response.reason
                if response.valid:
                    prefix='outside reference spline verified; not executed'
                    if not reason.startswith(prefix+' '):raise ValueError('outside segment measurement absent')
                    import json
                    value=json.loads(reason[len(prefix)+1:])
                    if (type(value.get('samples')) is not int or value['samples']!=2*len(path.points)-1 or
                            not isfinite(value['minimum_m']) or value['minimum_m']<.005):
                        raise ValueError('outside segment missing finite clearance or sampling coverage')
                    event['outside_clearance']=value;reason=prefix
                    returned=path_hash(response.trajectory.joint_trajectory)
                    event['outside_reference']['returned_sha256']=returned
                    if returned!=event['outside_reference']['fields_sha256']:
                        raise ValueError('outside checked response changed reference or provenance')
                event['service_reason']=reason
            if velocity_limited:
                event['service_reason'] = response.reason
                if response.valid and response.reason != RESPONSE:
                    event['errors'].append('response does not identify the velocity-limited service')
            if grasp_quality_ik:
                from .prediction_ik_diagnostics import quality_margin_errors, quality_margin_record
                event['service_reason']=response.reason
                event['grasp_ik_quality_margin']=quality_margin_record(response)
                event['errors']+=quality_margin_errors(event)
            if calibrated_suffix and response.valid:
                from .shared_arm_timing import trajectory_digest
                joint = response.solution.joint_state
                event['calibrated_suffix_endpoint'] = dict(name=list(joint.name), position=list(joint.position))
                if request.mode != 0:
                    event['calibrated_suffix_path_sha256'] = trajectory_digest(response.trajectory)
            if reachable_pre_place and response.valid:
                from .neutral_pre_place import REACHABLE_PROOF
                event['service_reason']=response.reason
                if response.reason!=REACHABLE_PROOF:
                    event['errors'].append('reachable pre-place proof missing')
            if low_attitude and response.valid:
                from .low_attitude_transfer import FIELD, PROOF, metrics
                event['service_reason'] = response.reason
                if response.reason != PROOF:
                    raise ValueError('reply does not identify the timed low-attitude service')
                event[FIELD] = metrics(response.trajectory)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            event['errors'] = [str(error)]
            event['source_validation_errors'] = [str(error)]
        if event['source_validation_errors']:
            node.finish_failed('private prediction source: '+ '; '.join(event['source_validation_errors']))
            return
        if event.get('diagnostic_validation_errors'):
            node.finish_failed('private prediction diagnostic evidence: '+ '; '.join(event['diagnostic_validation_errors']))
            return
        if event.get('ik_diagnostic_validation_errors'):
            node.finish_failed('private prediction IK diagnostic evidence: '+ '; '.join(event['ik_diagnostic_validation_errors']))
            return
        if event.get('ik_consistency_validation_errors'):
            node.finish_failed('private prediction IK consistency evidence: '+ '; '.join(event['ik_consistency_validation_errors']))
            return
        if event.get('goal_clearance_validation_errors'):
            node.finish_failed('private prediction goal-clearance evidence: '+ '; '.join(event['goal_clearance_validation_errors']))
            return
        if event.get('release_start_validation_errors'):
            node.finish_failed('private prediction release start: '+ '; '.join(event['release_start_validation_errors']))
            return
        if event['errors']:
            failed('; '.join(event['errors']))
        else:
            if event['phase']=='ATTACHED_TRANSFER':
                from .open_reverse_branch import record_forward_transfer_response
                record_forward_transfer_response(node,event,getattr(response,'trajectory',None))
            complete(response)

    def rejected(reason):
        event['errors'].append(str(reason))
        if node.active:
            node.finish_failed('private prediction source RPC: '+str(reason))

    client = (node.outside_segment_client if outside_segment else node.reachable_pre_place_client if reachable_pre_place else
              node.low_attitude_transfer_client if low_attitude else
              node.calibrated_suffix_client if calibrated_suffix else
              node.reverse_grasp_ik_client if grasp_quality_ik else
              node.velocity_limited_descent_client if velocity_limited else node.payload_prediction_client)
    node.call_place_precheck_service(client, request, received, rejected, timeout_s=7.0)
