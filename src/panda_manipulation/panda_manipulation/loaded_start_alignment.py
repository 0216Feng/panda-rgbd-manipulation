"""Position and attitude envelopes for a read-only loaded alignment preview."""
from copy import deepcopy
from math import atan2, dist, isfinite, sqrt

from .execution_scene_readback import _pose
from .geometry import Quaternion, quaternion_multiply

POLICY = 'loaded_start_alignment_envelope_v1'
EXECUTION_POLICY = 'watched_loaded_start_alignment_v1'
STEP = 'cartesian_loaded_start_alignment'
POSITION_RADIUS_M = .001
MAX_ROTATION_RAD = .08
AXIS_PADDING_RAD = .008
MAX_JOINT_PATH_RAD = .35
ENDPOINT_ROTATION_RAD = .01


def orientation_components(start, target):
    """Shortest rotation vector in the common base frame."""
    if start['frame_id'] != 'panda_link0' or target['frame_id'] != 'panda_link0':
        raise ValueError('loaded alignment requires base-frame poses')
    first, second = (_pose(pose).orientation.normalized() for pose in (start,target))
    delta = quaternion_multiply(second, Quaternion(-first.x,-first.y,-first.z,first.w))
    vector = (delta.x,delta.y,delta.z)
    norm = sqrt(sum(value*value for value in vector))
    if norm == 0.:
        return (0.,0.,0.)
    scale = 2.*atan2(norm,abs(delta.w))/norm * (1. if delta.w>=0. else -1.)
    return tuple(value*scale for value in vector)


def alignment_constraints(start, target):
    """Constrain all audited states to a 1 mm sphere and a bounded rotation vector."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import BoundingVolume,Constraints,OrientationConstraint,PositionConstraint
    from shape_msgs.msg import SolidPrimitive

    components=orientation_components(start,target)
    if dist(tuple(_pose(start).position.as_dict().values()),tuple(_pose(target).position.as_dict().values()))>1e-9:
        raise ValueError('loaded alignment target must keep the measured hand position')
    tolerances=tuple(abs(value)+AXIS_PADDING_RAD for value in components)
    if sqrt(sum(value*value for value in tolerances))>MAX_ROTATION_RAD:
        raise ValueError('loaded alignment rotation envelope exceeds bound')
    center=Pose()
    center.orientation.w=1.
    for axis in 'xyz':
        setattr(center.position,axis,float(start['position'][axis]))
    volume=BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[POSITION_RADIUS_M])],
                          primitive_poses=[center])
    position=PositionConstraint(link_name='panda_hand',constraint_region=volume,weight=1.)
    position.header.frame_id='panda_link0'
    orientation=OrientationConstraint(link_name='panda_hand',weight=1.,
        parameterization=OrientationConstraint.ROTATION_VECTOR,absolute_x_axis_tolerance=tolerances[0],
        absolute_y_axis_tolerance=tolerances[1],absolute_z_axis_tolerance=tolerances[2])
    orientation.header.frame_id='panda_link0'
    for axis,value in _pose(start).orientation.as_dict().items():
        setattr(orientation.orientation,axis,value)
    return Constraints(name=POLICY,position_constraints=[position],orientation_constraints=[orientation])


def validate_policy(value, *, tilt_profile, watch_policy):
    from .loaded_transfer_orientation import TIGHT_Y_YAW_PROFILE
    if value not in ('none',EXECUTION_POLICY) or value==EXECUTION_POLICY and (
            tilt_profile!=TIGHT_Y_YAW_PROFILE or watch_policy!='owned_loaded_transfer_watch_v1'):
        raise ValueError('loaded start alignment requires the watched tight-Y/yaw diagnostic')
    return value


def needs_alignment(start, target, profile):
    from .loaded_transfer_orientation import AXIS_LIMITS
    return any(abs(value)>limit for value,limit in zip(orientation_components(target,start),AXIS_LIMITS[profile]))


def retime_request(node, step, request):
    if step!=STEP:return None
    from rosidl_runtime_py.convert import message_to_ordereddict
    from .shared_arm_timing import trajectory_digest
    from .private_loaded_reverse import verify_anchor
    op=node.private_loaded_execution;record=op.audit['start_alignment']
    if (node.loaded_start_alignment_policy!=EXECUTION_POLICY or request.phase!='ATTACHED_TRANSFER'
            or record['decision']!='planned' or trajectory_digest(request.trajectory)!=record['trajectory_sha256']):
        raise ValueError('loaded alignment retiming owner or trajectory differs')
    verify_anchor(node,op.anchor)
    request.path_constraints=alignment_constraints(record['start_pose'],record['target'])
    return message_to_ordereddict(request.path_constraints)


def trajectory_points(node, trajectory):
    from .pick_plan_pipeline import joint_path_length,normalized_joint_limit_margin
    from .private_loaded_reverse import ARM
    points=[list(point.positions) for point in trajectory.joint_trajectory.points]
    if (list(trajectory.joint_trajectory.joint_names)!=ARM or not 2<=len(points)<=4096
            or any(len(row)!=7 or any(not isfinite(value) for value in row)
                   or normalized_joint_limit_margin(ARM,row)<node.grasp_candidate_prevalidation_min_joint_limit_margin
                   for row in points)):
        raise ValueError('alignment trajectory violates joint margin or shape')
    length=joint_path_length(points)
    if not 0.<length<=MAX_JOINT_PATH_RAD:raise ValueError('alignment joint path exceeds bound')
    return points,length


def validate_retimed(node, trajectory):
    from .shared_arm_timing import trajectory_digest
    record=node.private_loaded_execution.audit['start_alignment']
    points,length=trajectory_points(node,trajectory)
    old=record['trajectory_points']
    if any(abs(a-b)>1e-9 for x,y in ((points[0],old[0]),(points[-1],old[-1])) for a,b in zip(x,y)):
        raise ValueError('retimed alignment changed endpoints')
    record.update(retimed_joint_path_rad=length,retimed_trajectory_sha256=trajectory_digest(trajectory),
                  retimed_trajectory_points=points)


def start(operation):
    from .computation_budget import BudgetExceeded
    from .payload_prediction import call_prediction,prediction_request
    from .private_loaded_reverse import ARM,FINGERS,loaded_state,verify_anchor
    from .shared_arm_timing import trajectory_digest

    node=operation.node
    def fail(reason):
        if node.active:node.finish_failed('loaded start alignment: '+str(reason))
    try:
        node.computation_budget.check()
        if 'start_alignment' in operation.audit:raise ValueError('alignment already attempted')
        proof=operation.audit['pre_transfer_attachment_check']
        initial=verify_anchor(node,operation.anchor)
        pose=proof['observation']['hand_pose']
        target=dict(frame_id='panda_link0',position=deepcopy(pose['position']),
                    orientation=deepcopy(initial['pre_place']['orientation']))
        required=needs_alignment(pose,initial['pre_place'],node.loaded_transfer_tilt_profile)
        record=dict(policy=EXECUTION_POLICY,initial_anchor=deepcopy(initial),pre_attachment=deepcopy(proof),
                    start_pose=deepcopy(pose),target=target,decision='required' if required else 'not_required')
        operation.audit['start_alignment']=record
        if required:
            alignment_constraints(pose,target)
            values,payload=loaded_state(operation.state)
            measured=dict(zip(proof['observation']['feedback']['joint_names'],proof['observation']['feedback']['positions']))
            if any(abs(values[name]-measured[name])>(.001 if name in ARM else .0001) for name in ARM+FINGERS):
                raise ValueError('alignment start differs from measured FK state')
            query=prediction_request(node,operation.state,payload,'ATTACHED_TRANSFER',1)
            query.header.frame_id='panda_link0';query.waypoints=[node.to_pose(target)]
            query.max_step=.001;query.velocity_scaling=query.acceleration_scaling=.03
            record['prediction']={}
    except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
        fail(error);return
    if not required:
        operation.start_probe();return

    def received(response):
        if not node.active:return
        try:
            node.computation_budget.check()
            verify_anchor(node,operation.anchor)
            if not response.valid or response.fraction!=1.:raise ValueError('alignment path is not complete')
            endpoint,_=loaded_state(response.solution)
            trajectory=response.trajectory
            points,length=trajectory_points(node,trajectory)
            if (any(abs(points[0][i]-values[name])>1e-9 or abs(points[-1][i]-endpoint[name])>1e-9
                           for i,name in enumerate(ARM))
                    or any(endpoint[name]!=values[name] for name in FINGERS)):
                raise ValueError('alignment endpoints or held fingers differ')
            record.update(decision='planned',joint_path_rad=length,trajectory_sha256=trajectory_digest(trajectory),
                          trajectory_points=points)
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            fail(error);return
        node.handle_successful_trajectory(STEP,None,trajectory,'private loaded start alignment',
                                         lambda:finish(operation))
    call_prediction(node,query,record['prediction'],received,fail)


def finish(operation):
    from .attachment_calibration import rotation_distance
    from .computation_budget import BudgetExceeded
    from .execution_scene_readback import snapshot_errors
    from .placement_fallback import owned_loaded_state
    from .private_loaded_reverse import execution_anchor,loaded_state,verify_attachment

    node=operation.node;record=operation.audit['start_alignment']
    action=node.arm_action_operation.record
    if action['stage']!=STEP or action['outcome']!='SUCCESS':
        node.finish_failed('loaded start alignment lacks a successful owned action');return
    ended=action['terminal_monotonic_s']

    def measured():
        try:
            node.computation_budget.check()
            proof=operation.audit['post_start_alignment_attachment_check']
            observation=proof['observation'];pose=observation['hand_pose'];target=record['target']
            distance=dist(tuple(pose['position'].values()),tuple(target['position'].values()))
            rotation=rotation_distance(pose,target)
            if (not 0.<=distance<=POSITION_RADIUS_M or not 0.<=rotation<=ENDPOINT_ROTATION_RAD
                    or needs_alignment(pose,operation.anchor['pre_place'],node.loaded_transfer_tilt_profile)):
                raise ValueError('measured alignment endpoint violates the original transfer entry')
            anchor=execution_anchor(node)
            if (anchor['source_event_sequence']!=operation.anchor['source_event_sequence']
                    or snapshot_errors(anchor['source_expected'],operation.anchor['source_expected'])
                    or any(anchor[key]!=operation.anchor[key] for key in ('place','pre_place'))):
                raise ValueError('alignment changed the loaded owner or task goal')
            state,_=owned_loaded_state(node);values,_=loaded_state(state)
            observed=dict(zip(observation['feedback']['joint_names'],observation['feedback']['positions']))
            if any(abs(values[name]-value)>(.001 if name.startswith('panda_joint') else .0001)
                   for name,value in observed.items()):
                raise ValueError('fresh alignment FK and loaded state differ')
            record.update(post_anchor=deepcopy(anchor),endpoint_error_m=distance,endpoint_error_rad=rotation,
                          terminal_monotonic_s=ended)
            operation.state=state;operation.anchor=anchor
            operation.audit['anchor']=deepcopy(anchor)
            operation.audit['pre_transfer_attachment_check']=deepcopy(proof)
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            node.finish_failed('loaded start alignment readback: '+str(error));return
        operation.start_probe()
    verify_attachment(node,'post_start_alignment_attachment_check',measured,after_monotonic_s=ended)


def readback_errors(task):
    try:
        from .attachment_calibration import rotation_distance
        from .execution_scene_readback import snapshot_errors
        from .pick_plan_pipeline import joint_path_length,normalized_joint_limit_margin
        from .private_loaded_reverse import ARM,attachment_check
        from .shared_arm_timing import python_command_errors

        policy=validate_policy(task.get('loaded_start_alignment_policy','none'),
            tilt_profile=task.get('loaded_transfer_tilt_profile','nominal'),
            watch_policy=task.get('loaded_transfer_watch_policy','none'))
        executions=task.get('loaded_reverse_execution_audits',[])
        records=[audit for audit in executions if 'start_alignment' in audit]
        commands=[row for row in task.get('arm_timing_events',[]) if row['step']==STEP]
        actions=[row for row in task.get('arm_action_deadline_events',[]) if row['stage']==STEP]
        if policy=='none':
            if records or commands or actions:raise ValueError('unrequested loaded start alignment')
            return []
        if len(records)>1 or len(commands)>1 or len(actions)>1:
            raise ValueError('loaded alignment budget exceeded')
        if not records:
            if commands or actions or task.get('final_state')=='SUCCESS':
                raise ValueError('loaded alignment decision missing')
            return []
        audit,=records;record=audit['start_alignment'];initial=record['initial_anchor']
        start_pose,target=record['start_pose'],record['target'];proof=record['pre_attachment']
        required=needs_alignment(start_pose,initial['pre_place'],task['loaded_transfer_tilt_profile'])
        if (record['policy']!=EXECUTION_POLICY or proof['observation']['hand_pose']!=start_pose
                or not proof['passed'] or attachment_check(proof['observation'],proof['nominal_object_pose'],
                    proof['original_reference'],proof['owned_model'])!=proof
                or target!=dict(frame_id='panda_link0',position=start_pose['position'],orientation=initial['pre_place']['orientation'])):
            raise ValueError('alignment target or initial calibrated proof differs')
        if not required:
            if record['decision']!='not_required' or commands or actions:raise ValueError('unnecessary loaded alignment')
            return []
        if record['decision'] not in ('required','planned'):
            raise ValueError('loaded alignment decision differs')
        if record['decision']=='required':
            if commands or actions or audit['whole_suffix_passed']:
                raise ValueError('unplanned alignment reached dispatch or transfer')
            return []
        query=task['private_prediction_events'][record['prediction']['private_prediction_sequence']-1]
        request=query['request']
        if (query['mode']!=1 or query['phase']!='ATTACHED_TRANSFER' or query['source_phase']!='ATTACHED_TRANSFER'
                or query['executed'] or query['errors'] or query['fraction']!=1.
                or snapshot_errors(query['source_expected'],initial['source_expected'])
                or request['header']['frame_id']!='panda_link0'
                or request['waypoints']!=[dict(position=target['position'],orientation=target['orientation'])]
                or request['max_step']!=.001 or request['velocity_scaling']!=.03 or request['acceleration_scaling']!=.03):
            raise ValueError('loaded alignment prediction provenance differs')
        from rosidl_runtime_py.convert import message_to_ordereddict
        expected=message_to_ordereddict(alignment_constraints(start_pose,target))
        if commands:
            event,=commands
            if (event['phase']!='ATTACHED_TRANSFER' or event['loaded_start_alignment_constraints']!=expected
                    or event['input_trajectory_sha256']!=record['trajectory_sha256']):
                raise ValueError('loaded alignment retiming provenance differs')
            if event['controller_commanded']:
                if (not actions or event['path_constraints_checked'] is not True
                        or python_command_errors(event)
                        or event['retimed_trajectory_sha256']!=record['retimed_trajectory_sha256']):
                    raise ValueError('loaded alignment dispatched without envelope or owned monitor')
                for prefix in ('','retimed_'):
                    rows=record[prefix+'trajectory_points'];length=joint_path_length(rows)
                    if (not 2<=len(rows)<=4096 or any(len(row)!=7 or any(not isfinite(v) for v in row)
                            or normalized_joint_limit_margin(ARM,row)<task['grasp_candidate_prevalidation_min_joint_limit_margin']
                            for row in rows)
                            or not 0.<length<=MAX_JOINT_PATH_RAD or abs(length-record[prefix+'joint_path_rad'])>1e-9):
                        raise ValueError('loaded alignment joint path evidence differs')
            elif actions:raise ValueError('loaded alignment action lacks dispatch evidence')
        elif actions:raise ValueError('loaded alignment action lacks retiming evidence')
        if 'post_anchor' not in record:
            if audit['whole_suffix_passed'] or task.get('final_state')=='SUCCESS':
                raise ValueError('loaded transfer proceeded without remeasured alignment')
            return []
        action,=actions
        post=audit['post_start_alignment_attachment_check'];observation=post['observation'];pose=observation['hand_pose']
        ended=record['terminal_monotonic_s'];post_anchor=record['post_anchor']
        next_anchor=audit.get('prefix_start_join',{}).get('initial_anchor',audit['anchor'])
        next_proof=audit.get('prefix_start_join',{}).get('pre_attachment',audit['pre_transfer_attachment_check'])
        distance=dist(tuple(pose['position'].values()),tuple(target['position'].values()))
        rotation=rotation_distance(pose,target)
        if (not commands[0]['executed'] or action['outcome']!='SUCCESS' or action['terminal_monotonic_s']!=ended
                or min(observation['joint_received_monotonic_s'],observation['sample']['received_monotonic_s'])<=ended
                or not post['passed'] or attachment_check(observation,post['nominal_object_pose'],post['original_reference'],post['owned_model'])!=post
                or next_proof!=post
                or any(post[key]!=proof[key] for key in ('original_reference','nominal_object_pose','owned_model'))
                or distance!=record['endpoint_error_m'] or rotation!=record['endpoint_error_rad']
                or distance>POSITION_RADIUS_M or rotation>ENDPOINT_ROTATION_RAD
                or needs_alignment(pose,initial['pre_place'],task['loaded_transfer_tilt_profile'])
                or post_anchor['source_event_sequence']!=initial['source_event_sequence']
                or snapshot_errors(post_anchor['source_expected'],initial['source_expected'])
                or any(post_anchor[key]!=initial[key] for key in ('place','pre_place'))
                or any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(
                    post_anchor['feedback']['positions'],next_anchor['feedback']['positions'])))):
            raise ValueError('loaded alignment measured endpoint or owner differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['loaded start alignment evidence: '+str(error)]
