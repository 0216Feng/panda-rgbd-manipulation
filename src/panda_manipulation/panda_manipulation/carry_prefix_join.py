"""One watched, bounded joint join before frozen-prefix admission."""
from copy import deepcopy
from math import dist,isfinite

from .carry_prefix_admission import IDENTITY_KEYS,match
from .carry_time_law import ARM,time_ns
from .execution_scene_readback import snapshot_errors

STEP='joint_carry_prefix_join'
POLICY='watched_carry_prefix_join_v1'
MAX_ARC_RAD=.005
MAX_DURATION_NS=2_000_000_000
MAX_ENDPOINT_RAD=.0002


def target_positions(fixture):
    first=fixture['input_trajectory']['joint_trajectory']['points'][0]['positions']
    if len(first)!=7 or any(not isfinite(v) for v in first) or max(
            abs(a-b) for a,b in zip(first,fixture['joint_positions'][:7]))>1e-6:
        raise ValueError('frozen prefix target differs from its measured fixture')
    return first


def start(operation,fixture):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from .computation_budget import BudgetExceeded
    from .private_loaded_reverse import verify_anchor
    from .shared_arm_timing import trajectory_digest
    node=operation.node
    try:
        node.computation_budget.check()
        anchor=verify_anchor(node,operation.anchor)
        identity={key:node.start_scene_admission[key] for key in IDENTITY_KEYS}
        candidate=node.candidate['candidate_id']
        metrics=match(fixture,anchor,identity,candidate)
        record=dict(policy=POLICY,decision='not_required' if metrics['passed'] else 'required',
            initial_anchor=deepcopy(anchor),identity=identity,candidate_id=candidate,initial_metrics=metrics,
            pre_attachment=deepcopy(operation.audit['pre_transfer_attachment_check']))
        operation.audit['prefix_start_join']=record
        if not metrics['passed']:
            if metrics['errors']!=['measured arm differs from frozen start']:
                raise ValueError('; '.join(metrics['errors']))
            first=anchor['feedback']['positions'][:7];target=target_positions(fixture)
            arc=dist(first,target)
            if not 0.<arc<=MAX_ARC_RAD:raise ValueError('measured prefix join exceeds the original diagnostic bound')
            value=RobotTrajectory()
            value.joint_trajectory.joint_names=ARM
            value.joint_trajectory.points=[JointTrajectoryPoint(positions=first),JointTrajectoryPoint(positions=target)]
            record.update(decision='planned',joint_arc_rad=arc,first_positions=first,target_positions=target,
                          input_trajectory_sha256=trajectory_digest(value))
            operation.anchor=anchor
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        node.finish_failed('carry prefix join: '+str(error));return
    if metrics['passed']:
        operation.start_probe();return
    node.handle_successful_trajectory(STEP,None,value,'bounded watched prefix join',lambda:finish(operation,fixture))


def retime_request(node,step,request):
    if step!=STEP:return None
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    from .private_loaded_reverse import verify_anchor
    from .shared_arm_timing import trajectory_digest
    operation=node.private_loaded_execution
    record=operation.audit['prefix_start_join']
    if (not node.enable_carry_prefix_join or request.phase!='ATTACHED_TRANSFER'
            or record['decision']!='planned' or record['input_trajectory_sha256']!=trajectory_digest(request.trajectory)):
        raise ValueError('prefix join retiming owner or path differs')
    verify_anchor(node,operation.anchor)
    set_message_fields(request.path_constraints,deepcopy(node.carry_prefix_fixture['path_constraints']))
    return message_to_ordereddict(request.path_constraints)


def validate_retimed(node,trajectory):
    from .loaded_start_alignment import trajectory_points
    from .shared_arm_timing import trajectory_digest
    record=node.private_loaded_execution.audit['prefix_start_join']
    points,length=trajectory_points(node,trajectory)
    duration=time_ns(trajectory.joint_trajectory.points[-1])
    if (length>MAX_ARC_RAD or not 0<duration<=MAX_DURATION_NS
            or any(abs(a-b)>1e-9 for x,y in ((points[0],record['first_positions']),
                    (points[-1],record['target_positions'])) for a,b in zip(x,y))):
        raise ValueError('retimed prefix join length, duration or endpoints differ')
    record.update(retimed_trajectory_sha256=trajectory_digest(trajectory),retimed_joint_path_rad=length,
                  duration_ns=duration,retimed_points=points)


def finish(operation,fixture):
    from .computation_budget import BudgetExceeded
    from .placement_fallback import owned_loaded_state
    from .private_loaded_reverse import execution_anchor,loaded_state,verify_attachment
    node=operation.node;record=operation.audit['prefix_start_join']
    action=node.arm_action_operation.record
    if action['stage']!=STEP or action['outcome']!='SUCCESS':
        node.finish_failed('prefix join requires a successful owned motion');return
    ended=action['terminal_monotonic_s']

    def measured():
        try:
            node.computation_budget.check()
            proof=operation.audit['post_prefix_join_attachment_check']
            anchor=execution_anchor(node)
            original=record['initial_anchor']
            if (anchor['source_event_sequence']!=original['source_event_sequence']
                    or snapshot_errors(anchor['source_expected'],original['source_expected'])
                    or any(anchor[key]!=original[key] for key in ('place','pre_place'))):
                raise ValueError('prefix join changed loaded owner or task goal')
            metrics=match(fixture,anchor,record['identity'],record['candidate_id'])
            state,_=owned_loaded_state(node)
            values,_=loaded_state(state)
            if (not metrics['passed'] or metrics['arm_delta_rad']>MAX_ENDPOINT_RAD
                    or min(anchor['joint_received_monotonic_s'],anchor['physical_reference']['sample']['received_monotonic_s'])<=ended
                    or any(abs(values[name]-p)>.0001 for name,p in zip(anchor['feedback']['joint_names'],anchor['feedback']['positions']))):
                raise ValueError('measured prefix join endpoint did not settle within the original gate')
            record.update(post_anchor=deepcopy(anchor),post_metrics=metrics,terminal_monotonic_s=ended)
            operation.state=state;operation.anchor=anchor
            operation.audit['anchor']=deepcopy(anchor)
            operation.audit['pre_transfer_attachment_check']=deepcopy(proof)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            node.finish_failed('carry prefix join readback: '+str(error));return
        operation.start_probe()
    verify_attachment(node,'post_prefix_join_attachment_check',measured,after_monotonic_s=ended)


def readback_errors(task,fixture,requested):
    try:
        if type(requested) is not bool or task.get('enable_carry_prefix_join',False) is not requested:
            raise ValueError('actual prefix join option differs')
        audits=[audit for audit in task.get('loaded_reverse_execution_audits',[]) if 'prefix_start_join' in audit]
        timings=[row for row in task.get('arm_timing_events',[]) if row['step']==STEP]
        actions=[row for row in task.get('arm_action_deadline_events',[]) if row['stage']==STEP]
        if not requested:
            if audits or timings or actions:raise ValueError('unrequested prefix join')
            return []
        if not audits:
            if timings or actions:raise ValueError('missing owned prefix join record')
            return []
        audit,=audits;record=audit['prefix_start_join']
        initial=record['initial_anchor']
        expected=match(fixture,initial,record['identity'],record['candidate_id'])
        if record['policy']!=POLICY or record['initial_metrics']!=expected or len(timings)>1 or len(actions)>1:
            raise ValueError('prefix join initial evidence differs')
        downstream='stationary_hold' in audit or 'carry_prefix_admission' in audit
        if record['decision']=='not_required':
            if not expected['passed'] or timings or actions or 'post_anchor' in record:
                raise ValueError('unnecessary prefix join reached execution')
            return []
        if record['decision']=='required':
            if expected['passed'] or timings or actions or downstream:
                raise ValueError('unplanned prefix join continued')
            return []
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        from .shared_arm_timing import python_command_errors,trajectory_digest
        from .pick_plan_pipeline import joint_path_length,normalized_joint_limit_margin
        from .private_loaded_reverse import attachment_check
        first=initial['feedback']['positions'][:7];target=target_positions(fixture)
        value=RobotTrajectory()
        value.joint_trajectory.joint_names=ARM
        value.joint_trajectory.points=[JointTrajectoryPoint(positions=first),JointTrajectoryPoint(positions=target)]
        if (record['decision']!='planned' or expected['errors']!=['measured arm differs from frozen start']
                or record['first_positions']!=first or record['target_positions']!=target
                or record['joint_arc_rad']!=dist(first,target) or not 0.<record['joint_arc_rad']<=MAX_ARC_RAD
                or record['input_trajectory_sha256']!=trajectory_digest(value)):
            raise ValueError('prefix join path or original bounds differ')
        if timings:
            event,=timings
            if (event['phase']!='ATTACHED_TRANSFER' or event['input_trajectory_sha256']!=record['input_trajectory_sha256']
                    or event['prefix_start_join_constraints']!=fixture['path_constraints']):
                raise ValueError('prefix join timing or attitude constraints differ')
            if event['controller_commanded']:
                if (not actions or event['path_constraints_checked'] is not True or python_command_errors(event)
                        or event['retimed_trajectory_sha256']!=record['retimed_trajectory_sha256']):
                    raise ValueError('prefix join dispatched without live path check')
                points=record['retimed_points'];length=joint_path_length(points)
                if (not 0.<length<=MAX_ARC_RAD or not 0<record['duration_ns']<=MAX_DURATION_NS
                        or abs(record['retimed_joint_path_rad']-length)>1e-9
                        or not 2<=len(points)<=4096
                        or any(len(point)!=7 or any(not isfinite(p) for p in point)
                               or normalized_joint_limit_margin(ARM,point)<task['grasp_candidate_prevalidation_min_joint_limit_margin']
                               for point in points)
                        or any(abs(a-b)>1e-9 for x,y in ((points[0],first),(points[-1],target)) for a,b in zip(x,y))):
                    raise ValueError('retimed prefix join path does not replay')
        if 'post_anchor' not in record:
            if downstream:raise ValueError('prefix join continued without remeasurement')
            return []
        action,=actions
        post=record['post_anchor'];ended=record['terminal_monotonic_s']
        proof=audit['post_prefix_join_attachment_check']
        observation=proof['observation']
        metrics=match(fixture,post,record['identity'],record['candidate_id'])
        if (not timings[0]['executed'] or action['outcome']!='SUCCESS' or action['terminal_monotonic_s']!=ended
                or min(observation['joint_received_monotonic_s'],observation['sample']['received_monotonic_s'])<=ended
                or min(post['joint_received_monotonic_s'],post['physical_reference']['sample']['received_monotonic_s'])<=ended
                or not metrics['passed'] or metrics['arm_delta_rad']>MAX_ENDPOINT_RAD or metrics!=record['post_metrics']
                or post['source_event_sequence']!=initial['source_event_sequence']
                or snapshot_errors(post['source_expected'],initial['source_expected'])
                or any(post[key]!=initial[key] for key in ('place','pre_place'))
                or not proof['passed'] or attachment_check(observation,proof['nominal_object_pose'],
                    proof['original_reference'],proof['owned_model'])!=proof
                or any(proof[key]!=record['pre_attachment'][key] for key in ('nominal_object_pose','original_reference','owned_model'))
                or audit['pre_transfer_attachment_check']!=proof):
            raise ValueError('fresh prefix join endpoint or attached owner does not replay')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,OverflowError) as error:
        return ['carry prefix join evidence: '+str(error)]
