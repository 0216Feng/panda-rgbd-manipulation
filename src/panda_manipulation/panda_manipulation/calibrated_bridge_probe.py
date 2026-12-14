"""Opt-in watched Gazebo connection experiment, never a placement verdict."""
from copy import deepcopy
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from .carry_time_law import ARM, FLAT_STRETCH_RATIO, build_pair, time_ns
from .shared_arm_timing import trajectory_digest
from .transfer_dispatch_guard import POLICY as DISPATCH, rejection_reasons

STEP='joint_calibrated_bridge_probe'
PASSED='calibrated bridge verified; intentional stop before fixed carry'
TAIL='fixed_calibrated_carry_probe'
TAIL_PASSED='fixed calibrated carry verified; intentional stop before descent'
DESCENT_PREVIEW_PASSED='measured descent and release suffix verified; intentional stop before motion'
IDENTITY=('world_sha256','robot_description_sha256','robot_description_semantic_sha256')
START_LIMIT=.005


def require(condition, reason):
    if not condition:raise ValueError(reason)


def path_budget(bridge, carry):
    def metrics(trajectory):
        path=trajectory.joint_trajectory
        require(list(path.joint_names)==ARM and len(path.points)>=2, 'bridge/transfer joint order differs')
        return time_ns(path.points[-1]),sum(dist(a.positions,b.positions) for a,b in zip(path.points,path.points[1:]))
    left,right=metrics(bridge),metrics(carry)
    return dict(policy=DISPATCH,duration_ns=left[0]+right[0],joint_path_rad=left[1]+right[1])


def arm(feedback):
    from .neutral_pre_place import _joints
    values=_joints(feedback['joint_names'],feedback['positions'])
    return [values[n] for n in ARM]


def load(spec):
    from moveit_msgs.msg import Constraints
    from rosidl_runtime_py.set_message import set_message_fields
    from .calibrated_suffix import decode_projected_command, readback_errors
    from .loaded_transfer_watch import readback_errors as watch_errors
    file=Path(spec['path']).resolve(strict=True)
    require(file.name=='result.json' and 'runs' in file.parts and file.stat().st_size<=30_000_000,
            'bridge fixture must be a bounded local capture result')
    raw=file.read_bytes()
    require(sha256(raw).hexdigest()==spec['sha256'], 'bridge fixture result hash differs')
    result=json.loads(raw)
    require(result['final_state']=='SUCCESS' and result['strict_shutdown_verified'] is True,'fixture did not complete cleanly')
    task=result['pipeline_result']
    require(not (readback_errors(task,True)+watch_errors(task)), 'fixture carry evidence did not replay')
    audit=task['calibrated_suffix_audit']
    event,=(e for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER')
    command=decode_projected_command(audit['projected_transfer_command'])
    require(event['executed'] is True and trajectory_digest(command)==event['execution_trajectory_sha256'],
            'fixture command differs from executed carry')
    reference,slower,proof=build_pair(command,ratio=FLAT_STRETCH_RATIO)
    constraints=Constraints()
    set_message_fields(constraints,deepcopy(event['low_attitude_constraints']))
    slower_bridge=spec.get('slower_bridge',False)
    role=spec.get('carry_role','none')
    preview=spec.get('preview_descent',False)
    execute=spec.get('execute_placement',False)
    require(type(slower_bridge) is bool,'bridge timing selection must be boolean')
    require(role in ('none','reference','slower') and (role=='none' or slower_bridge),'fixed carry requires the slower bridge precondition')
    require(type(preview) is bool and (not preview or role!='none'),'descent preview requires a fixed carry')
    require(type(execute) is bool and (not execute or preview),'placement requires the measured descent preview')
    return dict(identity={k:task['start_scene_admission'][k] for k in IDENTITY},candidate=task['selected_grasp_candidate_id'],
        fixture_sha256=spec['sha256'],schedules={'reference':reference,'slower':slower},constraints=constraints,
        geometry_sha256=proof['geometry_sha256'],slower_bridge=slower_bridge,carry_role=role,preview_descent=preview,
        execute_placement=execute)


def slow_bridge(trajectory):
    from rosidl_runtime_py.convert import message_to_ordereddict
    _,slower,law=build_pair(trajectory)
    return slower,dict(law=law,source_sha256=trajectory_digest(trajectory),
                       source=message_to_ordereddict(trajectory),command_sha256=trajectory_digest(slower))


def verify_slow_bridge(certificate, projection, digest, duration):
    from .calibrated_suffix import decode_projected_command
    original=decode_projected_command(certificate['source'])
    command,expected=slow_bridge(original)
    require(certificate==expected and expected['source_sha256']==projection['command_sha256']
            and expected['law']['geometry_sha256']==projection['geometry_sha256']
            and expected['command_sha256']==digest and time_ns(command.joint_trajectory.points[-1])==duration,
            'slower bridge certificate does not replay the exact projected geometry')


def preview_from_tail(operation, record, fresh):
    from .calibrated_suffix import POLICY, verified
    from .computation_budget import BudgetExceeded
    from .loaded_path_precheck import LoadedPathPrecheck
    from .placement_fallback import owned_loaded_state
    from .private_loaded_reverse import verify_anchor
    node=operation.node
    preview=dict(policy=POLICY,anchor=deepcopy(fresh),prediction_floor=len(node.private_prediction_events),
                 checks=[],state='STARTED')
    record['descent_preview']=preview
    errors=(ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded)

    def refused(reason):
        preview.update(state='REFUSED',reason=str(reason))
        node.finish_failed('measured descent preview: '+str(reason))

    def completed(passed,checks,reason):
        if not node.active:return
        preview['checks']=checks
        if not passed:refused(reason);return
        try:
            node.computation_budget.check()
            verify_anchor(node,fresh)
            require(verified(preview,node.private_prediction_events,after_transfer=True),
                    'suffix does not bind the measured endpoint and held scene')
        except errors as error:refused(error);return
        preview['state']='VERIFIED'
        if not record.get('execute_placement',False):
            node.finish_failed(DESCENT_PREVIEW_PASSED)
            return
        from .transfer_spline_projection import await_guarded_anchor
        record['placement_anchor_wait']={}
        def ready():
            state=node.measured_robot_state()
            if state is None:refused('measured state unavailable before descent');return
            node.current_start_state=state
            record['placement_admitted']=True
            node.after_pre_place()
        await_guarded_anchor(node,fresh,record['placement_anchor_wait'],ready,refused)

    try:
        node.computation_budget.check()
        verify_anchor(node,fresh)
        state,_=owned_loaded_state(node)
        joints=state.joint_state
        joints.name=fresh['feedback']['joint_names'];joints.position=fresh['feedback']['positions']
        joints.velocity=[];joints.effort=[]
        trial=LoadedPathPrecheck(node,node.candidate,state,completed,calibrated_suffix=True)
        trial.state=state
        trial.place,trial.pre_place=deepcopy(fresh['place']),deepcopy(fresh['pre_place'])
        preview['checks']=trial.checks
        trial.descent()
    except errors as error:refused(error)


def run(operation, fixture):
    from moveit_msgs.msg import RobotTrajectory
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from .command_clearance import metric_errors,response_report
    from .computation_budget import BudgetExceeded
    from .execution_scene_readback import snapshot_errors
    from .payload_contact_session import scene_snapshot
    from .private_loaded_reverse import execution_anchor,verify_attachment
    from .shared_arm_timing import POLICY,response_timing_errors,response_timing_report
    from .transfer_spline_projection import await_guarded_anchor,project_async,verify_async

    n=operation.node
    record=dict(fixture_sha256=fixture['fixture_sha256'],geometry_sha256=fixture['geometry_sha256'],state='STARTED',
                slower_bridge=fixture['slower_bridge'],carry_role=fixture['carry_role'],
                execute_placement=fixture['execute_placement'])
    operation.audit['bridge_probe']=record
    error_types=(ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded)
    def fail(reason):
        if record['state']=='VERIFIED':record.update(tail_state='REFUSED',tail_reason=str(reason))
        else:record.update(state='REFUSED',reason=str(reason))
        if n.active:n.finish_failed('calibrated bridge probe: '+str(reason))

    schedule=fixture['schedules']
    record['fixed_commands']={role:trajectory_digest(path) for role,path in schedule.items()}
    target=list(schedule['reference'].joint_trajectory.points[0].positions)
    constraints=fixture['constraints']
    source=operation.anchor['source_expected']

    def fixed_carry(current):
        role=fixture['carry_role']
        candidate=schedule[role]
        digest=trajectory_digest(candidate)
        proof=record['fixed_audits'][role]
        record['tail_wait']={}
        operation.anchor=current

        def complete():
            action=n.arm_action_operation.record
            ended=action['terminal_monotonic_s']
            def measured_tail():
                try:
                    fresh=execution_anchor(n)
                    delta=max(abs(a-b) for a,b in zip(arm(fresh['feedback']),candidate.joint_trajectory.points[-1].positions,strict=True))
                    require(delta<=START_LIMIT and min(fresh['joint_received_monotonic_s'],
                        fresh['physical_reference']['sample']['received_monotonic_s'])>ended,
                        'fixed carry endpoint lacks fresh measured convergence')
                    record.update(tail_state='VERIFIED',tail_endpoint=fresh,tail_endpoint_delta_rad=delta)
                    if fixture['preview_descent']:preview_from_tail(operation,record,fresh)
                    else:n.finish_failed(TAIL_PASSED)
                except error_types as error:fail(error)
            verify_attachment(n,'post_fixed_carry_attachment_check',measured_tail,after_monotonic_s=ended)

        def ready():
            try:
                require(proof['command_sha256']==digest and len(n.arm_timing_events)<64, 'fixed carry digest or command capacity differs')
                event=dict(sequence=len(n.arm_timing_events)+1,step=TAIL,phase='ATTACHED_TRANSFER',
                           frozen_spline_guard=proof,source_expected=deepcopy(source),retimed_trajectory_sha256=digest,
                           execution_trajectory_sha256=digest,errors=[],executed=False,controller_commanded=False)
                n.arm_timing_events.append(event)
                n.arm_timing_approved[(TAIL,'ATTACHED_TRANSFER',digest)]=event
                record.update(tail_state='READY',tail_goal=list(candidate.joint_trajectory.points[-1].positions))
                n.handle_successful_trajectory(TAIL,None,candidate,'independently audited frozen carry',complete,
                                               shared_timing_ready=True)
            except error_types as error:fail(error)
        await_guarded_anchor(n,current,record['tail_wait'],ready,fail)

    def after_bridge():
        action=n.arm_action_operation.record
        try:
            require(action['stage']==STEP and action['outcome']=='SUCCESS','bridge has no successful watched action')
            ended=action['terminal_monotonic_s']
        except error_types as error:fail(error);return

        def measured():
            try:
                current=execution_anchor(n)
                require(current['source_event_sequence']==operation.anchor['source_event_sequence']
                        and current['source_expected']==source, 'bridge changed the held owner')
                require(min(current['joint_received_monotonic_s'],current['physical_reference']['sample']['received_monotonic_s'])>ended,
                        'bridge endpoint lacks fresh post-terminal joints or payload')
                outcome=max(abs(a-b) for a,b in zip(arm(current['feedback']),target,strict=True))
                require(outcome<=START_LIMIT,'measured bridge endpoint exceeds fixed start gate')
                record.update(state='MEASURED',endpoint=current,endpoint_delta_rad=outcome,fixed_audits={})
            except error_types as error:fail(error);return

            def checked(role, evidence):
                if not n.active:return
                record['fixed_audits'][role]=evidence
                if role=='reference':
                    verify_async(n,schedule['slower'],constraints,source,lambda proof:checked('slower',proof),fail)
                else:
                    record['state']='VERIFIED'
                    if fixture['carry_role']=='none':n.finish_failed(PASSED)
                    else:fixed_carry(current)
            verify_async(n,schedule['reference'],constraints,source,lambda proof:checked('reference',proof),fail)
        verify_attachment(n,'post_bridge_attachment_check',measured,after_monotonic_s=ended)

    def projected(candidate, projection):
        if not n.active:return
        try:
            if fixture['slower_bridge']:
                candidate,record['time_stretch']=slow_bridge(candidate)
            limit=path_budget(candidate,schedule['slower'])
            require(not rejection_reasons(limit),'; '.join(rejection_reasons(limit)))
            path=candidate.joint_trajectory
            require(list(path.points[0].positions)==record['first_positions'] and list(path.points[-1].positions)==target,
                    'projection changed bridge endpoints')
            record.update(projection=projection,combined_budget=limit,command_sha256=trajectory_digest(candidate))
        except error_types as error:fail(error);return

        def guarded(proof):
            if not n.active:return
            record.update(spline_guard=proof,anchor_wait={})
            def ready():
                digest=record['command_sha256']
                event.update(retimed_trajectory_sha256=digest,execution_trajectory_sha256=digest)
                n.arm_timing_approved[(STEP,'ATTACHED_TRANSFER',digest)]=event
                record['state']='READY'
                n.handle_successful_trajectory(STEP,None,candidate,'watched calibrated bridge',after_bridge,
                                               shared_timing_ready=True)
            await_guarded_anchor(n,operation.anchor,record['anchor_wait'],ready,fail)
        verify_async(n,candidate,constraints,source,guarded,fail)

    def received(response):
        if not n.active:return
        try:
            errors=response_timing_errors(request,response)
            require(not errors,'; '.join(errors))
            observed=scene_snapshot(response.source_scope)
            clearance=response_report(response)
            errors=snapshot_errors(source,observed)+metric_errors(clearance,response.validated_samples)
            if not response.path_constraints_checked:errors.append('bridge retime did not verify attitude constraints')
            event.update(timing=response_timing_report(response),path_constraints_checked=response.path_constraints_checked,
                         source_observed=observed,wall_time_s=response.wall_time_s,
                         validated_samples=response.validated_samples,clearance=clearance,errors=errors)
            require(not errors,'; '.join(errors))
            project_async(n,response.trajectory,projected,fail,calibrated_rest=True)
        except error_types as error:fail(error)

    try:
        n.computation_budget.check()
        require({k:n.start_scene_admission[k] for k in IDENTITY}==fixture['identity']
                and n.candidate['candidate_id']==fixture['candidate'], 'live bridge model, world or grasp differs')
        first=arm(operation.anchor['feedback'])
        delta=max(abs(a-b) for a,b in zip(first,target,strict=True))
        record.update(first_positions=first,target_positions=target,entry_delta_rad=delta)
        require(delta>START_LIMIT,'bridge experiment requires a measured start outside direct entry')
        path=RobotTrajectory()
        path.joint_trajectory.joint_names=ARM
        path.joint_trajectory.points=[JointTrajectoryPoint(positions=q) for q in (first,target)]
        request=RetimeArmTrajectory.Request(arm_timing_policy=POLICY,phase='ATTACHED_TRANSFER',
            command_clearance_policy='phase_world_clearance_v1',trajectory=path,path_constraints=constraints)
        event=dict(sequence=len(n.arm_timing_events)+1,step=STEP,phase='ATTACHED_TRANSFER',
            input_trajectory_sha256=trajectory_digest(path),source_expected=deepcopy(source),
            errors=[],executed=False,controller_commanded=False)
        require(len(n.arm_timing_events)<64,'bridge exceeds arm timing budget')
        n.arm_timing_events.append(event)
        n.call_place_precheck_service(n.arm_retime_client,request,received,fail,timeout_s=7.,remove_pending_on_failure=True)
    except error_types as error:fail(error)


def validate_tail_guard(event):
    from .command_clearance import metric_errors
    from .loaded_transfer_duration import rejection_reasons as duration_errors
    from .transfer_spline_guard import POLICY as GUARD
    proof=event['frozen_spline_guard']
    clearance=proof['clearance']
    require(event['step']==TAIL and event['phase']=='ATTACHED_TRANSFER' and not event['errors']
            and event['controller_commanded'] is True and proof['policy']==GUARD and proof['phase']==event['phase']
            and proof['command_sha256']==event['retimed_trajectory_sha256']==event['execution_trajectory_sha256']
            and proof['sampled_scene_only'] is True and proof['retimed'] is False and 0<=proof['wall_time_s']<=6.15
            and clearance['sampling_rule']=='transfer_spline_knots_and_midpoints_v1'
            and not metric_errors(clearance,proof['validated_samples'])
            and not duration_errors(proof['duration_ns'],clearance['minimum_world_clearance_m']),
            'fixed carry lacks exact independently checked spline evidence')


def verify_record(task, audit):
    from .private_loaded_reverse import attachment_check
    record=audit['bridge_probe']
    execute=record.get('execute_placement',False)
    admitted=record.get('placement_admitted',False)
    require(type(execute) is bool and type(admitted) is bool,'invalid placement admission flags')
    if admitted:
        from .transfer_spline_projection import validate_anchor_wait
        require(execute and record['state']=='VERIFIED' and record['tail_state']=='VERIFIED'
                and record['descent_preview']['state']=='VERIFIED','placement without measured suffix admission')
        validate_anchor_wait(record['placement_anchor_wait'])
    success=task['final_state']=='SUCCESS'
    require((task['final_state']=='FAILED' or success and admitted) and audit['preview_passed'] is False and not audit['checks'],
            'bridge-only task cannot claim normal calibrated placement')
    require(admitted or not any(r['controller_commanded'] and r['phase'] in ('ATTACHED_DESCENT','RELEASED_CLEARANCE','FINISHED_WORLD')
                    for r in task['arm_timing_events']),'preview-only task dispatched a post-transfer command')
    transfers=[r for r in task['arm_timing_events'] if r['phase']=='ATTACHED_TRANSFER' and r['controller_commanded']]
    role=record.get('carry_role','none')
    allowed=([],[STEP]) if role=='none' else ([],[STEP],[STEP,TAIL])
    require(role in ('none','reference','slower') and [e['step'] for e in transfers] in allowed,
            'bridge-only task dispatched a different carry')
    if admitted:
        require(len(transfers)==2 and role!='none','placement without executed fixed carry')
    if success:
        completed={r['step'] for r in task['steps'] if r['success'] is True}
        require({'place_feedback_check','gripper_open','tactile_release_check','release_object_motion_check','return_home'}<=completed
                and all(f'cartesian_place_descent_stage_{i}_of_6' in completed for i in range(1,7))
                and any(r['executed'] and r['phase']=='RELEASED_CLEARANCE' for r in task['arm_timing_events']),
                'full placement lacks executed descent, release, retreat or Home')
    if transfers:
        from .shared_arm_timing import python_command_errors
        event=transfers[0]
        digest=event['execution_trajectory_sha256']
        guard=record['spline_guard']
        slower=record.get('slower_bridge',False)
        require(type(slower) is bool and slower==('time_stretch' in record),'bridge timing profile differs from its evidence')
        if slower:verify_slow_bridge(record['time_stretch'],record['projection'],digest,guard['duration_ns'])
        else:require(record['projection']['command_sha256']==digest,'unscaled bridge differs from the projection')
        require(not python_command_errors(event) and event['path_constraints_checked'] is True
                and guard['sampled_scene_only'] is True and guard['retimed'] is False and guard['phase']=='ATTACHED_TRANSFER'
                and guard['command_sha256']==digest
                and not rejection_reasons(record['combined_budget']),'bridge dispatch lacks original bounds or exact audit')
    if record['state']!='VERIFIED':
        require(len(transfers)<=1 and task.get('failure_reason') not in (PASSED,TAIL_PASSED,DESCENT_PREVIEW_PASSED),
                'unverified bridge used the completed stop reason or dispatched a tail')
        return
    event=transfers[0]
    action,=(r for r in task['arm_action_deadline_events'] if r['stage']==STEP)
    proof=audit['post_bridge_attachment_check']
    post=record['endpoint']
    require((task.get('failure_reason')==PASSED if role=='none' else task.get('failure_reason')!=PASSED)
            and event['executed'] is True and action['outcome']=='SUCCESS'
            and proof['passed'] is True and attachment_check(proof['observation'],proof['nominal_object_pose'],
                proof['original_reference'],proof['owned_model'])==proof, 'bridge terminal or grasp observation differs')
    measured=max(abs(a-b) for a,b in zip(arm(post['feedback']),record['target_positions'],strict=True))
    require(measured==record['endpoint_delta_rad'] and measured<=START_LIMIT and
            min(post['joint_received_monotonic_s'],post['physical_reference']['sample']['received_monotonic_s'])>
            action['terminal_monotonic_s'] and post['source_expected']==audit['anchor']['source_expected']
            and post['source_event_sequence']==audit['anchor']['source_event_sequence'], 'measured bridge endpoint does not replay')
    require(set(record['fixed_audits'])=={'reference','slower'} and all(
        proof['command_sha256']==record['fixed_commands'][kind] and proof['sampled_scene_only'] is True
        for kind,proof in record['fixed_audits'].items()),'fixed schedules lack fresh endpoint audit')
    if len(transfers)==2:
        from .transfer_spline_projection import validate_anchor_wait
        tail=transfers[1]
        validate_tail_guard(tail)
        validate_anchor_wait(record['tail_wait'])
        failed=record.get('tail_state')!='VERIFIED'
        preview=record.get('descent_preview')
        reason=task.get('failure_reason')
        tail_terminal=(reason==TAIL_PASSED if preview is None else
                       admitted or reason==DESCENT_PREVIEW_PASSED or str(reason).startswith('measured descent preview: '))
        require(tail['frozen_spline_guard']==record['fixed_audits'][role] and tail['source_expected']==post['source_expected']
                and tail_terminal is (not failed), 'selected fixed tail or its terminal differs')
        if not failed:
            action,=(r for r in task['arm_action_deadline_events'] if r['stage']==TAIL)
            proof=audit['post_fixed_carry_attachment_check']
            endpoint=record['tail_endpoint']
            delta=max(abs(a-b) for a,b in zip(arm(endpoint['feedback']),record['tail_goal'],strict=True))
            require(tail['executed'] is True and action['outcome']=='SUCCESS' and proof['passed'] is True
                    and attachment_check(proof['observation'],proof['nominal_object_pose'],
                        proof['original_reference'],proof['owned_model'])==proof
                    and delta==record['tail_endpoint_delta_rad'] and delta<=START_LIMIT
                    and min(endpoint['joint_received_monotonic_s'],endpoint['physical_reference']['sample']['received_monotonic_s'])>
                    action['terminal_monotonic_s'] and endpoint['source_expected']==post['source_expected']
                    and endpoint['source_event_sequence']==post['source_event_sequence'], 'fixed carry endpoint did not replay')
            if preview is not None:
                from .calibrated_suffix import verified
                require(preview['anchor']==endpoint,'descent preview did not use actual carry endpoint')
                require((preview['state']=='VERIFIED' and verified(preview,task['private_prediction_events'],after_transfer=True))
                        if admitted or reason==DESCENT_PREVIEW_PASSED else preview['state']=='REFUSED',
                        'descent preview terminal or scoped path evidence differs')
    else:require(task.get('failure_reason') not in (TAIL_PASSED,DESCENT_PREVIEW_PASSED),
                 'fixed carry without dispatch was recorded as verified')
