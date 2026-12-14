"""Bounded pre-dispatch duration screen for the flat-pad carry experiment."""
from copy import deepcopy
from math import dist,isfinite
import re

from .carry_time_law import FLAT_STRETCH_RATIO,build_pair,time_ns
from .command_clearance import metric_errors,response_report
from .execution_scene_readback import snapshot_errors
from .shared_arm_timing import response_timing_errors,trajectory_digest

POLICY='flat_loaded_transfer_duration_v1'
MAXIMUM_DURATION_NS=40_000_000_000
MINIMUM_CLEARANCE_M=.006731313470075433
PREFERRED_SEED=2
STEP='ompl_to_pre_place'
RETRY_YIELD_S=.05
TIME_STRETCH_POLICY='flat_loaded_uniform_21_20_v1'
SPEC=dict(policy=POLICY,maximum_duration_ns=MAXIMUM_DURATION_NS,minimum_clearance_m=MINIMUM_CLEARANCE_M,
          preferred_measured_seed=PREFERRED_SEED,maximum_branches=3,original_wall_deadline_s=60.,
          no_motion_from_screen=True,whole_suffix_required=True)


def prioritize(branches):
    return sorted(branches[:3],key=lambda row:row['seed_index']!=PREFERRED_SEED)


def rejection_reasons(duration_ns, clearance_m):
    if (type(duration_ns) is not int or duration_ns<=0 or type(clearance_m) not in (int,float)
            or not isfinite(clearance_m) or clearance_m<0.):
        raise ValueError('transfer duration or clearance evidence invalid')
    reasons=[]
    if duration_ns>MAXIMUM_DURATION_NS:reasons.append('retimed transfer exceeds 40 simulated seconds')
    if clearance_m<MINIMUM_CLEARANCE_M:reasons.append('retimed transfer clearance below reference floor')
    return reasons


def command_schedule(trajectory,enabled):
    if not enabled:return trajectory,{}
    reference,command,proof=build_pair(trajectory,ratio=FLAT_STRETCH_RATIO)
    return command,dict(policy=TIME_STRETCH_POLICY,ratio=proof['ratio'],
        source_duration_ns=proof['source_duration_ns'],reference_duration_ns=proof['reference_duration_ns'],
        command_duration_ns=proof['slower_duration_ns'],maximum_time_adjustment_ns=proof['maximum_reference_time_adjustment_ns'],
        geometry_sha256=proof['geometry_sha256'],source_sha256=trajectory_digest(trajectory),
        reference_sha256=trajectory_digest(reference),command_sha256=trajectory_digest(command))


def validate_schedule(proof,expected_command,expected_duration):
    expected={'policy','ratio','source_duration_ns','reference_duration_ns','command_duration_ns',
        'maximum_time_adjustment_ns','geometry_sha256','source_sha256','reference_sha256','command_sha256'}
    if (set(proof)!=expected or proof['policy']!=TIME_STRETCH_POLICY or proof['ratio']!=list(FLAT_STRETCH_RATIO)
            or any(type(proof[key]) is not int for key in ('source_duration_ns','reference_duration_ns','command_duration_ns',
                                                          'maximum_time_adjustment_ns'))
            or not 0<=proof['maximum_time_adjustment_ns']<=10 or proof['source_duration_ns']<=0
            or abs(proof['source_duration_ns']-proof['reference_duration_ns'])>proof['maximum_time_adjustment_ns']
            or proof['command_duration_ns']*20!=proof['reference_duration_ns']*21
            or proof['command_duration_ns']!=expected_duration or proof['command_sha256']!=expected_command
            or any(not re.fullmatch('[0-9a-f]{64}',proof[key]) for key in ('geometry_sha256','source_sha256','reference_sha256',
                                                                        'command_sha256'))):
        raise ValueError('flat transfer time stretch evidence differs from its approved schedule')


def validate_calibrated_stretch_scope(*, calibrated, low_attitude, watch, clock, clearance, fixed_prefix,
                                      legacy_duration_screen=False):
    from .loaded_transfer_watch import ACQUISITION_CLOCK, POLICY as WATCH
    if (not calibrated or not low_attitude or watch!=WATCH or clock!=ACQUISITION_CLOCK
            or clearance!='phase_world_clearance_v1' or fixed_prefix or legacy_duration_screen):
        raise ValueError('calibrated timing requires stamped low-attitude carry without a fixed prefix')


def validate_calibrated_stretch(event):
    from .transfer_spline_guard import POLICY as GUARD
    proof=event['time_stretch']
    guard=event['calibrated_time_stretch_guard']
    digest=event['retimed_trajectory_sha256']
    duration=event['retimed_duration_ns']
    validate_schedule(proof,digest,duration)
    clearance=guard['clearance']
    if (event['step']!=STEP or event['phase']!='ATTACHED_TRANSFER'
            or event['path_constraints_checked'] is not True
            or proof['source_sha256']!=event['unstretched_trajectory_sha256']
            or guard['policy']!=GUARD or guard['phase']!=event['phase']
            or guard['command_sha256']!=digest or guard['duration_ns']!=duration
            or guard['retimed'] is not False or guard['sampled_scene_only'] is not True
            or not 0.<=guard['wall_time_s']<=6.15
            or clearance['sampling_rule']!='transfer_spline_knots_and_midpoints_v1'
            or metric_errors(clearance,guard['validated_samples'])
            or rejection_reasons(duration,clearance['minimum_world_clearance_m'])):
        raise ValueError('calibrated time stretch lacks exact guarded spline evidence')


def defer_retry(operation,report,try_next):
    """Let queued feedback callbacks run before rechecking the same anchor."""
    from time import monotonic
    from rclpy.clock import Clock,ClockType
    from .computation_budget import BudgetExceeded

    node=operation.node
    proof=report['duration_screen']
    if proof['outcome']!='REJECTED' or 'retry_yield' in proof:
        node.finish_failed('transfer duration retry lacks a unique quality rejection');return
    try:
        node.computation_budget.admit('private_transfer_duration_retry_yield')
        timing=dict(period_s=RETRY_YIELD_S,scheduled_monotonic_s=monotonic(),resumed_monotonic_s=None)
        proof['retry_yield']=timing
        fired=False
        def resume():
            nonlocal fired
            if fired:return
            fired=True
            timer.cancel();node.destroy_timer(timer)
            if not node.active:return
            timing['resumed_monotonic_s']=monotonic()
            try_next()  # The normal branch entry checks budget and the unchanged held anchor again.
        timer=node.create_timer(RETRY_YIELD_S,resume,clock=Clock(clock_type=ClockType.STEADY_TIME))
    except (ValueError,TypeError,AttributeError,BudgetExceeded) as error:
        node.finish_failed('private transfer duration retry yield: '+str(error))


def screen(operation,trial,report,continue_suffix,try_next):
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from rosidl_runtime_py.set_message import set_message_fields
    from .computation_budget import BudgetExceeded
    from .payload_contact_session import scene_snapshot
    from .private_loaded_reverse import verify_anchor

    node=operation.node
    record=dict(policy=POLICY,outcome='PENDING',errors=[])
    report['duration_screen']=record
    report['checks']=deepcopy(trial.checks)

    def fail(reason):
        record.update(outcome='FAILED',errors=[str(reason)])
        node.finish_failed('private transfer duration screen: '+str(reason))

    try:
        node.computation_budget.admit('private_transfer_duration_screen')
        current=verify_anchor(node,operation.anchor)
        path=trial.trajectories['transfer']
        transfer,=trial.checks
        sequence=transfer['private_prediction_sequence']
        constraints=transfer['loaded_transfer_orientation']['constraints']
        if type(sequence) is not int or not 1<=sequence<=len(node.private_prediction_events):
            raise ValueError('transfer screen lacks a measured transfer query')
        event=node.private_prediction_events[sequence-1];query=event['request']
        if (event['sequence']!=sequence or event['mode']!=2 or event['errors'] or event['executed'] is not False
                or query['phase']!='ATTACHED_TRANSFER' or query['source_phase']!='ATTACHED_TRANSFER'
                or query['motion_plan_request']['path_constraints']!=constraints
                or node.payload_contact_session.phase!='ATTACHED_TRANSFER'):
            raise ValueError('transfer screen owner or path constraints differ')
        request=RetimeArmTrajectory.Request(arm_timing_policy='shared_arm_timing_v1',phase='ATTACHED_TRANSFER',
                                          command_clearance_policy='phase_world_clearance_v1',trajectory=deepcopy(path))
        set_message_fields(request.path_constraints,deepcopy(constraints))
        record.update(query_sequence=sequence,source_event_sequence=current['source_event_sequence'],
                      input_sha256=trajectory_digest(path),constraints=deepcopy(constraints))
        hint=transfer.get('geometric_hint')
        if hint and hint['applied'] and hint['output_trajectory_sha256']!=record['input_sha256']:
            raise ValueError('retime request differs from the prepared hint geometry')
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
        fail(error);return

    def received(response):
        if not node.active:return
        try:
            node.computation_budget.check();verify_anchor(node,operation.anchor)
            errors=response_timing_errors(request,response)+snapshot_errors(
                current['source_expected'],scene_snapshot(response.source_scope))
            clearance=response_report(response)
            errors+=metric_errors(clearance,response.validated_samples)
            if errors:raise ValueError('; '.join(errors))
            original=path.joint_trajectory;timed=response.trajectory.joint_trajectory
            if (response.path_constraints_checked is not True or original.joint_names!=timed.joint_names
                    or any(dist(a.positions,b.positions)>1e-8 for a,b in (
                        (original.points[0],timed.points[0]),(original.points[-1],timed.points[-1])))):
                raise ValueError('transfer screen changed endpoints or missed attitude validation')
            def complete(scheduled, proof=None):
                duration=time_ns(scheduled.joint_trajectory.points[-1])
                reasons=rejection_reasons(duration,clearance['minimum_world_clearance_m'])
                record.update(outcome='REJECTED' if reasons else 'ACCEPTED',errors=reasons,
                    duration_ns=duration,clearance=clearance,validated_samples=response.validated_samples,
                    retimed_sha256=trajectory_digest(scheduled))
                if proof:record['time_stretch']=proof
                if reasons:
                    report.update(checks=deepcopy(trial.checks),reason='; '.join(reasons))
                    try_next()
                else:
                    continue_suffix()

            if getattr(node,'enable_flat_transfer_spline_projection',False):
                from .transfer_spline_projection import await_guarded_anchor, project_async, verify_async

                def projected(candidate, projection):
                    def guarded(guard):
                        record.update(spline_projection=projection, spline_guard=guard, spline_anchor_wait={})

                        def anchor_ready():
                            try:
                                operation.spline_schedule=dict(trajectory=candidate, projection=projection)
                                complete(candidate)
                            except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
                                fail(error)

                        await_guarded_anchor(node,operation.anchor,record['spline_anchor_wait'],anchor_ready,fail)
                    verify_async(node,candidate,request.path_constraints,current['source_expected'],guarded,fail)

                project_async(node,response.trajectory,projected,fail)
                return
            scheduled,proof=command_schedule(response.trajectory,getattr(node,'enable_flat_transfer_time_stretch',False))
            complete(scheduled,proof)
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            fail(error);return

    node.call_place_precheck_service(node.arm_retime_client,request,received,fail,
                                     timeout_s=7.,remove_pending_on_failure=True)


def selected_record(audit):
    branch,=[r for r in audit['branches'] if r['seed_index']==audit['selected_seed_index'] and r['passed'] is True]
    record=branch['duration_screen']
    if record['outcome']!='ACCEPTED':raise ValueError('selected transfer lacks a passing duration screen')
    return record


def confirm(audit,event,duration_ns):
    record=selected_record(audit)
    if (record['input_sha256']!=event['input_trajectory_sha256'] or record['retimed_sha256']!=event['retimed_trajectory_sha256']
            or record['duration_ns']!=duration_ns or record['constraints']!=event['loaded_transfer_orientation']['constraints']
            or record.get('time_stretch')!=event.get('time_stretch')
            or record.get('spline_projection')!=event.get('spline_projection')
            or rejection_reasons(duration_ns,event['clearance']['minimum_world_clearance_m'])):
        raise ValueError('final retime does not match the approved transfer or its limits')
    if 'spline_projection' in record:
        from .transfer_spline_projection import validate_anchor_wait, validate_record
        for evidence in (record, event):
            validate_record(evidence['spline_projection'], evidence['spline_guard'], record['retimed_sha256'], duration_ns)
        if 'spline_anchor_wait' in record or 'spline_anchor_wait' in event:
            for evidence in (record, event):
                validate_anchor_wait(evidence['spline_anchor_wait'])


def readback_errors(task):
    try:
        requested=task.get('enable_flat_transfer_duration_screen',False)
        yield_enabled=task.get('duration_retry_yield_enabled',False)
        time_stretch=task.get('enable_flat_transfer_time_stretch',False)
        projection=task.get('enable_flat_transfer_spline_projection',False)
        audits=task.get('loaded_reverse_execution_audits',[])
        if (type(requested) is not bool or type(yield_enabled) is not bool or type(time_stretch) is not bool
                or type(projection) is not bool or projection and time_stretch
                or requested and (time_stretch or projection) and task.get('enable_calibrated_suffix') is True
                or yield_enabled and not requested):
            raise ValueError('duration screen flag is not boolean')
        if not requested:
            if time_stretch or projection:
                validate_calibrated_stretch_scope(calibrated=task.get('enable_calibrated_suffix'),
                    low_attitude=task.get('enable_low_attitude_transfer'),watch=task.get('loaded_transfer_watch_policy'),
                    clock=task.get('loaded_transfer_pose_clock'),clearance=task.get('command_clearance_policy'),
                    fixed_prefix=task.get('grip_compare_prefix') is not None)
            if any('duration_screen_spec' in a or any('duration_screen' in r for r in a['branches']) for a in audits):
                raise ValueError('unrequested duration screen activity')
            return []
        if task.get('finger_contact_profile')!='flat_pad_v1':raise ValueError('duration screen requires flat-pad model')
        if len(audits)>1:raise ValueError('measured duration screening repeated')
        commanded=[event for event in task.get('arm_timing_events',[]) if event['step']==STEP and event['controller_commanded']]
        if len(commanded)>1 or commanded and (len(audits)!=1 or not audits[0]['whole_suffix_passed']):
            raise ValueError('screened transfer command repeated or bypassed the whole suffix')
        for audit in audits:
            if audit['duration_screen_spec']!=SPEC:raise ValueError('duration screen specification differs')
            order=audit.get('duration_seed_order',[]);branches=audit['branches']
            if (len(order)>3 or len(set(order))!=len(order) or PREFERRED_SEED in order and order[0]!=PREFERRED_SEED
                    or [r['seed_index'] for r in branches]!=order[:len(branches)]):
                raise ValueError('duration screen branch order or bound differs')
            for index,branch in enumerate(branches):
                value=branch.get('duration_screen')
                if value is None:
                    if branch['passed']:raise ValueError('branch passed without duration screening')
                    continue
                if value['policy']!=POLICY or value['outcome'] not in ('FAILED','PENDING','REJECTED','ACCEPTED'):
                    raise ValueError('duration screen record is invalid')
                if value['outcome'] in ('FAILED','PENDING'):
                    if branch['passed']:raise ValueError('unfinished or failed screen was promoted')
                    continue
                transfer,=[c for c in branch['checks'] if c['stage']=='transfer']
                events=task['private_prediction_events'];sequence=value['query_sequence']
                if type(sequence) is not int or not 1<=sequence<=len(events):
                    raise ValueError('duration screen query is missing')
                event=events[sequence-1]
                if (value['query_sequence']!=transfer['private_prediction_sequence']
                        or value['constraints']!=transfer['loaded_transfer_orientation']['constraints']
                        or event['sequence']!=sequence or event['mode']!=2 or event['errors'] or event['executed'] is not False
                        or event['request']['motion_plan_request']['path_constraints']!=value['constraints']
                        or value['source_event_sequence']!=audit['anchor']['source_event_sequence']
                        or any(not re.fullmatch('[0-9a-f]{64}',value[k]) for k in ('input_sha256','retimed_sha256'))
                        or metric_errors(value['clearance'],value['validated_samples'])):
                    raise ValueError('duration screen proof differs from the measured transfer')
                hint=transfer.get('geometric_hint')
                if hint and hint['applied'] and hint['output_trajectory_sha256']!=value['input_sha256']:
                    raise ValueError('duration screen did not check the actual hint geometry')
                reasons=rejection_reasons(value['duration_ns'],value['clearance']['minimum_world_clearance_m'])
                if ('time_stretch' in value) is not time_stretch:
                    raise ValueError('duration screen used a different time-stretch policy')
                if time_stretch:validate_schedule(value['time_stretch'],value['retimed_sha256'],value['duration_ns'])
                if ('spline_projection' in value) is not projection or ('spline_guard' in value) is not projection:
                    raise ValueError('duration screen used a different projected spline policy')
                if projection:
                    from .transfer_spline_projection import validate_anchor_wait, validate_record
                    validate_record(value['spline_projection'],value['spline_guard'],value['retimed_sha256'],value['duration_ns'])
                    if 'spline_anchor_wait' in value:
                        validate_anchor_wait(value['spline_anchor_wait'])
                if value['errors']!=reasons or (value['outcome']=='REJECTED')!=bool(reasons):
                    raise ValueError('duration screen verdict does not replay')
                if reasons and (branch['passed'] or len(branch['checks'])!=1):
                    raise ValueError('rejected transfer proceeded beyond duration screening')
                wait=value.get('retry_yield')
                if wait is not None:
                    scheduled,resumed=wait['scheduled_monotonic_s'],wait['resumed_monotonic_s']
                    if (not reasons or wait['period_s']!=RETRY_YIELD_S or not isfinite(scheduled)
                            or resumed is not None and (not isfinite(resumed) or resumed<scheduled)):
                        raise ValueError('duration retry yield evidence differs')
                if (reasons and index+1<len(branches) and yield_enabled
                        and (wait is None or wait['resumed_monotonic_s'] is None)):
                    raise ValueError('duration retry skipped its feedback callback yield')
            if audit['whole_suffix_passed']:
                selected_record(audit)
                if commanded:confirm(audit,commanded[0],commanded[0]['retimed_duration_ns'])
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['private transfer duration evidence: '+str(error)]
