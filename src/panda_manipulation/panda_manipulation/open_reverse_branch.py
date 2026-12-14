"""One bounded private, planned-open seed search; never an executable reverse path."""
from copy import deepcopy
from hashlib import sha256
import json
from math import isfinite

from .preclose_approach import ARM, FINGERS, GOALS_M, planned_open_state, request_for, checked_response
from .payload_prediction import call_prediction, prediction_request
from .prediction_diagnostics import errors as diagnostic_errors
from .computation_budget import BudgetExceeded

POLICY = 'planned_open_reverse_seed_v1'
SEED_FIRST_ENTRY='screened_seed_first'
REJECTION_ENTRY='typed_cartesian_rejection'
SPEC = dict(maximum_activations=1, maximum_seeds=3, private_phase='READY_WORLD',
    finger_position_m=.035, required_reverse_fraction=1.,
    forward_revalidation_required=True, loaded_revalidation_required=True,
    reverse_trajectory_executed=False, global_scene_written=False, original_budget_reset=False)
DURATION_REFUSAL = 'private_descent_duration_refusal_v1'
TRANSFER_WITNESS = 'private_transfer_joint_path_sha256'


def transfer_path_digest(names, positions):
    if (names!=list(ARM) or not isinstance(positions,list) or not 2<=len(positions)<=4096
            or any(not isinstance(row,list) or len(row)!=7 or
                   any(type(v) not in (int,float) or not isfinite(v) for v in row) for row in positions)):
        raise ValueError('private transfer path witness is malformed')
    return sha256(json.dumps([names,positions],separators=(',',':'),allow_nan=False).encode()).hexdigest()


def record_forward_transfer_response(node, event, trajectory):
    from .shared_numeric_limits import PREGRASP_PROBE_POLICY
    if (event['phase']!='ATTACHED_TRANSFER'
            or getattr(node,'pregrasp_probe_policy','none')!=PREGRASP_PROBE_POLICY
            or not getattr(getattr(node,'open_reverse_branch_search',None),'awaiting_forward',False)
            or trajectory is None):
        return
    path=trajectory.joint_trajectory
    if not 2<=len(path.points)<=4096:return
    try:
        event[TRANSFER_WITNESS]=transfer_path_digest(
            list(path.joint_names),[list(point.positions) for point in path.points])
    except ValueError:
        # No reusable proof is emitted for a malformed response.
        return


def forward_transfer_length_rejection(node, result):
    """Recompute the rejected length and bind it to this unsent SDK response."""
    from .shared_numeric_limits import PREGRASP_PROBE_POLICY
    from .pick_plan_pipeline import joint_path_length
    try:
        if getattr(node,'pregrasp_probe_policy','none')!=PREGRASP_PROBE_POLICY:
            return False
        report=result['loaded_path_checks'][-1]
        seq=report['private_prediction_sequence']
        limit=node.place_transfer_max_joint_path_length
        if (report['stage']!='transfer' or report['success'] is not False or report['executed'] is not False
                or report['nominal_payload_attached'] is not True or report['moveit_error_code']!=1
                or result['feasible'] is not False or result['preclose_approach_valid'] is not True
                or result['place_endpoint_valid'] is not True or result['loaded_path_valid'] is not False
                or type(seq) is not int or not 1<=seq<=len(node.private_prediction_events)
                or result['preclose_approach_check']['private_prediction_sequence']>=seq
                or type(limit) not in (int,float) or not isfinite(limit) or limit<=0.):
            return False
        event=node.private_prediction_events[seq-1]
        request=event['request']
        if (event['sequence']!=seq or event['mode'] not in (1,2) or request['mode']!=event['mode']
                or event['phase']!='ATTACHED_TRANSFER' or request['phase']!=event['phase']
                or event['source_phase']!='APPROACH_WORLD' or request['source_phase']!=event['source_phase']
                or event['executed'] is not False or event['fraction']!=1.
                or event['source_acquisition_report']['valid'] is not True
                or event['errors']!=[] or event['source_validation_errors']!=[]
                or event['diagnostic_validation_errors']!=[] or event['goal_clearance_validation_errors']!=[]):
            return False
        witness=report['quality_path_witness']
        names,positions=witness['joint_names'],witness['positions']
        if transfer_path_digest(names,positions)!=event[TRANSFER_WITNESS]:
            return False
        length=joint_path_length(positions)
        reason=f'path length {length:.3f}rad exceeds limit {limit}'
        return (isfinite(length) and length>limit and report['joint_path_length_rad']==length
                and report['quality_rejection']==dict(kind='joint_path_length',value=length,limit=limit)
                and report['reason']==reason and result['reason']=='transfer: '+reason)
    except (ValueError,KeyError,TypeError,IndexError,AttributeError,OverflowError):
        return False


def record_descent_duration_refusal(node, report, trajectory):
    """Retain the actual private response time knots, never a sendable path."""
    from .shared_numeric_limits import PREGRASP_PROBE_POLICY
    if (getattr(node,'pregrasp_probe_policy','none')!=PREGRASP_PROBE_POLICY
            or getattr(node,'open_reverse_branch_policy','none')!=POLICY
            or 'private_prediction_sequence' not in report
            or not 2<=len(trajectory.points)<=4096):
        return
    event=node.private_prediction_events[report['private_prediction_sequence']-1]
    event[DURATION_REFUSAL]=[p.time_from_start.sec*10**9+p.time_from_start.nanosec for p in trajectory.points]
    report['quality_rejection']=dict(kind=DURATION_REFUSAL,
        value=report['trajectory_quality']['duration_s'],limit=node.place_descent_max_trajectory_duration_s)


def forward_duration_rejection(node, result):
    """Permit only another seed, and only after an auditable over-limit descent."""
    from .shared_numeric_limits import PREGRASP_PROBE_POLICY
    try:
        if getattr(node,'pregrasp_probe_policy','none')!=PREGRASP_PROBE_POLICY:
            return False
        report=result['loaded_path_checks'][-1]
        refusal=report['quality_rejection']
        seq=report['private_prediction_sequence']
        limit=node.place_descent_max_trajectory_duration_s
        stage=report['stage']
        events=node.private_prediction_events
        if (type(seq) is not int or not 1<=seq<=len(events)
                or stage not in {f'descent_{i}' for i in range(1,7)}
                or result['feasible'] is not False or result['preclose_approach_valid'] is not True
                or result['place_endpoint_valid'] is not True or result['loaded_path_valid'] is not False
                or report['success'] is not False or report['executed'] is not False
                or report['nominal_payload_attached'] is not True
                or report['fraction']!=1. or report['moveit_error_code']!=1
                or type(limit) not in (int,float) or not isfinite(limit) or limit<=0.):
            return False
        event=events[seq-1]
        times=event[DURATION_REFUSAL]
        if (event['sequence']!=seq or event['mode']!=1 or event['phase']!='ATTACHED_DESCENT'
                or event['request']['mode']!=1 or event['request']['phase']!='ATTACHED_DESCENT'
                or event['executed'] is not False or event['fraction']!=1.
                or event['source_acquisition_report']['valid'] is not True
                or event['errors']!=[] or event['source_validation_errors']!=[]
                or event['diagnostic_validation_errors']!=[] or event['goal_clearance_validation_errors']!=[]
                or not isinstance(times,list) or not 2<=len(times)<=4096
                or any(type(t) is not int or t<0 for t in times)
                or any(a>=b for a,b in zip(times,times[1:]))):
            return False
        duration=report['trajectory_quality']['duration_s']
        return (type(duration) in (int,float) and isfinite(duration) and duration>limit
                and abs(duration-times[-1]*1e-9)<=1e-9
                and refusal==dict(kind=DURATION_REFUSAL,value=duration,limit=limit)
                and report['reason']==f'duration={duration:.3f}s exceeds contact-zone limit {limit:.3f}s'
                and result['reason']==stage+': '+report['reason'])
    except (ValueError,KeyError,TypeError,IndexError,AttributeError,OverflowError):
        return False


def geometric_rejection(events, report, mode, phase='READY_WORLD'):
    """Only declared path-level rejections may consume the next seed, never bad replies."""
    try:
        sequence=report['private_prediction_sequence']
        if type(sequence) is not int or not 1<=sequence<=len(events):return False
        event=events[sequence-1];audit=event['source_acquisition_report']
        accepted={0:{('ik','private collision-aware IK failed')},
                  1:{('cartesian','private Cartesian path incomplete'),('path_validation','private path validation failed')},
                  2:{('planning','private OMPL planning failed'),('path_validation','private path validation failed')}}
        from .velocity_limited_descent import CONTINUOUS_SERVICE
        if (mode==1 and phase=='ATTACHED_DESCENT' and event.get('service')==CONTINUOUS_SERVICE
                and event['executed'] is False and event.get('source_phase')=='APPROACH_WORLD'
                and event['request'].get('source_phase')=='APPROACH_WORLD'):
            accepted[1].update({
                ('cartesian','continuous descent two-stage horizon found no feasible branch'),
                ('cartesian','continuous descent horizon found no feasible branch'),
                ('cartesian','velocity-limited descent Jacobian is singular or poorly conditioned'),
                ('cartesian','velocity-limited descent joint step exceeded'),
                ('cartesian','velocity-limited descent pose correction did not converge'),
                ('cartesian','velocity-limited descent sample violates bounds or collides'),
                ('path_validation','retimed velocity-limited descent left the requested pose segment'),
                ('path_validation','retimed velocity-limited descent has invalid progress'),
                ('path_validation','retimed velocity-limited descent did not reach its waypoint'),
            })
        from .prediction_source_contract import acquisition_errors,transfer_capacity_errors,TRANSFER_CAPACITY_STAGE
        if audit['failure_stage']=='pre_place_seed':
            from .prediction_source_contract import reachable_seed_failure
            req=event['request']; errors=event['errors']
            if (mode!=0 or phase!='ATTACHED_DESCENT' or event['executed'] is not False or len(errors)!=1
                    or req['source_phase']!=event['source_phase'] or event['ik_diagnostics']['available'] is not False
                    or event['ik_diagnostic_validation_errors'] or acquisition_errors(audit,seed_refused=True)
                    or not reachable_seed_failure(event.get('service'),mode,event['source_phase'],phase,errors[0],event['fraction'])):
                return False
            accepted[0].add(('pre_place_seed',errors[0]))
        from .nominal_release_clearance import STAGE, refusal
        if audit['failure_stage']==STAGE:
            return (mode==2 and phase=='RELEASED_CLEARANCE' and report['stage']=='retreat'
                    and report['executed'] is False and report['success'] is False
                    and report['nominal_payload_attached'] is False and refusal(event))
        if audit['failure_stage']==TRANSFER_CAPACITY_STAGE:
            request=event['request'];errors=event['errors']
            if (mode!=2 or phase!='ATTACHED_TRANSFER' or event['executed'] is not False or len(errors)!=1
                    or request['source_phase']!=event['source_phase'] or acquisition_errors(audit)
                    or transfer_capacity_errors(audit,mode=mode,phase=phase,source_phase=request['source_phase'],
                        fraction=event['fraction'],wall_s=event['wall_time_s'],reason=errors[0])):return False
            accepted[2].add((TRANSFER_CAPACITY_STAGE,errors[0]))
        return (event['mode']==mode and event['request']['mode']==mode
            and event['phase']==phase and event['request']['phase']==phase
            and event['source_validation_errors']==[] and event['diagnostic_validation_errors']==[]
            and event['goal_clearance_validation_errors']==[] and audit['valid'] is False
            and type(event['wall_time_s']) in (int,float) and isfinite(event['wall_time_s']) and 0<=event['wall_time_s']<=6.15
            and len(event['errors'])==1 and (audit['failure_stage'],event['errors'][0]) in accepted[mode])
    except (KeyError,TypeError,IndexError,AttributeError):return False


def forward_geometric_rejection(node, result):
    check=result.get('preclose_approach_check',{})
    if check.get('success') is False:
        return geometric_rejection(node.private_prediction_events,check,1)
    loaded=result.get('loaded_path_checks',[])
    if loaded and loaded[-1].get('success') is False:
        report=loaded[-1];stage=report.get('stage','')
        from .low_attitude_transfer import FIELD as ATTITUDE, checked
        if ATTITUDE in report:
            return checked(report,node.private_prediction_events,rejected=True)
        from .neutral_pre_place import FIELD, verified
        if FIELD in report and report[FIELD].get('success') is False:
            return verified(report,node.private_prediction_events)
        if stage=='lift':
            from .carry_prefix_lift_branch import rejected
            if rejected(node,result,report):return True
        if stage=='private_reverse_place_branch':
            from .private_loaded_reverse import nominal_branch_geometric_rejection
            return nominal_branch_geometric_rejection(node,report,result.get('candidate_id'))
        phase=('ATTACHED_DESCENT' if stage.startswith('descent_') else
               {'lift':'ATTACHED_LIFT','transfer':'ATTACHED_TRANSFER','retreat':'RELEASED_CLEARANCE','home':'FINISHED_WORLD'}.get(stage))
        sequence=report.get('private_prediction_sequence')
        if phase and type(sequence) is int and 1<=sequence<=len(node.private_prediction_events):
            return geometric_rejection(node.private_prediction_events,report,node.private_prediction_events[sequence-1]['mode'],phase)
        return False
    endpoints=result.get('place_endpoint_checks',[])
    if endpoints and result.get('place_endpoint_valid') is False:
        return geometric_rejection(node.private_prediction_events,endpoints[-1],0,'ATTACHED_DESCENT')
    if result.get('clearance_margin_rejected') is True or result.get('scene_clearance_collision') is True:
        from .candidate_clearance_evidence import rejected
        return rejected(node,result)
    margin=result.get('joint_limit_margin')
    return (check.get('success') is True and type(margin) in (int,float) and isfinite(margin)
            and margin<node.grasp_candidate_prevalidation_min_joint_limit_margin)


def eligible(node, candidate, result):
    if (getattr(node, 'open_reverse_branch_policy', 'none') != POLICY
            or getattr(node,'active',False) is not True
            or getattr(node, 'open_reverse_branch_search_count', 0) != 0): return False
    try:
        prior=getattr(node,'grip_compare_ik_prior',None)
        if prior and candidate['candidate_id']!=prior['body']['candidate_id']:
            return False
        check = result['preclose_approach_check']; seq = check['private_prediction_sequence']
        event = node.private_prediction_events[seq-1]
        pitch = candidate['grasp_pitch_offset_deg']
        upright=getattr(node,'upright_grasp_policy','none')
        if upright!='none':
            from .upright_grasp import POLICY as UPRIGHT_POLICY,screened_candidate
            pitch_allowed=upright==UPRIGHT_POLICY and screened_candidate(node,candidate)
            pitch_allowed=pitch_allowed and event['request']['header']['frame_id']==candidate['grasp_pose']['frame_id'] and (
                event['request']['waypoints']==[dict(position=candidate[key]['position'],orientation=candidate[key]['orientation'])
                    for key in ('pre_grasp_pose','grasp_pose')])
        else:pitch_allowed=type(pitch) in (int,float) and isfinite(pitch) and abs(pitch)==20.
        return (pitch_allowed
            and check['success'] is False and result['preclose_approach_valid'] is False
            and type(seq) is int and 1 <= seq <= len(node.private_prediction_events)
            and event['sequence'] == seq and event['mode'] == 1 and event['phase'] == 'READY_WORLD'
            and event['source_validation_errors'] == [] and event['diagnostic_validation_errors'] == []
            and event['goal_clearance_validation_errors'] == []
            and event['errors'] == ['private Cartesian path incomplete']
            and event['source_acquisition_report']['failure_stage'] == 'cartesian'
            and event['source_acquisition_report']['valid'] is False
            and type(event['fraction']) in (int, float) and isfinite(event['fraction']) and 0 <= event['fraction'] < 1.
            and event['cartesian_diagnostics']['available'] is True
            and not diagnostic_errors(event['cartesian_diagnostics'], 1))
    except (ValueError,KeyError, TypeError, IndexError, AttributeError): return False


class Search:
    def __init__(self, node, candidate, result, margin, *, entry=REJECTION_ENTRY):
        if entry not in (REJECTION_ENTRY,SEED_FIRST_ENTRY):raise ValueError('unknown private search entry')
        self.node, self.candidate, self.result, self.margin = node, candidate, result, margin
        self.original = deepcopy(result)
        self.awaiting_forward = False
        self.seed_first=entry==SEED_FIRST_ENTRY
        self.prefix_queued=False
        self.index = -1
        self.audit = dict(policy=POLICY, spec=deepcopy(SPEC), candidate_id=candidate['candidate_id'],
            entry=entry,prefix_queued=False,
            upright_grasp_policy=getattr(node,'upright_grasp_policy','none'),
            candidate=deepcopy(candidate),
            original_rejection_check=deepcopy(result.get('preclose_approach_check')),
            attempts=[], completed=False, selected_seed_index=None)
        prior=getattr(node,'upright_ik_prior',None)
        self.audit['ik_prior_id']=prior['prior_id'] if prior is not None else None
        node.open_reverse_branch_audits.append(self.audit)
        if self.seed_first:
            state=node.grasp_candidate_prevalidation_start_state
            self.audit.update(initial_inventory_index=node.grasp_candidate_prevalidation_index,
                prior_prediction_count=len(node.private_prediction_events),
                initial_joint_names=list(state.joint_state.name),initial_joint_positions=list(state.joint_state.position))

    def finish(self, success, reason):
        self.audit.update(completed=True, success=success, reason=reason)
        self.node.open_reverse_branch_search = None
        if not success:
            self.result.update(feasible=False, reason='bounded open reverse search: '+reason)
        if self.seed_first and not self.prefix_queued:
            self.node.complete_grasp_candidate_prevalidation(self.result)
        else:self.node.complete_grasp_cartesian_candidate(self.result)

    def next(self, reason=''):
        n = self.node
        if not n.active: return
        if self.index >= 0 and reason:
            self.audit['attempts'][-1]['reason'] = str(reason)
            if getattr(n,'grip_compare_ik_prior',None) is not None or getattr(n,'stopped_prefix_seeded',False):
                n.finish_failed('grip comparison seeded branch rejected: '+str(reason))
                return
        self.index += 1
        if self.index >= SPEC['maximum_seeds']:
            self.finish(False, 'three seed-first seeds exhausted; no prefix queued' if self.seed_first and not self.prefix_queued
                else 'three seed-first checks exhausted; real forward history retained' if self.seed_first
                else 'three seeds exhausted; original rejection retained')
            return
        try:
            remaining = n.computation_budget.admit('planned_open_reverse_seed')
            seed = deepcopy(n.grasp_candidate_prevalidation_start_state if self.index == 0 else n.fixed_home_state())
            if self.index:
                sign = 1. if self.index == 1 else -1.
                values = dict(zip(seed.joint_state.name, seed.joint_state.position))
                values.update(panda_joint1=.5*sign, panda_joint3=1.5*sign, panda_joint5=-1.*sign)
                seed.joint_state.position = [values[name] for name in seed.joint_state.name]
            seed = planned_open_state(seed, GOALS_M[0])
            comparison=getattr(n,'grip_compare_ik_prior',None)
            stopped_seed=getattr(n,'stopped_prefix_seeded',False)
            if stopped_seed:
                from .stopped_prefix_probe import seed_for
                if self.index!=0:raise ValueError('stopped prefix permits only its checked IK guess')
                arm=dict(zip(ARM,seed_for(n.stopped_prefix_fixture,self.candidate),strict=True))
                seed.joint_state.position=[arm.get(name,p) for name,p in zip(seed.joint_state.name,seed.joint_state.position)]
            if comparison is not None and self.index==0:
                from .grip_compare_prior import choose
                arm=dict(zip(ARM,choose(comparison,self.candidate)))
                seed.joint_state.position=[arm.get(name,p) for name,p in zip(seed.joint_state.name,seed.joint_state.position)]
            prior=getattr(n,'upright_ik_prior',None);prior_used=False
            if self.seed_first and self.index==1 and prior is not None:
                from .grasp_ik_prior import choose
                positions=choose(prior,self.candidate)
                if positions is not None:
                    values=dict(zip(ARM,positions))
                    seed.joint_state.position=[values.get(name,p) for name,p in zip(seed.joint_state.name,seed.joint_state.position)]
                    prior_used=True
            cart = n.make_cartesian_request(self.candidate['grasp_pose'], n.cartesian_retry_max_step,
                start_state_override=seed, step_name='open_reverse_seed')
            cart.waypoints = [n.to_pose(self.candidate['grasp_pose'])]; cart.avoid_collisions = True
            query = request_for(n, seed, cart); query.mode = 0
            report = dict(seed_index=self.index, remaining_original_budget_s=remaining,
                budget_checked_monotonic_s=n.computation_budget.events[-1]['monotonic_s'], executed=False, ik={}, reverse={}, connection={})
            if comparison is not None and self.index==0:
                from .grip_compare_prior import FIELD
                report[FIELD]=comparison['prior_id']
            if stopped_seed:report['stopped_prefix_seed_sha256']=n.stopped_prefix_sha256
            if prior_used:
                from .grasp_ik_prior import POLICY as PRIOR_POLICY
                report.update(ik_seed_origin=PRIOR_POLICY,ik_seed_prior_id=prior['prior_id'])
            self.audit['attempts'].append(report)
            from .prediction_ik_diagnostics import QUALITY_MINIMUM
            options={}
            if (getattr(n,'enable_continuous_loaded_descent',False)
                    and n.grasp_candidate_prevalidation_min_joint_limit_margin==QUALITY_MINIMUM):
                options['grasp_quality_ik']=True
            call_prediction(n, query, report['ik'], self.ik,
                lambda reason:self.reject_private(report['ik'],0,reason),**options)
        except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
            n.finish_failed('open reverse search admission/budget: '+str(error))

    def ik(self, response):
        n = self.node
        if not n.active: return
        try:
            state = response.solution
            values = dict(zip(state.joint_state.name, state.joint_state.position))
            if any(values[name] != GOALS_M[0] for name in FINGERS) or state.attached_collision_objects:
                raise ValueError('reverse IK changed open hand or world ownership')
            n.computation_budget.check()
            cart = n.make_cartesian_request(self.candidate['pre_grasp_pose'], n.cartesian_retry_max_step,
                start_state_override=state, step_name='open_reverse_path')
            cart.waypoints = [n.to_pose(self.candidate['pre_grasp_pose'])]; cart.avoid_collisions = True
            query = request_for(n, state, cart)
            self.reverse_payload=deepcopy(query.payload)
            report = self.audit['attempts'][-1]['reverse']
            def accepted(value):
                try:
                    if not isfinite(value.fraction) or value.fraction!=1.:
                        self.next('reverse seed path is not complete');return
                    checked_response(query, value)
                    path = value.trajectory.joint_trajectory
                    margin = min(self.margin(list(path.joint_names), list(p.positions)) for p in path.points)
                    report.update(fraction=float(value.fraction),joint_limit_margin=margin,
                        joint_names=list(path.joint_names),joint_positions=[list(p.positions) for p in path.points])
                    if not isfinite(margin) or margin < n.grasp_candidate_prevalidation_min_joint_limit_margin:
                        self.next('reverse seed path violates the unchanged joint margin');return
                    report.update(success=True, fraction=float(value.fraction), joint_limit_margin=margin,
                        joint_names=list(path.joint_names),joint_positions=[list(p.positions) for p in path.points])
                    self.connect(value)
                except (ValueError, KeyError, TypeError, AttributeError) as error:
                    n.finish_failed('open reverse response evidence: '+str(error))
            call_prediction(n, query, report, accepted, lambda reason:self.reject_private(report,1,reason))
        except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
            n.finish_failed('open reverse IK evidence/budget: '+str(error))

    def connect(self, reverse):
        n = self.node
        try:
            n.computation_budget.check()
            values = dict(zip(reverse.solution.joint_state.name, reverse.solution.joint_state.position))
            start = deepcopy(n.grasp_candidate_prevalidation_start_state)
            if start.attached_collision_objects: raise ValueError('prefix must start from the measured empty hand')
            goal=[values[name] for name in ARM];tolerance=.002
            if getattr(n,'stopped_prefix_tight_connection',False):
                from .stopped_prefix_probe import connection_for
                goal,tolerance=connection_for(n.stopped_prefix_fixture,self.candidate,goal)
            motion = n.make_joint_motion_plan_request(goal,start,n.grasp_prevalidation_planner_id(),tolerance)
            query = prediction_request(n, start, self.reverse_payload, 'READY_WORLD', 2, plan=motion)
            report = self.audit['attempts'][-1]['connection']
            def accepted(value):
                path = value.trajectory.joint_trajectory
                if (list(path.joint_names)!=list(ARM) or len(path.points)<2 or any(
                        len(p.positions)!=7 or any(not isfinite(v) for v in p.positions) for p in path.points)):
                    n.finish_failed('open reverse private prefix trajectory malformed');return
                if getattr(n,'stopped_prefix_tight_connection',False) and max(abs(a-b) for a,b in zip(
                        path.points[-1].positions,goal,strict=True))>tolerance:
                    n.finish_failed('stopped prefix: fresh connection missed tight endpoint');return
                if min(self.margin(list(ARM),list(p.positions)) for p in path.points)<n.grasp_candidate_prevalidation_min_joint_limit_margin:
                    report.update(joint_names=list(path.joint_names),joint_positions=[list(p.positions) for p in path.points])
                    self.next('private prefix violates original joint margin');return
                self.awaiting_forward = True
                history = self.result['preclose_approach_attempts']
                self.result.clear(); self.result.update(deepcopy(self.original))
                self.result['preclose_approach_attempts'] = history
                report['success'] = True
                report['joint_names']=list(path.joint_names)
                report['joint_positions']=[list(p.positions) for p in path.points]
                if self.seed_first and not self.prefix_queued:
                    n.accept_open_reverse_connection(self.result,self.candidate,value,initial=True)
                else:n.accept_open_reverse_connection(self.result, self.candidate, value)
            call_prediction(n, query, report, accepted, lambda reason:self.reject_private(report,2,reason))
        except (ValueError, KeyError, TypeError, AttributeError, BudgetExceeded) as error:
            n.finish_failed('open reverse prefix admission/budget: '+str(error))

    def forward_complete(self):
        if not self.awaiting_forward: return False
        self.awaiting_forward = False
        r = self.result
        report = self.audit['attempts'][-1]
        report['forward'] = deepcopy({k: r.get(k) for k in ('candidate_id','preclose_approach_check', 'preclose_approach_valid',
            'feasible', 'place_endpoint_valid', 'loaded_path_valid', 'reason', 'place_endpoint_checks',
            'loaded_path_checks', 'joint_limit_margin', 'cartesian_fraction', 'scene_clearance_collision',
            'minimum_scene_clearance_m', 'minimum_obstacle_clearance_m', 'scene_clearance_available',
            'clearance_margin_rejected', 'clearance_rpc_evidence', 'clearance_validation_history')})
        if (r.get('feasible') is True and r.get('preclose_approach_valid') is True
                and r.get('place_endpoint_valid') is True and r.get('loaded_path_valid') is True):
            self.audit['selected_seed_index'] = self.index
            self.finish(True, 'private prefix and fresh complete forward/loaded checks passed')
        elif forward_transfer_length_rejection(self.node,r):
            report['forward_retry']='verified_transfer_length'
            self.next(r['reason'])
        elif forward_geometric_rejection(self.node,r) or forward_duration_rejection(self.node,r):
            self.next(r.get('reason', 'forward revalidation rejected'))
        else:
            self.node.finish_failed('open reverse forward evidence is not a typed retryable rejection')
        return True

    def reject_private(self, report, mode, reason):
        if geometric_rejection(self.node.private_prediction_events,report,mode):self.next(reason)
        else:self.node.finish_failed('open reverse private response is not a typed geometric rejection: '+str(reason))


def try_start(node, candidate, result, margin):
    if not eligible(node, candidate, result): return False
    node.open_reverse_branch_search_count += 1
    search = Search(node, candidate, result, margin)
    node.open_reverse_branch_search = search
    search.next()
    return True


def try_start_initial(node,candidate,margin):
    from .upright_grasp import initial_index,screened_candidate
    slot=initial_index(getattr(node,'upright_grasp_policy','none'))
    if slot is None or not node.active:return False
    if node.grasp_candidate_prevalidation_index<slot:return False
    if node.open_reverse_branch_search_count:
        pending=node.open_reverse_branch_search
        return bool(pending is not None and pending.seed_first and not pending.prefix_queued
            and node.grasp_candidate_prevalidation_index==slot and pending.candidate['candidate_id']==candidate['candidate_id'])
    if (node.grasp_candidate_prevalidation_index!=slot or not screened_candidate(node,candidate)
            or node.payload_contact_session.phase!='READY_WORLD'):
        node.finish_failed('upright seed-first requires its designated screened candidate and ready owner');return True
    result=dict(candidate_id=candidate['candidate_id'],candidate=deepcopy(candidate),
        yaw_offset_deg=float(candidate['orientation_yaw_offset_deg']),feasible=False,preclose_approach_attempts=[],
        seed_first_entry=True)
    node.open_reverse_branch_search_count+=1
    search=Search(node,candidate,result,margin,entry=SEED_FIRST_ENTRY)
    node.open_reverse_branch_search=search;search.next();return True


def readback_errors(task):
    """Check bounded private seed provenance; ordinary forward/loaded gates still apply."""
    try:
        from .grasp_ik_prior import readback_errors as prior_errors
        problems=prior_errors(task)
        if problems:raise ValueError('; '.join(problems))
        policy=task.get('open_reverse_branch_policy','none')
        audits=task.get('open_reverse_branch_audits',[])
        count=task.get('open_reverse_branch_search_count',0)
        if policy=='none':
            if audits or count:raise ValueError('unrequested reverse seed search')
            return []
        if policy!=POLICY or type(count) is not int or not 0<=count<=1 or len(audits)!=count:
            raise ValueError('reverse seed policy/count differs')
        from types import SimpleNamespace
        from .preclose_approach import _record_event
        from .pick_plan_pipeline import normalized_joint_limit_margin
        from .shared_numeric_limits import balance_at
        events=task['private_prediction_events']
        rows=task['grasp_candidate_prevalidation_results']
        for audit in audits:
            check=audit['original_rejection_check'];candidate=audit['candidate']
            seed_first=audit.get('entry',REJECTION_ENTRY)==SEED_FIRST_ENTRY
            node=SimpleNamespace(active=True,open_reverse_branch_policy=POLICY,open_reverse_branch_search_count=0,
                private_prediction_events=events,upright_grasp_policy=task.get('upright_grasp_policy','none'),
                pregrasp_probe_policy=task.get('pregrasp_probe_policy','none'),
                place_descent_max_trajectory_duration_s=task.get('place_descent_max_trajectory_duration_s'),
                upright_grasp_inventory=task.get('upright_grasp_inventory'),
                upright_grasp_screen_events=task.get('upright_grasp_screen_events',[]),
                loaded_reverse_branch_policy=task.get('loaded_reverse_branch_policy','none'),
                use_pre_place_first_ik_seed=task.get('use_pre_place_first_ik_seed',False),
                loaded_reverse_probe_audits=task.get('loaded_reverse_probe_audits',[]),
                place_transfer_max_joint_path_length=task.get('place_transfer_max_joint_path_length'),
                release_retreat_max_joint_path_length=task.get('release_retreat_max_joint_path_length'),
                payload_contact_session=SimpleNamespace(events=task.get('payload_contact_events',[])),
                grasp_candidate_min_obstacle_clearance_m=task.get('grasp_candidate_min_obstacle_clearance_m'),
                grasp_candidate_clearance_excluded_world_objects=task.get('grasp_candidate_clearance_excluded_world_objects'),
                grasp_candidate_prevalidation_min_joint_limit_margin=task.get('grasp_candidate_prevalidation_min_joint_limit_margin'))
            if (audit['policy']!=POLICY or audit['spec']!=SPEC or audit['candidate_id']!=candidate['candidate_id']
                    or audit.get('upright_grasp_policy','none')!=task.get('upright_grasp_policy','none')
                    or audit.get('entry',REJECTION_ENTRY) not in (REJECTION_ENTRY,SEED_FIRST_ENTRY)):
                raise ValueError('reverse search policy, candidate or entry differs')
            if seed_first:
                from .upright_grasp import initial_index,screened_candidate
                slot=initial_index(node.upright_grasp_policy)
                if (slot is None or check is not None
                        or type(audit['initial_inventory_index']) is not int or audit['initial_inventory_index']!=slot
                        or not screened_candidate(node,candidate) or type(audit['prior_prediction_count']) is not int
                        or not 0<=audit['prior_prediction_count']<=len(events)):
                    raise ValueError('seed-first entry lacks its unchanged screened inventory; no rejection may be fabricated')
                names=audit['initial_joint_names'];positions=audit['initial_joint_positions']
                if (len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9
                        or any(type(v) not in (int,float) or not isfinite(v) for v in positions)):
                    raise ValueError('seed-first measured initial state is incomplete')
                previous=audit['prior_prediction_count']
                if type(audit.get('prefix_queued')) is not bool:raise ValueError('seed-first queue state is not boolean')
            else:
                if not eligible(node,candidate,dict(preclose_approach_check=check,preclose_approach_valid=False)):
                    raise ValueError('reverse search lacks the original typed geometric rejection')
                _record_event(check,events,2);previous=check['private_prediction_sequence']
            attempts=audit['attempts']
            if not 1<=len(attempts)<=3:raise ValueError('reverse seed bound differs')
            for index,attempt in enumerate(attempts):
                at=attempt['budget_checked_monotonic_s'];remaining=attempt['remaining_original_budget_s']
                if (attempt['seed_index']!=index or attempt['executed'] is not False
                        or abs(balance_at(task['computation_budget'],at)-remaining)>1e-8):
                    raise ValueError('reverse seed budget or order changed')
                for name,mode in (('ik',0),('reverse',1),('connection',2)):
                    report=attempt[name]
                    if 'private_prediction_sequence' not in report:continue
                    sequence=report['private_prediction_sequence']
                    if type(sequence) is not int or not previous<sequence<=len(events):
                        raise ValueError('reverse query sequence differs')
                    if seed_first and index==0 and name=='ik' and sequence!=audit['prior_prediction_count']+1:
                        raise ValueError('seed-first initial query offset differs')
                    event=events[sequence-1];request=event['request']
                    from .prediction_ik_diagnostics import QUALITY_SERVICE, quality_margin_errors
                    if event.get('service')==QUALITY_SERVICE:
                        errors=quality_margin_errors(event)
                        if (name!='ik' or task.get('enable_continuous_loaded_descent') is not True or errors):
                            raise ValueError('unexpected or invalid reverse-grasp IK margin evidence')
                        reverse=attempt['reverse']
                        quality=event['grasp_ik_quality_margin']
                        if reverse.get('joint_positions') and (quality is None
                                or reverse['joint_names']!=quality['joint_names']
                                or len(reverse['joint_positions'][0])!=7
                                or any(abs(a-b)>1e-9 for a,b in zip(
                                    reverse['joint_positions'][0],quality['positions']))):
                            raise ValueError('reverse path does not start at its margin-qualified IK state')
                    if seed_first and index==0 and name=='ik' and request['source_phase']!='READY_WORLD':
                        raise ValueError('seed-first initial source was not the ready empty hand')
                    if (event['mode']!=mode or request['mode']!=mode or event['phase']!='READY_WORLD'
                            or request['phase']!='READY_WORLD' or request['start_state']['attached_collision_objects']
                            or event['executed'] is not False or event['source_validation_errors']):
                        raise ValueError('reverse query ownership, private phase or source differs')
                    if name in ('ik','reverse'):
                        joints=request['start_state']['joint_state']
                        values=dict(zip(joints['name'],joints['position']))
                        if any(values[f]!=GOALS_M[0] for f in FINGERS):raise ValueError('reverse probe hand is not planned open')
                        target=candidate['grasp_pose' if name=='ik' else 'pre_grasp_pose']
                        if request['header']['frame_id']!=target['frame_id'] or request['waypoints']!=[
                                dict(position=target['position'],orientation=target['orientation'])]:
                            raise ValueError('reverse probe changed candidate geometry')
                    if seed_first and name=='connection':
                        joints=request['start_state']['joint_state']
                        if joints['name']!=audit['initial_joint_names'] or joints['position']!=audit['initial_joint_positions']:
                            raise ValueError('seed-first prefix changed its measured initial state')
                    if report.get('success') is True:
                        if event['errors'] or event['fraction']!=1.:raise ValueError('incomplete private branch promoted')
                        names,positions=report['joint_names'],report['joint_positions']
                        if names!=list(ARM) or len(positions)<2 or any(len(p)!=7 for p in positions):
                            raise ValueError('reverse/prefix path evidence incomplete')
                        margin=min(normalized_joint_limit_margin(names,p) for p in positions)
                        if margin<task['grasp_candidate_prevalidation_min_joint_limit_margin']:
                            raise ValueError('reverse/prefix path violates original joint margin')
                    previous=sequence
                forward=attempt.get('forward')
                if forward is None and attempt.get('forward_retry') is not None:
                    raise ValueError('transfer length retry lacks its forward rejection')
                if forward is not None:
                    _record_event(forward['preclose_approach_check'],events,2)
                    if forward['preclose_approach_check']['private_prediction_sequence']<=previous:
                        raise ValueError('forward check did not follow the private connection')
                    previous=forward['preclose_approach_check']['private_prediction_sequence']
                    clearance=forward.get('clearance_rpc_evidence')
                    if clearance is not None:
                        from .candidate_clearance_evidence import validate,bound
                        validate(clearance)
                        if (clearance['candidate']!=candidate or clearance['candidate_id']!=audit['candidate_id']
                                or clearance['prefix_joint_names']!=attempt['connection']['joint_names']
                                or clearance['prefix_positions']!=attempt['connection']['joint_positions']
                                or clearance['preclose_check']!=forward['preclose_approach_check']
                                or not bound(node,forward)):
                            raise ValueError('clearance request does not bind this candidate, prefix and forward check')
                    if not forward.get('feasible') and (forward.get('clearance_margin_rejected') is True
                            or forward.get('scene_clearance_collision') is True):
                        from .candidate_clearance_evidence import rejected
                        if not rejected(node,forward):
                            raise ValueError('clearance rejection lacks complete owned RPC evidence')
                    loaded=forward.get('loaded_path_checks',[])
                    for loaded_check in loaded or []:
                        from .neutral_pre_place import FIELD, verified
                        if FIELD in loaded_check and (task.get('enable_neutral_pre_place') is not True
                                or not verified(loaded_check,events)):
                            raise ValueError('neutral pre-place transfer lacks bound IK and unchanged start')
                        if 'cartesian_transfer_refusal' in loaded_check:
                            from .loaded_path_precheck import valid_nominal_transfer_fallback
                            if (task.get('enable_transfer_duration_guard') is not True or
                                    not valid_nominal_transfer_fallback(loaded_check,events)):
                                raise ValueError('nominal transfer fallback lacks its original Cartesian refusal')
                    retry=attempt.get('forward_retry')
                    transfer_refusal=(loaded and loaded[-1].get('stage')=='transfer'
                        and loaded[-1].get('quality_rejection',{}).get('kind')=='joint_path_length')
                    if retry is not None or transfer_refusal and index<len(attempts)-1:
                        if (retry!='verified_transfer_length' or forward.get('candidate_id')!=audit['candidate_id']
                                or not forward_transfer_length_rejection(node,forward)):
                            raise ValueError('transfer length retry lacks the original private response witness')
                        previous=loaded[-1]['private_prediction_sequence']
                    if (loaded and loaded[-1].get('quality_rejection',{}).get('kind')==DURATION_REFUSAL
                            and (forward.get('candidate_id')!=audit['candidate_id']
                                 or not forward_duration_rejection(node,forward))):
                        raise ValueError('descent timing refusal lacks an unchanged private response witness')
                    if (loaded and loaded[-1].get('stage')=='private_reverse_place_branch'
                            and loaded[-1].get('success') is False):
                        if forward.get('candidate_id')!=audit['candidate_id'] or not forward_geometric_rejection(node,forward):
                            raise ValueError('aggregate loaded rejection lacks complete owned typed branch evidence')
            matching=[r for r in rows if r.get('candidate_id')==audit['candidate_id']]
            if audit.get('success') is True:
                if audit['completed'] is not True or len(matching)!=1:
                    raise ValueError('reverse completion/result binding missing')
                row=matching[0];history=row['preclose_approach_attempts']
                if seed_first:
                    expected_history=[a['forward']['preclose_approach_check'] for a in attempts if a.get('forward') is not None]
                    if history!=expected_history or audit.get('prefix_queued') is not True:
                        raise ValueError('seed-first queue/forward history differs')
                elif history[0]!=check:
                    raise ValueError('original preclose history lost')
                if not history or history[-1]!=row['preclose_approach_check']:
                    raise ValueError('original/forward preclose history lost')
                chosen=attempts[audit['selected_seed_index']]
                if not chosen['connection'].get('success') or not all(chosen['forward'].get(k) is True for k in (
                        'preclose_approach_valid','feasible','place_endpoint_valid','loaded_path_valid')):
                    raise ValueError('reverse seed bypassed forward/loaded validation')
            for row in matching:
                for retained in row.get('preclose_approach_attempts',[]):_record_event(retained,events,2)
        return []
    except (ValueError,KeyError,TypeError,IndexError,AttributeError,OverflowError) as error:
        return ['planned-open reverse seed evidence: '+str(error)]
