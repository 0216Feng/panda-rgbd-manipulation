"""Private loaded endpoint/reverse seed search, with no controller or scene writer."""
from copy import deepcopy
from math import isfinite
import time

from .computation_budget import BudgetExceeded
from .payload_prediction import prediction_request,call_prediction
from .open_reverse_branch import geometric_rejection

POLICY='private_loaded_reverse_seed_v1'
ARM=[f'panda_joint{i}' for i in range(1,8)]
FINGERS=['panda_finger_joint1','panda_finger_joint2']
SPEC=dict(maximum_seeds=3,private_phase='ATTACHED_DESCENT',required_reverse_fraction=1.,
    original_budget_s=40.,reverse_trajectory_executed=False,global_scene_written=False,
    nominal_branches_reused_for_execution=False,whole_forward_suffix_required=True)
PRE_PLACE_FIRST='pre_place_first_seed_one_v1'
PRE_PLACE_ROUTE=dict(policy=PRE_PLACE_FIRST,ik_target='pre_place',preview_target='place',pre_place_endpoint='first')


def original_home_offset_seed(index):
    from .home_feedback import HOME
    if index not in (1,2):raise ValueError('home offset seed requires original slot one or two')
    positions=HOME[:];sign=1. if index==1 else -1.
    positions[0],positions[2],positions[4]=.5*sign,1.5*sign,-1.*sign
    return positions


def preview_route(enabled,audit,row):
    """Bind the opt-in direction to seed one, including its actual joint endpoint."""
    if type(enabled) is not bool:raise ValueError('pre-place-first flag must be boolean')
    if audit.get('pre_place_first_seed_policy','none')!=(PRE_PLACE_FIRST if enabled else 'none'):
        raise ValueError('pre-place-first probe policy differs')
    if enabled and row['seed_index']==1:
        if row.get('placement_seed_route')!=PRE_PLACE_ROUTE:raise ValueError('pre-place-first route differs')
        return 'pre_place','place',0
    if 'placement_seed_route' in row:raise ValueError('unrequested pre-place-first seed route')
    return 'place','pre_place',-1


def attachment_check(observation,nominal,reference,model):
    from math import dist,radians
    from .attachment_calibration import observation_errors,measured_object_pose,rotation_distance
    from .geometry import pose_from_dict,relative_pose
    errors=observation_errors(observation)
    if errors:raise ValueError('; '.join(errors))
    if observation.get('sampling_policy')!='shared_measured_fk_sampling_v2':
        raise ValueError('attachment check requires full measured FK sampling')
    measured=measured_object_pose(nominal,reference['sample']['pose'],observation['sample']['pose'],
        observation['fk_sampling']['response_poses'][1])
    local=relative_pose(pose_from_dict(observation['hand_pose']),pose_from_dict(measured),'panda_hand').as_dict()
    delta=dist([local['position'][k] for k in 'xyz'],[model['position'][k] for k in 'xyz'])
    angle=rotation_distance(local,model)
    return dict(observation=deepcopy(observation),nominal_object_pose=deepcopy(nominal),
        original_reference=deepcopy(reference),owned_model=deepcopy(model),measured_local=local,
        translation_delta_m=delta,orientation_delta_rad=angle,maximum_translation_m=.002,
        maximum_rotation_rad=radians(1.),passed=delta<=.002 and angle<=radians(1.),model_written=False)


def verify_attachment(node,field,complete,*,after_monotonic_s=None):
    from .attachment_calibration import observe
    from .execution_scene_readback import snapshot_errors
    operation=node.private_loaded_execution;original=operation.anchor
    def require_owner():
        if (node.private_loaded_execution is not operation
                or node.payload_contact_session.phase!='ATTACHED_TRANSFER' or node.payload_contact_session.busy
                or node.payload_contact_session.events[-1]['sequence']!=original['source_event_sequence']
                or snapshot_errors(original['source_expected'],node.payload_contact_session.expected)):
            raise ValueError('private loaded owner changed during '+field)
    try:require_owner()
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        node.finish_failed(str(error));return
    def received(observation):
        if not node.active:return
        try:
            require_owner()
            proof=attachment_check(observation,node.candidate['object_pose'],
                node.owned_attachment_calibration_reference,node.candidate['object_in_hand_pose'])
            operation.audit[field]=proof
            if not proof['passed']:raise ValueError('measured payload differs from the calibrated model')
            complete()
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
            node.finish_failed('private loaded attachment '+field+': '+str(error))
    failed=lambda why:node.finish_failed('private loaded observation '+field+': '+str(why))
    if after_monotonic_s is None:
        observe(node,'panda_link0',received,failed)
    else:
        from .measured_fk_sampling import observe_fk
        observe_fk(node,'panda_link0',received,failed,after_monotonic_s=after_monotonic_s)


def verify_post_transfer(node,complete):
    verify_attachment(node,'post_transfer_attachment_check',complete)


def loaded_state(state):
    names=list(state.joint_state.name);positions=list(state.joint_state.position)
    if (len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9
            or any(not isfinite(v) for v in positions) or state.multi_dof_joint_state.joint_names
            or len(state.attached_collision_objects)!=1):
        raise ValueError('private loaded reverse requires nine finite joints and one payload')
    body=state.attached_collision_objects[0]
    if body.link_name!='panda_hand' or body.object.id!='target_cube' or body.object.header.frame_id!='panda_hand' or body.touch_links:
        raise ValueError('private loaded reverse payload owner/frame/touch links differ')
    return dict(zip(names,positions)),body.object


class Probe:
    def __init__(self,node,state,place,pre_place,scope,complete,*,candidate_id=None):
        from .execution_scene_readback import _pose
        if getattr(node,'loaded_reverse_branch_policy','none')!=POLICY or scope not in ('nominal_precheck','measured_execution'):
            raise ValueError('private loaded reverse requires an explicit diagnostic scope')
        expected_source='APPROACH_WORLD' if scope=='nominal_precheck' else 'ATTACHED_TRANSFER'
        if node.payload_contact_session.phase!=expected_source:
            raise ValueError('private loaded reverse source phase differs from its scope')
        self.node=node;self.state=deepcopy(state);self.place=deepcopy(place);self.pre=deepcopy(pre_place)
        self.values,self.payload=loaded_state(self.state)
        for pose in (place,pre_place):
            _pose(pose)
            if pose['frame_id']!='panda_link0':raise ValueError('loaded reverse goals require the base frame')
        if (any(place['position'][k]!=pre_place['position'][k] for k in ('x','y'))
                or place['orientation']!=pre_place['orientation'] or pre_place['position']['z']<=place['position']['z']):
            raise ValueError('loaded reverse requires the unchanged vertical pre-place goal')
        self.complete=complete;self.reports=[];self.index=-1
        self.pre_place_first=getattr(node,'use_pre_place_first_ik_seed',False)
        if type(self.pre_place_first) is not bool:raise ValueError('pre-place-first flag must be boolean')
        self.audit=dict(policy=POLICY,spec=deepcopy(SPEC),scope=scope,place=deepcopy(place),pre_place=deepcopy(pre_place),
            candidate_id=candidate_id,
            initial_joint_names=list(self.state.joint_state.name),initial_joint_positions=list(self.state.joint_state.position),
            reports=self.reports,completed=False)
        if self.pre_place_first:self.audit['pre_place_first_seed_policy']=PRE_PLACE_FIRST
        self.seed_hint=None
        if scope=='measured_execution' and getattr(node,'use_nominal_placement_ik_seed',False):
            from .placement_ik_seed import OutsideReuseEnvelope,from_node
            try:
                self.seed_hint=from_node(node,candidate_id,place,pre_place)
                self.audit['nominal_ik_seed_hint']=deepcopy(self.seed_hint)
            except OutsideReuseEnvelope as error:
                self.audit['nominal_ik_seed_refusal']=deepcopy(error.evidence)
        node.loaded_reverse_probe_audits.append(self.audit)

    def start(self):self.next()

    def next(self,reason=''):
        n=self.node
        if not n.active:return
        if self.index>=0 and reason:self.reports[-1]['reason']=str(reason)
        self.index+=1
        if self.index==SPEC['maximum_seeds']:
            self.audit['completed']=True;self.complete(self.reports);return
        try:
            remaining=n.computation_budget.admit('private_loaded_reverse_seed')
            state=deepcopy(self.state)
            if self.index:
                values=dict(zip(ARM,original_home_offset_seed(self.index)))
                for i,name in enumerate(state.joint_state.name):
                    if name in ARM:state.joint_state.position[i]=values[name]
            if self.index==1 and self.seed_hint is not None:
                values=dict(zip(self.seed_hint['joint_names'],self.seed_hint['positions']))
                state.joint_state.position=[values.get(name,p) for name,p in zip(state.joint_state.name,state.joint_state.position)]
            report=dict(seed_index=self.index,executed=False,reverse_valid=False,
                remaining_original_budget_s=remaining,budget_admitted_at=n.computation_budget.events[-1]['monotonic_s'],ik={},reverse={})
            self.reports.append(report)
            if self.pre_place_first and self.index==1:report['placement_seed_route']=deepcopy(PRE_PLACE_ROUTE)
            if self.index==1 and self.seed_hint is not None:report['ik_seed_origin']=self.seed_hint['policy']
            query=prediction_request(n,state,self.payload,'ATTACHED_DESCENT',0)
            ik_target,_,_=preview_route(self.pre_place_first,self.audit,report)
            stamped=n.to_pose_stamped(self.pre if ik_target=='pre_place' else self.place)
            query.header=deepcopy(stamped.header);query.waypoints=[deepcopy(stamped.pose)]
            call_prediction(n,query,report['ik'],self.ik,lambda why:self.rejected(report['ik'],0,why))
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            n.finish_failed('private loaded reverse seed admission: '+str(error))

    def rejected(self,report,mode,reason):
        if geometric_rejection(self.node.private_prediction_events,report,mode,'ATTACHED_DESCENT'):self.next(reason)
        else:self.node.finish_failed('private loaded reverse non-geometric reply: '+str(reason))

    def ik(self,response):
        n=self.node
        if not n.active:return
        try:
            values,canonical_payload=loaded_state(response.solution)
            if any(values[f]!=self.values[f] for f in FINGERS):raise ValueError('loaded IK changed measured/nominal fingers')
            n.computation_budget.check()
            _,preview_target,endpoint=preview_route(self.pre_place_first,self.audit,self.reports[-1])
            target=self.place if preview_target=='place' else self.pre
            request=n.make_cartesian_request(target,n.cartesian_retry_max_step,
                start_state_override=deepcopy(response.solution),step_name='private_loaded_reverse_descent')
            request.waypoints=[n.to_pose(target)];request.avoid_collisions=True
            # MoveIt canonicalizes object/primitive poses in RobotState replies.
            # Keep the accepted returned seed and its exact payload together.
            query=prediction_request(n,response.solution,canonical_payload,'ATTACHED_DESCENT',1,cartesian=request)
            report=self.reports[-1]['reverse']
            def accepted(value):
                try:
                    if not isfinite(value.fraction) or not 0<=value.fraction<=1:
                        raise ValueError('loaded reverse fraction is nonfinite/out of range')
                    path=value.trajectory.joint_trajectory
                    if (list(path.joint_names)!=ARM or len(path.points)<2 or any(len(p.positions)!=7
                            or any(not isfinite(v) for v in p.positions) for p in path.points)):
                        raise ValueError('loaded reverse path shape is invalid')
                    actual,_=loaded_state(value.solution)
                    if any(actual[f]!=self.values[f] for f in FINGERS):raise ValueError('loaded reverse changed fingers')
                    if any(actual[j]!=v for j,v in zip(ARM,path.points[-1].positions)):
                        raise ValueError('loaded reverse endpoint differs from the returned path')
                    if any(abs(values[j]-v)>1e-9 for j,v in zip(ARM,path.points[0].positions)):
                        raise ValueError('loaded preview start differs from the accepted IK seed')
                    from .pick_plan_pipeline import normalized_joint_limit_margin
                    margin=min(normalized_joint_limit_margin(ARM,list(p.positions)) for p in path.points)
                    report.update(fraction=float(value.fraction),joint_names=list(path.joint_names),
                        joint_positions=[list(p.positions) for p in path.points],joint_limit_margin=margin)
                    if value.fraction!=1. or margin<n.grasp_candidate_prevalidation_min_joint_limit_margin:
                        self.next('complete loaded reverse path/joint margin rejected');return
                    self.reports[-1].update(reverse_valid=True,pre_grasp_joint_names=ARM[:],
                        pre_grasp_joint_positions=list(path.points[endpoint].positions),joint_limit_margin=margin,
                        reason='private loaded reverse seed only; forward whole suffix remains required')
                    self.next()
                except (ValueError,KeyError,TypeError,AttributeError) as error:
                    n.finish_failed('private loaded reverse path evidence: '+str(error))
            call_prediction(n,query,report,accepted,lambda why:self.rejected(report,1,why))
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            n.finish_failed('private loaded reverse IK evidence/budget: '+str(error))


class LoadedFeedbackStale(ValueError):
    def __init__(self,feedback,*,checked_at=None,ros_ns=None,received_at=None):
        self.header_age_s=feedback['header_age_s'];self.receipt_age_s=feedback['receipt_age_s']
        self.observation=dict(header_age_s=self.header_age_s,receipt_age_s=self.receipt_age_s,
            stamp_ns=feedback.get('stamp_ns'),checked_monotonic_s=checked_at,
            ros_now_ns=ros_ns,joint_received_monotonic_s=received_at)
        super().__init__('loaded branch needs fresh stationary measured feedback')


def dispatch_anchor_pending(node,anchor,*,after=None,receipts=None):
    from .attachment_calibration import CalibrationReferenceStale
    from .loaded_transfer_watch import ACQUISITION_CLOCK
    from .shared_hand_execution import FeedbackAdmissionError
    from .shared_hold_clock_alignment import waitable
    node.computation_budget.check()
    try:
        current=verify_anchor(node,anchor)
        if after is not None:
            receipts.update(joint=current['joint_received_monotonic_s'],
                            payload=current['physical_reference']['sample']['received_monotonic_s'])
            if not all(after<stamp<=current['captured_monotonic_s'] for stamp in receipts.values()):
                return 'waiting for post-preflight joint and payload receipts'
    except LoadedFeedbackStale as error:
        return f'waiting for fresh loaded joint feedback: header={error.header_age_s:.6f}s receipt={error.receipt_age_s:.6f}s'
    except CalibrationReferenceStale as error:
        if (getattr(node,'enable_flat_transfer_spline_projection',False)
                or getattr(node,'enable_calibrated_suffix',False)
                and getattr(node,'loaded_transfer_pose_clock',None)==ACQUISITION_CLOCK):
            return f'waiting for fresh loaded payload feedback: receipt={error.age_s:.6f}s'
        raise
    except FeedbackAdmissionError as error:
        if waitable(error.evidence):return 'waiting for the loaded joint header clock'
        raise
    return None


def execution_anchor(node,*,joint_receipt=None):
    from .attachment_calibration import reference,scene_with_pose
    from .execution_scene_readback import snapshot_errors
    from .shared_hand_execution import measured_feedback
    now=time.monotonic()
    ros_now=node.get_clock().now().nanoseconds
    message,received=joint_receipt if joint_receipt is not None else (
        node.latest_joint_state,node.latest_joint_state_received_monotonic_s)
    sec,nanosec=divmod(ros_now,1_000_000_000)
    feedback=measured_feedback(message,sec+nanosec*1e-9,now-received)
    if any(feedback[k]>.15 for k in ('header_age_s','receipt_age_s')):
        raise LoadedFeedbackStale(feedback,checked_at=now,ros_ns=ros_now,received_at=received)
    if any(abs(p-.024)>.004 for p in feedback['positions'][7:]) or abs(feedback['positions'][7]-feedback['positions'][8])>.001:
        raise ValueError('loaded branch requires a stationary closed held hand')
    scene=deepcopy(node.payload_contact_session.expected)
    if snapshot_errors(scene_with_pose(scene,node.candidate['object_in_hand_pose']),scene):
        raise ValueError('loaded branch candidate is not the calibrated owned payload')
    samples=node.payload_recovery_measurements.samples
    if not samples:raise ValueError('loaded branch physical reference missing')
    return dict(feedback=feedback,physical_reference=reference(samples[-1],now),source_expected=scene,
        captured_monotonic_s=now,ros_now_ns=ros_now,joint_received_monotonic_s=received,
        source_event_sequence=node.payload_contact_session.events[-1]['sequence'],
        place=deepcopy(node.candidate['place_pose']),pre_place=deepcopy(node.candidate['pre_place_pose']))


def verify_anchor(node,anchor,*,joint_receipt=None):
    from math import dist,radians
    from .attachment_calibration import rotation_distance
    from .execution_scene_readback import snapshot_errors
    current=execution_anchor(node) if joint_receipt is None else execution_anchor(node,joint_receipt=joint_receipt)
    if snapshot_errors(anchor['source_expected'],current['source_expected']):
        raise ValueError('loaded source changed during private suffix planning')
    if anchor['source_event_sequence']!=current['source_event_sequence']:
        raise ValueError('loaded owner epoch changed during private suffix planning')
    if any(anchor[k]!=current[k] for k in ('place','pre_place')):
        raise ValueError('loaded target changed during private suffix planning')
    a,b=anchor['feedback']['positions'],current['feedback']['positions']
    if any(abs(x-y)>(.001 if i<7 else .0001) for i,(x,y) in enumerate(zip(a,b))):
        raise ValueError('held robot/fingers changed during private suffix planning')
    before=anchor['physical_reference']['sample'];after=current['physical_reference']['sample']
    if after['sequence']<before['sequence'] or after['received_monotonic_s']<before['received_monotonic_s']:
        raise ValueError('loaded physical receipt moved backwards')
    position=lambda sample:[sample['pose']['position'][k] for k in 'xyz']
    if dist(position(before),position(after))>.002 or rotation_distance(before['pose'],after['pose'])>radians(1.):
        raise ValueError('held payload moved/rotated during private suffix planning')
    return current


class Execution:
    """Replan from measured calibrated ownership; cache only a fully checked suffix."""
    def __init__(self,node):
        from .placement_fallback import owned_loaded_state
        from .post_lift_refresh import selected_calibration
        selected_calibration(node.payload_contact_session.events,getattr(node,'post_lift_refresh_policy','none'),
            getattr(node,'post_lift_refresh_events',[]))
        self.node=node;self.state,_=owned_loaded_state(node)
        self.anchor=execution_anchor(node)
        self.spline_schedule=None
        self.audit=dict(policy=POLICY,source='measured_calibrated_owner',anchor=deepcopy(self.anchor),
            branches=[],selected_seed_index=None,whole_suffix_passed=False,transfer_admitted=False)
        self.duration_screen=getattr(node,'enable_flat_transfer_duration_screen',False)
        if self.duration_screen:
            from .loaded_transfer_duration import SPEC as DURATION_SPEC
            self.audit['duration_screen_spec']=deepcopy(DURATION_SPEC)
        node.loaded_reverse_execution_audits.append(self.audit)
        self.branches=[];self.index=0;self.trial=None

    def start(self):
        if getattr(self.node,'loaded_start_alignment_policy','none')!='none':
            from .loaded_start_alignment import start
            verify_attachment(self.node,'pre_transfer_attachment_check',lambda:start(self))
        else:
            verify_attachment(self.node,'pre_transfer_attachment_check',self.start_probe)

    def start_probe(self):
        if not self.node.active:return
        if getattr(self.node,'enable_carry_prefix_join',False):
            from .carry_prefix_join import start
            if 'prefix_start_join' not in self.audit:
                start(self,self.node.carry_prefix_fixture);return
            join=self.audit['prefix_start_join']
            if join['decision']!='not_required' and 'post_anchor' not in join:
                self.node.finish_failed('carry prefix join has no fresh measured endpoint');return
        if getattr(self.node,'loaded_hold_probe_policy','none')!='none' and 'stationary_hold' not in self.audit:
            from .loaded_hold_probe import start
            start(self,self.start_probe);return
        if 'stationary_hold' in self.audit and self.audit['stationary_hold']['outcome']!='SUCCESS':
            self.node.finish_failed('stationary loaded hold has no successful terminal');return
        if getattr(self.node,'carry_prefix_fixture',None) is not None:
            from .carry_prefix_admission import observe
            if 'carry_prefix_admission' in self.audit:
                self.node.finish_failed('carry prefix admission repeated');return
            observe(self,self.node.carry_prefix_fixture);return
        try:
            self.node.computation_budget.check()
            self.anchor=verify_anchor(self.node,self.anchor)
            self.audit['anchor']=deepcopy(self.anchor)
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            self.node.finish_failed('private loaded refreshed start: '+str(error));return
        def completed(reports):
            from .pick_plan_pipeline import rank_reverse_joint_branches
            self.branches=rank_reverse_joint_branches(self.state,reports)[:3]
            if self.duration_screen:
                from .loaded_transfer_duration import prioritize
                self.branches=prioritize(self.branches)
                self.audit['duration_seed_order']=[row['seed_index'] for row in self.branches]
            self.next()
        try:
            Probe(self.node,self.state,self.anchor['place'],self.anchor['pre_place'],'measured_execution',completed,
                  candidate_id=self.node.candidate['candidate_id']).start()
        except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
            self.node.finish_failed('private loaded placement seed admission: '+str(error))

    def next(self):
        from .loaded_path_precheck import LoadedPathPrecheck
        n=self.node
        if not n.active:return
        if self.index>=len(self.branches):
            n.finish_failed('private calibrated placement branches exhausted; no transfer commanded');return
        try:
            n.computation_budget.check();verify_anchor(n,self.anchor)
            branch=self.branches[self.index];self.index+=1
            initial=self.state.joint_state
            report=dict(seed_index=branch['seed_index'],passed=False,checks=[],transfer_commanded=False)
            self.audit['branches'].append(report)
            def completed(passed,checks,reason):
                if not n.active:return
                report.update(passed=passed,checks=checks,reason=reason)
                if not passed:
                    if not typed_suffix_failure(n,checks,binding=(initial.name,initial.position,branch)):
                        n.finish_failed('private calibrated suffix failed without a typed geometric rejection');return
                    self.next();return
                try:
                    n.computation_budget.check()
                    self.audit['confirmed_anchor']=verify_anchor(n,self.anchor)
                    self.audit.update(selected_seed_index=branch['seed_index'],whole_suffix_passed=True)
                    from .shared_arm_timing import trajectory_digest
                    transfer=trial.trajectories['transfer']
                    from rosidl_runtime_py.convert import message_to_ordereddict
                    self.audit['transfer_trajectory']=message_to_ordereddict(transfer)
                    self.audit['transfer_input_sha256']=trajectory_digest(transfer)
                    self.trial=trial
                    n.accept_private_loaded_transfer(self)
                except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
                    n.finish_failed('private calibrated transfer admission: '+str(error))
            options = {'velocity_limited_descent': True} if getattr(n,'enable_velocity_limited_descent',False) else {}
            trial=LoadedPathPrecheck(n,n.candidate,self.state,completed,**options)
            trial.state=deepcopy(self.state);trial.place=deepcopy(self.anchor['place']);trial.pre_place=deepcopy(self.anchor['pre_place'])
            positions=dict(zip(branch['pre_grasp_joint_names'],branch['pre_grasp_joint_positions']))
            def transfer_planned():
                if getattr(self,'duration_screen',False):
                    from .loaded_transfer_duration import defer_retry,screen
                    screen(self,trial,report,trial.descent,lambda:defer_retry(self,report,self.next))
                else:trial.descent()
            hint=getattr(n,'transfer_geometric_hint',None)
            options={}
            if hint is not None and branch['seed_index']==hint['measured_seed']:
                from .loaded_transfer_hint import propose
                options['trajectory_proposal']=lambda trajectory,check:propose(n,branch,trajectory,check)
            trial.plan('transfer',trial.pre_place,transfer_planned,n.place_transfer_max_joint_path_length,
                       joint_target=[positions[name] for name in ARM],**options)
        except (ValueError,KeyError,TypeError,AttributeError,BudgetExceeded) as error:
            n.finish_failed('private calibrated suffix admission: '+str(error))


def typed_suffix_failure(node,checks,*,binding=None):
    if not checks:return False
    report=checks[-1];stage=report.get('stage','')
    from .loaded_transfer_length_bound import FIELD, valid_rejection
    if FIELD in report:
        return (node.loaded_reverse_branch_policy==POLICY
                and valid_rejection(checks,node.place_transfer_max_joint_path_length,binding))
    phase=('ATTACHED_DESCENT' if stage.startswith('descent_') else
           {'lift':'ATTACHED_LIFT','transfer':'ATTACHED_TRANSFER','retreat':'RELEASED_CLEARANCE','home':'FINISHED_WORLD'}.get(stage))
    sequence=report.get('private_prediction_sequence')
    if not phase or type(sequence) is not int or not 1<=sequence<=len(node.private_prediction_events):return False
    event=node.private_prediction_events[sequence-1]
    quality=report.get('quality_rejection')
    if quality is not None:
        limit=({'transfer':node.place_transfer_max_joint_path_length,
                'retreat':node.release_retreat_max_joint_path_length}.get(stage))
        value=quality.get('value')
        return (quality.get('kind')=='joint_path_length' and limit is not None and quality.get('limit')==limit
                and type(value) in (int,float) and isfinite(value) and value>limit
                and report.get('joint_path_length_rad')==value and event['errors']==[]
                and event['source_validation_errors']==[] and event['phase']==phase)
    return geometric_rejection(node.private_prediction_events,report,event['mode'],phase)


def nominal_branch_geometric_rejection(node,report,candidate_id):
    """Recognize an exhausted owned aggregate without promoting any failed path."""
    try:
        from moveit_msgs.msg import RobotState
        from .pick_plan_pipeline import rank_reverse_joint_branches,normalized_joint_limit_margin
        from .loaded_transfer_length_bound import FIELD
        if (node.loaded_reverse_branch_policy!=POLICY or report['stage']!='private_reverse_place_branch'
                or report['success'] is not False or report['executed'] is not False
                or report['nominal_payload_attached'] is not True):return False
        index=report['probe_audit_index'];audits=node.loaded_reverse_probe_audits
        if type(index) is not int or not 0<=index<len(audits):return False
        audit=audits[index];seeds=audit['reports'];events=node.private_prediction_events
        if (audit['policy']!=POLICY or audit['spec']!=SPEC or audit['scope']!='nominal_precheck'
                or audit['completed'] is not True or audit['candidate_id']!=candidate_id
                or not candidate_id or report['seed_checks']!=seeds or len(seeds)!=3):return False
        names=audit['initial_joint_names'];positions=audit['initial_joint_positions']
        if (len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(positions)!=9
                or any(type(v) not in (int,float) or not isfinite(v) for v in positions)):return False
        def accepted(value,mode):
            sequence=value['private_prediction_sequence']
            if type(sequence) is not int or not 1<=sequence<=len(events):return False
            event=events[sequence-1];request=event['request']
            return (event['mode']==request['mode']==mode and event['phase']==request['phase']=='ATTACHED_DESCENT'
                and event['source_phase']==request['source_phase']=='APPROACH_WORLD'
                and event['executed'] is False and event['errors']==[] and event['source_validation_errors']==[]
                and event['diagnostic_validation_errors']==[] and event['goal_clearance_validation_errors']==[]
                and event['source_acquisition_report']['valid'] is True and (mode==0 or event['fraction']==1.))
        for i,seed in enumerate(seeds):
            if type(seed['seed_index']) is not int or seed['seed_index']!=i or seed['executed'] is not False:return False
            enabled=getattr(node,'use_pre_place_first_ik_seed',False)
            ik_key,preview_key,endpoint=preview_route(enabled,audit,seed)
            if enabled:
                for label,key in (('ik',ik_key),('reverse',preview_key)):
                    sequence=seed[label].get('private_prediction_sequence')
                    if sequence is None:continue
                    if type(sequence) is not int or not 1<=sequence<=len(events):return False
                    request=events[sequence-1]['request'];target=audit[key]
                    if (request['header']['frame_id']!=target['frame_id']
                            or request['waypoints']!=[dict(position=target['position'],orientation=target['orientation'])]):return False
            if not accepted(seed['ik'],0):
                if seed['reverse_valid'] is not False or not geometric_rejection(events,seed['ik'],0,'ATTACHED_DESCENT'):return False
                continue
            reverse=seed['reverse']
            if not accepted(reverse,1):
                if seed['reverse_valid'] is not False or not geometric_rejection(events,reverse,1,'ATTACHED_DESCENT'):return False
                continue
            points=reverse['joint_positions']
            if (reverse['joint_names']!=ARM or not isinstance(points,list) or len(points)<2
                    or any(len(p)!=7 or any(type(v) not in (int,float) or not isfinite(v) for v in p) for p in points)):return False
            margin=min(normalized_joint_limit_margin(ARM,p) for p in points)
            if enabled:
                joints=events[reverse['private_prediction_sequence']-1]['request']['start_state']['joint_state']
                start=dict(zip(joints['name'],joints['position']))
                if any(abs(p-start[name])>1e-9 for p,name in zip(points[0],ARM)):return False
            if (type(reverse['joint_limit_margin']) not in (int,float) or not isfinite(reverse['joint_limit_margin'])
                    or abs(margin-reverse['joint_limit_margin'])>1e-9
                    or type(reverse['fraction']) not in (int,float) or not isfinite(reverse['fraction'])
                    or reverse['fraction']!=1.):return False
            valid=reverse['fraction']==1. and margin>=node.grasp_candidate_prevalidation_min_joint_limit_margin
            if type(seed['reverse_valid']) is not bool or seed['reverse_valid']!=valid:return False
            if valid and (seed['pre_grasp_joint_names']!=ARM or seed['pre_grasp_joint_positions']!=points[endpoint]):return False
        state=RobotState();state.joint_state.name=names;state.joint_state.position=positions
        branches=rank_reverse_joint_branches(state,seeds)[:3];attempts=report.get('attempts',[])
        if len(attempts)!=len(branches):return False
        for attempt,branch in zip(attempts,branches):
            checks=attempt['checks']
            if (type(attempt['seed_index']) is not int or attempt['seed_index']!=branch['seed_index']
                    or attempt['success'] is not False or attempt['executed'] is not False
                    or attempt['loaded_state_max_joint_delta_rad']!=branch['loaded_state_max_joint_delta_rad']
                    or not checks or checks[-1]['success'] is not False
                    or any(check['executed'] is not False for check in checks)
                    or any(check['success'] is not True for check in checks[:-1])):return False
            leaf=checks[-1];stage=leaf['stage']
            if FIELD in leaf:
                if not typed_suffix_failure(node,checks,binding=(names,positions,branch)):return False
                continue
            sequence=leaf['private_prediction_sequence']
            phase=('ATTACHED_DESCENT' if stage.startswith('descent_') else
                {'transfer':'ATTACHED_TRANSFER','retreat':'RELEASED_CLEARANCE','home':'FINISHED_WORLD'}.get(stage))
            if not phase or type(sequence) is not int or not 1<=sequence<=len(events):return False
            event=events[sequence-1]
            if leaf.get('quality_rejection') is not None:
                from .pick_plan_pipeline import joint_path_length
                witness=leaf['quality_path_witness'];points=witness['positions']
                if (not typed_suffix_failure(node,checks) or witness['joint_names']!=ARM
                        or not isinstance(points,list) or not 2<=len(points)<=4096
                        or any(len(p)!=7 or any(type(v) not in (int,float) or not isfinite(v) for v in p) for p in points)
                        or abs(joint_path_length(points)-leaf['quality_rejection']['value'])>1e-9
                        or event['mode']!=2 or event['request']['mode']!=2 or event['request']['phase']!=phase
                        or event['source_phase']!=event['request']['source_phase'] or event['source_phase']!='APPROACH_WORLD'
                        or event['executed'] is not False or event['source_acquisition_report']['valid'] is not True
                        or event['fraction']!=1. or event['diagnostic_validation_errors'] or event['goal_clearance_validation_errors']):return False
            elif not geometric_rejection(events,leaf,event['mode'],phase):return False
        return True
    except (ValueError,KeyError,TypeError,IndexError,AttributeError,OverflowError):return False


def readback_errors(task):
    try:
        from .placement_ik_seed import readback_errors as seed_errors
        problems=seed_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .loaded_transfer_orientation import readback_errors as orientation_errors
        problems=orientation_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .loaded_start_alignment import readback_errors as alignment_errors
        problems=alignment_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .loaded_hold_probe import readback_errors as hold_errors
        problems=hold_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .loaded_transfer_duration import readback_errors as duration_errors
        problems=duration_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .post_lift_refresh import readback_errors as refresh_errors,selected_calibration
        problems=refresh_errors(task)
        if problems:raise ValueError('; '.join(problems))
        from .upright_grasp import readback_errors as upright_errors
        problems=upright_errors(task)
        if problems:raise ValueError('; '.join(problems))
        policy=task.get('loaded_reverse_branch_policy','none')
        pre_place_first=task.get('use_pre_place_first_ik_seed',False)
        if type(pre_place_first) is not bool or pre_place_first and policy!=POLICY:
            raise ValueError('pre-place-first seed requires explicit private loaded policy')
        probes=task.get('loaded_reverse_probe_audits',[]);executions=task.get('loaded_reverse_execution_audits',[])
        if policy=='none':
            if probes or executions:raise ValueError('unrequested loaded reverse activity')
            return []
        if policy!=POLICY or task.get('use_cartesian_pre_place_transfer') is not False or task.get('use_ompl_for_place') is not True:
            raise ValueError('loaded branch policy/actual placement route differs')
        from .pick_plan_pipeline import normalized_joint_limit_margin
        from .shared_numeric_limits import balance_at
        from .attachment_calibration import reference,rotation_distance
        from .execution_scene_readback import snapshot_errors
        from math import dist,radians
        events=task['private_prediction_events']
        measured=[]
        for audit in probes:
            if audit['policy']!=POLICY or audit['spec']!=SPEC or audit['scope'] not in ('nominal_precheck','measured_execution'):
                raise ValueError('loaded probe scope/bounds changed')
            if audit.get('pre_place_first_seed_policy','none')!=(PRE_PLACE_FIRST if pre_place_first else 'none'):
                raise ValueError('pre-place-first probe policy differs')
            if audit['scope']=='measured_execution':measured.append(audit)
            names=audit['initial_joint_names'];values=audit['initial_joint_positions']
            if len(names)!=9 or set(names)!=set(ARM+FINGERS) or len(values)!=9 or any(not isfinite(v) for v in values):
                raise ValueError('loaded probe initial state incomplete')
            initial=dict(zip(names,values));reports=audit['reports']
            if len(reports)>3 or audit['completed'] and len(reports)!=3:raise ValueError('loaded seed denominator changed')
            if reports and 'private_prediction_sequence' in reports[0]['ik']:
                from .geometry import compose_pose
                from .execution_scene_readback import _pose
                from .pick_plan_pipeline import object_aligned_place_pose
                request=events[reports[0]['ik']['private_prediction_sequence']-1]['request']
                payload=request['payload']
                local=compose_pose(_pose(payload['pose']),_pose(payload['primitive_poses'][0]),'panda_hand').as_dict()
                expected_goal=object_aligned_place_pose(task['shared_grasp_contract']['place_center'],local)
                if (audit['place']['frame_id']!=expected_goal['frame_id']
                        or dist([audit['place']['position'][k] for k in 'xyz'],[expected_goal['position'][k] for k in 'xyz'])>1e-9
                        or rotation_distance(audit['place'],expected_goal)>1e-7):
                    raise ValueError('loaded branch changed the object-aligned placement goal')
                expected_pre=deepcopy(expected_goal);expected_pre['position']['z']+=max(.05,task['pre_place_height_offset'])
                if (dist([audit['pre_place']['position'][k] for k in 'xyz'],[expected_pre['position'][k] for k in 'xyz'])>1e-9
                        or rotation_distance(audit['pre_place'],expected_pre)>1e-7):
                    raise ValueError('loaded branch changed the fixed pre-place goal')
            for index,row in enumerate(reports):
                if (type(row['seed_index']) is not int or row['seed_index']!=index or row['executed'] is not False
                        or abs(balance_at(task['computation_budget'],row['budget_admitted_at'])-row['remaining_original_budget_s'])>1e-8):
                    raise ValueError('loaded seed/budget evidence differs')
                ik_key,preview_key,endpoint=preview_route(pre_place_first,audit,row)
                for label,mode,target in (('ik',0,audit[ik_key]),('reverse',1,audit[preview_key])):
                    report=row[label]
                    if 'private_prediction_sequence' not in report:continue
                    sequence=report['private_prediction_sequence']
                    if type(sequence) is not int or not 1<=sequence<=len(events):raise ValueError('loaded query sequence invalid')
                    event=events[sequence-1];request=event['request'];joints=request['start_state']['joint_state']
                    positions=dict(zip(joints['name'],joints['position']))
                    source_phase='APPROACH_WORLD' if audit['scope']=='nominal_precheck' else 'ATTACHED_TRANSFER'
                    if (event['mode']!=mode or request['mode']!=mode or event['phase']!='ATTACHED_DESCENT'
                            or event['source_phase']!=source_phase or request['source_phase']!=source_phase
                            or request['phase']!='ATTACHED_DESCENT' or event['executed'] is not False
                            or event['source_validation_errors'] or any(positions[f]!=initial[f] for f in FINGERS)
                            or request['header']['frame_id']!=target['frame_id']
                            or request['waypoints']!=[dict(position=target['position'],orientation=target['orientation'])]
                            or len(request['start_state']['attached_collision_objects'])!=1
                            or request['payload']['id']!='target_cube' or request['payload']['header']['frame_id']!='panda_hand'):
                        raise ValueError('loaded query pose/frame/owner/fingers differs')
                if row['reverse_valid']:
                    report=row['reverse'];event=events[report['private_prediction_sequence']-1]
                    positions=report['joint_positions'];joint_names=report['joint_names']
                    if joint_names!=ARM or len(positions)<2 or any(len(p)!=7 for p in positions):raise ValueError('loaded path shape differs')
                    margin=min(normalized_joint_limit_margin(ARM,p) for p in positions)
                    if (report['fraction']!=1. or event['fraction']!=1. or event['errors']
                            or margin<task['grasp_candidate_prevalidation_min_joint_limit_margin']
                            or abs(margin-report['joint_limit_margin'])>1e-9
                            or row['pre_grasp_joint_names']!=ARM or row['pre_grasp_joint_positions']!=positions[endpoint]):
                        raise ValueError('incomplete or below-margin loaded branch promoted')
                    joints=event['request']['start_state']['joint_state']
                    start=dict(zip(joints['name'],joints['position']))
                    if any(abs(p-start[name])>1e-9 for p,name in zip(positions[0],ARM)):
                        raise ValueError('loaded preview path start differs from IK result')
        if len(measured)>1 or len(executions)>1:raise ValueError('measured loaded search restarted')
        from .loaded_transfer_length_bound import verify_readback
        verify_readback(task,probes,measured,executions)
        for execution in executions:
            if execution['policy']!=POLICY or execution['source']!='measured_calibrated_owner':raise ValueError('measured source differs')
            anchor=execution['anchor']
            for proof in (anchor,execution.get('confirmed_anchor',anchor)):
                feedback=proof['feedback'];at=proof['captured_monotonic_s']
                reference(proof['physical_reference']['sample'],proof['physical_reference']['captured_monotonic_s'])
                if (abs(at-proof['joint_received_monotonic_s']-feedback['receipt_age_s'])>1e-9
                        or abs(proof['ros_now_ns']*1e-9-feedback['stamp_ns']*1e-9-feedback['header_age_s'])>1e-9
                        or any(not 0<=feedback[k]<=.15 for k in ('header_age_s','receipt_age_s'))):
                    raise ValueError('measured loaded feedback clocks differ')
                source=task['payload_contact_events'][proof['source_event_sequence']-1]
                if source['phase']!='ATTACHED_TRANSFER' or snapshot_errors(source['observed'],proof['source_expected']):
                    raise ValueError('measured loaded owner epoch differs')
                if (feedback['joint_names']!=ARM+FINGERS or len(feedback['positions'])!=9 or len(feedback['velocities'])!=9
                        or any(type(v) not in (int,float) or not isfinite(v) for v in feedback['positions']+feedback['velocities'])
                        or any(abs(v)>(.02 if i<7 else .002) for i,v in enumerate(feedback['velocities']))
                        or any(abs(v-.024)>.004 for v in feedback['positions'][7:])):
                    raise ValueError('measured loaded hold feedback differs')
            if execution['whole_suffix_passed']:
                confirmed=execution['confirmed_anchor']
                if (anchor['source_event_sequence']!=confirmed['source_event_sequence']
                        or snapshot_errors(anchor['source_expected'],confirmed['source_expected'])
                        or any(abs(a-b)>(.001 if i<7 else .0001) for i,(a,b) in enumerate(zip(
                            anchor['feedback']['positions'],confirmed['feedback']['positions'])))):
                    raise ValueError('measured robot/model changed during suffix planning')
                a=anchor['physical_reference']['sample']['pose'];b=confirmed['physical_reference']['sample']['pose']
                before=anchor['physical_reference']['sample'];after=confirmed['physical_reference']['sample']
                if after['sequence']<before['sequence'] or after['received_monotonic_s']<before['received_monotonic_s']:
                    raise ValueError('measured loaded physical receipt reversed')
                if dist([a['position'][k] for k in 'xyz'],[b['position'][k] for k in 'xyz'])>.002 or rotation_distance(a,b)>radians(1.):
                    raise ValueError('measured payload drift was promoted')
                selected=next((r for r in execution['branches'] if r['seed_index']==execution['selected_seed_index'] and r['passed']),None)
                if not selected or not all(c['success'] for c in selected['checks']) or selected['checks'][-1]['stage']!='home':
                    raise ValueError('measured whole suffix coverage missing')
        if task.get('final_state')=='SUCCESS':
            if len(executions)!=1 or len(measured)!=1 or not executions[0]['whole_suffix_passed'] or not executions[0]['transfer_admitted']:
                raise ValueError('successful task lacks a new measured calibrated branch')
            rows=[r for r in task['grasp_candidate_prevalidation_results'] if r.get('candidate_id')==task['selected_grasp_candidate_id']]
            reports=[c for row in rows for c in row.get('loaded_path_checks',[]) if c['stage']=='private_reverse_place_branch' and c['success']]
            if not reports:raise ValueError('selected grasp lacks a whole nominal private branch')
            for report in reports:
                probe=probes[report['probe_audit_index']]
                if (probe['scope']!='nominal_precheck' or probe['candidate_id']!=task['selected_grasp_candidate_id']
                        or probe['reports']!=report['seed_checks']):
                    raise ValueError('nominal selected branch lost its seed-source binding')
            import hashlib,json
            execution=executions[0]
            digest=hashlib.sha256(json.dumps(execution['transfer_trajectory'],sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
            timing=[e for e in task['arm_timing_events'] if e['step']=='ompl_to_pre_place' and e.get('controller_commanded')]
            if digest!=execution['transfer_input_sha256'] or len(timing)!=1 or timing[0]['input_trajectory_sha256']!=digest:
                raise ValueError('executed transfer differs from the measured private suffix')
            effective=selected_calibration(task['payload_contact_events'],task.get('post_lift_refresh_policy','none'),
                task.get('post_lift_refresh_events',[]))
            for field in ('pre_transfer_attachment_check','post_transfer_attachment_check'):
                post=execution[field]
                expected=attachment_check(post['observation'],post['nominal_object_pose'],post['original_reference'],post['owned_model'])
                if expected!=post or not post['passed']:raise ValueError(field+' calibrated attachment check differs')
                if (post['original_reference']!=effective['reference']
                        or post['nominal_object_pose']!=effective['nominal_object_pose']
                        or post['owned_model']!=effective['measured_object_in_hand_pose']):
                    raise ValueError('attachment check rewrote the owned calibration reference/model')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError,StopIteration,OverflowError) as error:
        return ['private loaded reverse evidence: '+str(error)]
