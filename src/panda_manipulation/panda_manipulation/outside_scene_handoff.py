"""Read-only, deadline-bounded agreement between MoveIt's scene and the held robot's joint stream."""
from copy import deepcopy
from math import isfinite
from time import monotonic
from .execution_scene_readback import snapshot_errors
from .payload_contact_session import scene_snapshot
from .shared_payload_contact import phase_errors
from .start_scene_admission import NAMES,identity,static_objects
from .velocity_limited_descent import MAX_AGE,check_feedback

LIMITS=(.005,)*7+(.001,)*2
MAX_READS=6
SPACING=.020
ORIGIN='/move_group/read_scene_origin'
SCENE_SERVICES=(ORIGIN,'/get_planning_scene')
EMPTY_GRAPH_REOBSERVATION='initial_empty_scene_graph_reobservation_v1'
CLOCK_UNCONFIRMED='ORIGIN_CLOCK_UNCONFIRMED'
LOCAL_CLOCK_DISCARDED='LOCAL_CLOCK_DISCARDED'
# One physics step in the admitted Gazebo workcell.
ORIGIN_CLOCK_STEP_NS=1_000_000
QUALIFIED_CONTROLLER_FRAME_NS=4_000_000
QUALIFIED_CONTROLLER_FRAME_BINDING=dict(
    policy='guarded_gazebo_controller_frame_reobservation_v1',
    update_rate_hz=250,period_ns=QUALIFIED_CONTROLLER_FRAME_NS,
    controllers_sha256='b45b05a3b1a3a7190eba402070142e1719e63a1b02f4f935ee5b57f423142db1')


class EmptySceneProviderGraph(ValueError):
    def __init__(self, providers, started, observed):
        super().__init__('ambiguous scene authority in ROS graph: '+str(providers))
        self.providers=providers
        self.started=started
        self.observed=observed


def discover_scene_providers(node):
    """Graph observation is not per-RPC authentication; keep the producer's own receipt as well."""
    from rclpy.impl.implementation_singleton import rclpy_implementation as rcl
    started=monotonic();expected={ORIGIN:'panda_manipulation_cpp/srv/ReadSceneOrigin','/get_planning_scene':'moveit_msgs/srv/GetPlanningScene'}
    providers={s:[] for s in expected}
    graph=node.get_node_names_and_namespaces();vanished=[]
    for name,ns in sorted(set(graph)):
        try:services=node.get_service_names_and_types_by_node(name,ns)
        except rcl.NodeNameNonExistentError:
            vanished.append((name,ns));continue
        for service,types in services:
            if service in expected:
                if types!=[expected[service]]:raise ValueError('unexpected scene service type')
                providers[service].append(ns.rstrip('/')+'/'+name)
    if sorted(node.get_node_names_and_namespaces())!=sorted(n for n in graph if n not in vanished):
        raise ValueError('ROS graph changed during scene provider observation')
    if providers[ORIGIN]!=['/move_group'] or len(providers['/get_planning_scene'])!=1:
        if not vanished and all(not owners for owners in providers.values()):
            raise EmptySceneProviderGraph(providers,started,monotonic())
        raise ValueError('ambiguous scene authority in ROS graph: '+str(providers))
    return dict(providers=providers,elapsed_s=monotonic()-started,unrelated_nodes_gone=len(vanished),per_rpc_authenticated=False,
                provider_name_multiplicity={ns.rstrip('/')+'/'+name:graph.count((name,ns)) for name,ns in set(graph)
                                            if any(ns.rstrip('/')+'/'+name in owners for owners in providers.values())})


def _scene_service_counts(node):
    counts={service:node.count_services(service) for service in SCENE_SERVICES}
    if any(type(count) is not int or not 0<=count<=1 for count in counts.values()):
        raise ValueError('conflicting scene service counts during empty graph reobservation')
    return counts


def validate_scene_graph_reobservation(graph):
    evidence=graph['empty_graph_reobservation']
    first,empty,scheduled,resampled,finished=(evidence[key] for key in (
        'first_started','first_observed','scheduled','second_started','second_observed'))
    before=evidence['first_service_counts']
    after=evidence['second_service_counts']
    providers=graph['providers']
    unique_owners={owner for owners in providers.values() for owner in owners}
    if (evidence['policy']!=EMPTY_GRAPH_REOBSERVATION
            or evidence['first_providers']!={service:[] for service in SCENE_SERVICES}
            or set(before)!=set(SCENE_SERVICES)
            or any(type(count) is not int or not 0<=count<=1 for count in before.values())
            or set(after)!=set(SCENE_SERVICES)
            or any(type(count) is not int or count!=1 for count in after.values())
            or not all(isfinite(t) for t in (first,empty,scheduled,resampled,finished,graph['elapsed_s']))
            or not 0<=first<=empty<=scheduled or not scheduled+SPACING<=resampled<=finished<=first+MAX_AGE
            or not 0<=graph['elapsed_s']<=finished-resampled
            or set(providers)!=set(SCENE_SERVICES) or providers[ORIGIN]!=['/move_group']
            or len(providers['/get_planning_scene'])!=1 or graph['per_rpc_authenticated'] is not False
            or graph['unrelated_nodes_gone']!=0
            or graph['provider_name_multiplicity']!={owner:1 for owner in unique_owners}):
        raise ValueError('invalid empty scene graph reobservation evidence')
    return evidence


def validate_scene_graph_resume(graph, admission):
    from .start_scene_admission import validate_readback

    evidence=validate_scene_graph_reobservation(graph)
    joint=evidence['measured_start']
    resumed=evidence['resumed']
    check_feedback(joint)
    if (not isfinite(resumed)
            or type(joint['stamp_ns']) is not int
            or joint['header_age_s']!=joint['ros_now_s']-joint['stamp_ns']*1e-9
            or abs(joint['observed_monotonic_s']-joint['received_monotonic_s']-joint['receipt_age_s'])>1e-8
            or not evidence['first_observed']<joint['received_monotonic_s']<=joint['observed_monotonic_s']
            or not evidence['second_observed']<=joint['observed_monotonic_s']<=resumed<=evidence['first_started']+MAX_AGE
            or joint['stamp_ns']<=admission['joint_state']['stamp_ns']):
        raise ValueError('empty scene graph reobservation lacks fresh stationary start feedback')
    validate_readback(admission,joint)


def schedule_scene_graph_reobservation(node, empty, ready, refuse, *, now=monotonic,
                                      observe=discover_scene_providers):
    from rclpy.clock import Clock,ClockType

    first_counts=_scene_service_counts(node)
    scheduled=now()
    if scheduled+SPACING>empty.started+MAX_AGE:
        raise ValueError('empty scene graph reobservation deadline exceeded')
    done=False

    def observe_once():
        nonlocal done
        if done:return
        done=True
        timer.cancel()
        node.destroy_timer(timer)
        if not node.active:return
        try:
            started=now()
            if not scheduled+SPACING<=started<=empty.started+MAX_AGE:
                raise ValueError('empty scene graph reobservation deadline or timer differs')
            graph=observe(node)
            second_counts=_scene_service_counts(node)
            graph['empty_graph_reobservation']=dict(
                policy=EMPTY_GRAPH_REOBSERVATION,first_started=empty.started,first_observed=empty.observed,
                first_providers=empty.providers,first_service_counts=first_counts,scheduled=scheduled,
                second_started=started,second_observed=now(),second_service_counts=second_counts)
            validate_scene_graph_reobservation(graph)
        except (KeyError,TypeError,ValueError,RuntimeError) as error:
            refuse(str(error))
            return
        ready(graph)

    timer=node.create_timer(SPACING,observe_once,clock=Clock(clock_type=ClockType.STEADY_TIME))


def within(a,b,limits=LIMITS):
    return all(abs(x-y)<=limit for x,y,limit in zip(a,b,limits,strict=True))


def producer_evidence(reply):
    keys=('valid','reason','producer','origin_servers','standard_servers','monitored_topic','requested_stamp_ns','ros_start_ns','ros_end_ns',
          'monitor_before_ns','monitor_after_ns','synchronized','wall_s')
    value={k:getattr(reply,k) for k in keys}
    value.update({k:list(getattr(reply,k)) for k in ('joint_names','monitor_before','monitor_after','cache_before')})
    return value


def _origin_identity_and_order(value,watermark):
    return (value['producer']=='/move_group' and value['monitored_topic']=='/joint_states'
            and all(type(value[k]) is int and value[k]==1 for k in ('origin_servers','standard_servers'))
            and value['requested_stamp_ns']==watermark and 0<watermark<=value['ros_start_ns']<=value['ros_end_ns']
            and value['ros_end_ns']-watermark<=150000000 and 0<value['monitor_before_ns']<=value['monitor_after_ns']
            and value['joint_names']==NAMES and 0<=value['wall_s']<=MAX_AGE
            and all(len(value[k])==9 and all(map(isfinite,value[k])) for k in ('monitor_before','cache_before','monitor_after')))


def producer_agrees(value,watermark,scene_q,feedback):
    if (value['valid'] is not True or value['reason'] or not _origin_identity_and_order(value,watermark)
            or value['monitor_after_ns']>value['ros_end_ns']):
        raise ValueError('invalid authoritative origin response: '+value['reason'])
    if value['synchronized'] and value['monitor_before_ns']<watermark:raise ValueError('origin accepted monitor older than watermark')
    return value['synchronized'] is True and within(scene_q,value['monitor_after']) and within(value['monitor_after'],feedback)


def _unconfirmed_clock(value,watermark):
    return (value['valid'] is False and value['reason']=='inconsistent producer clock'
            and _origin_identity_and_order(value,watermark) and value['synchronized'] is True
            and value['monitor_before_ns']>=watermark
            and 0<value['monitor_after_ns']-value['ros_end_ns']<=ORIGIN_CLOCK_STEP_NS)


def _confirm_prior_clock(value,minimum_ns):
    if value['valid'] is not True or min(value['ros_start_ns'],value['monitor_before_ns'])<minimum_ns:
        raise ValueError('new authoritative scene read did not confirm the previous joint timestamp')


def _used_clock_confirmation(event):
    return any(r['status']==CLOCK_UNCONFIRMED for r in (event.get('restart') or {}).get('discarded_scene_reads',[]))


def _local_revisions(node):
    journal=node.held_dispatch_inputs
    return {key:getattr(journal,key) for key in ('scene_revision','joint_fault_revision','pose_fault_revision')}


def _installed_controller_frame_binding():
    from hashlib import sha256
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory

    config=Path(get_package_share_directory('panda_manipulation'))/'config/gazebo_controllers.yaml'
    if sha256(config.read_bytes()).hexdigest()!=QUALIFIED_CONTROLLER_FRAME_BINDING['controllers_sha256']:
        return None
    return dict(QUALIFIED_CONTROLLER_FRAME_BINDING)


def _local_clock_sample(node):
    msg=node.latest_joint_state
    if len(msg.name)!=9 or set(msg.name)!=set(NAMES) or len(msg.position)!=9 or len(msg.velocity)!=9:
        raise ValueError('discarded descent clock sample lacks all nine joints')
    indices=[msg.name.index(name) for name in NAMES]
    return dict(names=NAMES,positions=[msg.position[i] for i in indices],velocities=[msg.velocity[i] for i in indices],
                stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                received_monotonic_s=node.latest_joint_state_received_monotonic_s)


def _check_local_clock_discard(event, read, discard):
    from .joint_refusal import check_reading

    refusal, sample, at=discard['witness'],discard['joint'],discard['at']
    received=sample['received_monotonic_s']
    if (event['phase']!='ATTACHED_DESCENT' or not event['step'].startswith('cartesian_place_descent_stage_')
            or event['scene_endpoint']!=ORIGIN or event['commands']!=0 or event.get('moving')
            or event.get('fresh_entry') is not None or read['sequence']!=1):
        raise ValueError('local clock discard is not a stationary descent handoff')
    before=read['before'];check_feedback(before)
    check_reading(refusal,'initial joints are future-dated')
    lead=ORIGIN_CLOCK_STEP_NS
    if 'controller_frame_binding' in discard:
        binding=discard['controller_frame_binding']
        if (binding!=QUALIFIED_CONTROLLER_FRAME_BINDING or type(binding['update_rate_hz']) is not int
                or type(binding['period_ns']) is not int):
            raise ValueError('local clock discard has a different qualified controller frame')
        lead=QUALIFIED_CONTROLLER_FRAME_NS
    if (refusal['age_ns']!=-lead or refusal['stamp_ns']<=before['stamp_ns']
            or refusal['now_ns']<=round(before['ros_now_s']*1e9)
            or not event['started']<=before['observed_monotonic_s']<=read['sent']<received<=at
            or before['received_monotonic_s']>=received or at+SPACING>event['started']+MAX_AGE
            or abs(before['observed_monotonic_s']-before['received_monotonic_s']-before['receipt_age_s'])>1e-8
            or abs(before['ros_now_s']-before['stamp_ns']/1e9-before['header_age_s'])>1e-8
            or sample['names']!=NAMES or sample['stamp_ns']!=refusal['stamp_ns']
            or len(sample['positions'])!=9 or len(sample['velocities'])!=9
            or not all(map(isfinite,sample['positions']+sample['velocities']))
            or any(abs(v)>limit for v,limit in zip(sample['velocities'],[.02]*7+[.002]*2,strict=True))
            or not within(sample['positions'],before['positions'])
            or set(discard['revisions'])!={'scene_revision','joint_fault_revision','pose_fault_revision'}
            or any(type(v) is not int or v<0 for v in discard['revisions'].values())):
        raise ValueError('local clock discard is not one bound step within the original deadline')


def _check_local_clock_replacement(read, feedback, at):
    check_feedback(feedback)
    discarded=read['discarded_clock'];before=read['before'];now=round(feedback['ros_now_s']*1e9)
    expected_age=(now-feedback['stamp_ns'])/1e9
    if (not discarded['at']<feedback['received_monotonic_s']<=feedback['observed_monotonic_s']<=at
            or feedback['stamp_ns']<=discarded['witness']['stamp_ns'] or now<=discarded['witness']['now_ns']
            or expected_age<0 or abs(expected_age-feedback['header_age_s'])>1e-8
            or abs(feedback['observed_monotonic_s']-feedback['received_monotonic_s']-feedback['receipt_age_s'])>1e-8
            or not within(feedback['positions'],before['positions'])
            or not within(feedback['positions'],discarded['joint']['positions'])):
        raise ValueError('new stationary feedback did not supersede the discarded clock sample')


def _scene_anchor(reads, fallback=None):
    return next((row['before'] for row in reads if row['status']!=LOCAL_CLOCK_DISCARDED),fallback)


def observation(scene,admission,owner,phase):
    initial=admission['active_scene']
    if (scene.is_diff or scene.robot_state.is_diff or scene.robot_model_name!=initial['model_name'] or
            scene.robot_state.multi_dof_joint_state.joint_names or scene.world.octomap.octomap.data):
        raise ValueError('scene handoff requires complete admitted fixed-base world')
    objects=static_objects(scene,admission['expected_geometry'])
    if objects!=initial['signature']['objects']:raise ValueError('static workcell differs during handoff')
    for field,attr in [('link_padding','padding'),('link_scale','scale')]:
        actual=sorted([item.link_name,getattr(item,attr)] for item in getattr(scene,field))
        if actual!=initial['signature'][field]:raise ValueError('collision padding or scale differs during handoff')
    scope=scene_snapshot(scene);errs=snapshot_errors(owner,scope)+phase_errors(scope,phase)
    if errs:raise ValueError('scene handoff ownership: '+'; '.join(errs))
    j=scene.robot_state.joint_state;names=list(j.name)
    if set(names)!=set(NAMES) or len(names)!=9 or len(j.position)!=9:raise ValueError('scene lacks nine unique joints')
    positions=[float(j.position[names.index(n)]) for n in NAMES]
    if not all(map(isfinite,positions)):raise ValueError('scene joints nonfinite')
    stamp=j.header.stamp
    if stamp.sec<0 or not 0<=stamp.nanosec<10**9:raise ValueError('invalid scene stamp')
    return dict(model=scene.robot_model_name,static_hash=identity(objects),scope=scope,names=NAMES,positions=positions,
                stamp_ns=stamp.sec*10**9+stamp.nanosec,full=True)


class SceneAgreement:
    def __init__(self,node,event,owner,*,allow_clock_confirmation=False,strict_clock_followup=False):
        self.node=node;self.origin=getattr(node,'use_scene_origin',False)
        self.client=node.scene_origin_client if self.origin else node.precheck_scene_client
        self.event=event;self.owner=owner
        self.reads=event['scene_reads']=[];self.future=None
        event['scene_endpoint']=self.client.srv_name
        event['scene_owner_sequence']=node.payload_contact_session.events[-1]['sequence']
        self.next_at=event['started']
        self.allow_clock_confirmation=allow_clock_confirmation
        self.clock_confirmation_used=_used_clock_confirmation(event)
        self.strict_clock_followup=strict_clock_followup
        self.confirm_ns=None

    def close(self):
        if self.future is not None and not self.future.done():self.client.remove_pending_request(self.future)
        self.future=None

    def try_discard_local_clock(self, witness, at):
        if (not self.origin or not self.strict_clock_followup or self.future is None or len(self.reads)!=1
                or self.reads[0]['status']!='PENDING' or self.clock_confirmation_used):
            return False
        old=self.reads[0]
        try:
            discarded=dict(witness=deepcopy(witness),at=at,joint=_local_clock_sample(self.node),
                           revisions=_local_revisions(self.node))
            # Only a discarded local sample may use the sealed controller frame, never a producer receipt.
            if (isinstance(witness,dict) and witness.get('age_ns')==-QUALIFIED_CONTROLLER_FRAME_NS
                    and getattr(self.node,'fixed_pad_diagnostic',False) is True
                    and getattr(self.node,'enable_held_dispatch',False) is True):
                binding=_installed_controller_frame_binding()
                if binding is not None:discarded['controller_frame_binding']=binding
            _check_local_clock_discard(self.event,old,discarded)
        except (OSError,ValueError,TypeError,KeyError,AttributeError):
            return False
        self.close()
        old.update(status=LOCAL_CLOCK_DISCARDED,checked=at,discarded_clock=discarded)
        self.next_at=at+SPACING
        return True

    def waiting_local_clock(self):
        return bool(self.reads and self.reads[-1]['status']==LOCAL_CLOCK_DISCARDED)

    def validate_local_clock_scope(self):
        if self.reads and self.reads[0]['status']==LOCAL_CLOCK_DISCARDED:
            if _local_revisions(self.node)!=self.reads[0]['discarded_clock']['revisions']:
                raise ValueError('held feedback or scene changed after discarding a descent clock sample')
            return True
        return False

    def poll(self,fb,at):
        from moveit_msgs.srv import GetPlanningScene
        if at-self.event['started']>MAX_AGE:raise ValueError('scene handoff deadline exceeded')
        if self.reads and not within(fb['positions'],self.reads[0]['before']['positions']):
            raise ValueError('joint feedback drifted during scene agreement')
        local_clock=self.validate_local_clock_scope()
        if self.waiting_local_clock():_check_local_clock_replacement(self.reads[0],fb,at)
        if self.future is None:
            if at<self.next_at:return False
            if local_clock and len(self.reads)>=2:raise ValueError('local descent clock replacement read budget exhausted')
            if self.strict_clock_followup and self.clock_confirmation_used and len(self.reads)>=2:
                raise ValueError('ordinary clock confirmation read budget exhausted')
            if len(self.reads)>=MAX_READS:raise ValueError('scene handoff read budget exhausted')
            if self.event['scene_endpoint']!=(ORIGIN if self.origin else '/get_planning_scene') or not self.client.service_is_ready():
                raise ValueError('authoritative get_planning_scene unavailable')
            if self.origin:
                from panda_manipulation_cpp.srv import ReadSceneOrigin
                req=ReadSceneOrigin.Request()
                req.minimum_joint_stamp_ns=_scene_anchor(self.reads,fb)['stamp_ns']
            else:
                req=GetPlanningScene.Request();req.components.components=1023
            self.reads.append(dict(sequence=len(self.reads)+1,components=1023,sent=at,before=deepcopy(fb),status='PENDING'))
            if local_clock:self.reads[-1]['local_clock_revisions']=_local_revisions(self.node)
            self.future=self.client.call_async(req);return False
        row=self.reads[-1]
        if not self.future.done():return False
        if fb['stamp_ns']<row['before']['stamp_ns']:raise ValueError('feedback stamp regressed across scene read')
        if fb['stamp_ns']==row['before']['stamp_ns'] or fb['received_monotonic_s']<row['sent']:return False
        reply=self.future.result();self.future=None
        confirming=self.confirm_ns is not None
        if self.origin:
            value=row['origin']=producer_evidence(reply)
            watermark=_scene_anchor(self.reads)['stamp_ns']
            if not reply.valid:
                if (self.allow_clock_confirmation and not self.clock_confirmation_used
                        and len(self.reads)<MAX_READS and at+SPACING<=self.event['started']+MAX_AGE
                        and (not self.strict_clock_followup or len(self.reads)==1)
                        and _unconfirmed_clock(value,watermark)):
                    # Discard the unconfirmed scene. Only a new producer read can authorize use.
                    row.update(status=CLOCK_UNCONFIRMED,after=deepcopy(fb),checked=at)
                    self.clock_confirmation_used=True
                    self.confirm_ns=value['monitor_after_ns']
                    self.next_at=at+SPACING
                    return False
                raise ValueError('scene producer refused: '+reply.reason)
            if confirming:
                _confirm_prior_clock(value,self.confirm_ns)
                self.confirm_ns=None
        raw=reply.scene
        obs=observation(raw,self.node.start_scene_admission,self.owner,self.event['phase'])
        if obs['stamp_ns'] and not 0<=fb['ros_now_s']-obs['stamp_ns']*1e-9<=MAX_AGE:
            raise ValueError('nonzero scene joint stamp expired or future')
        matched=within(obs['positions'],fb['positions']) and within(obs['positions'],row['before']['positions'])
        if self.origin:
            aligned=producer_agrees(row['origin'],_scene_anchor(self.reads)['stamp_ns'],obs['positions'],fb['positions'])
            matched=matched and aligned
        row.update(status='MATCHED' if matched else 'DISAGREED',observed=obs,after=deepcopy(fb),checked=at)
        if not matched:
            if local_clock:raise ValueError('replacement scene did not match after descent clock discard')
            if confirming and self.strict_clock_followup:
                raise ValueError('fresh clock confirmation did not match the stationary scene')
            if not within(obs['positions'],fb['positions'],(.03,)*7+(.004,)*2):
                raise ValueError('scene handoff disagreement exceeds bounded synchronization window')
            self.next_at=at+SPACING
        return matched


def replay_scene(event,task,*,allow_clock_confirmation=False,strict_clock_followup=False):
    reads=event['scene_reads'];phase=event['phase'];admission=task['start_scene_admission']['active_scene']
    owner,=[s['expected'] for s in task['payload_contact_events'] if s['sequence']==event['scene_owner_sequence'] and s['phase']==phase]
    origin=task.get('use_scene_origin',False)
    if event['scene_endpoint']!=(ORIGIN if origin else '/get_planning_scene') or len(reads)>MAX_READS:
        raise ValueError('wrong scene endpoint or oversized handoff journal')
    used_clock_confirmation=_used_clock_confirmation(event)
    confirm_ns=None
    anchor=_scene_anchor(reads)
    for i,r in enumerate(reads):
        if (r['sequence']!=i+1 or r['components']!=1023 or not 0<=r['sent']-event['started']<=MAX_AGE or
                (i and (reads[i-1]['status'] not in ('DISAGREED',CLOCK_UNCONFIRMED,LOCAL_CLOCK_DISCARDED)
                        or r['sent']<reads[i-1]['checked']+SPACING))):
            raise ValueError('invalid scene handoff read order or timing')
        before=r['before'];check_feedback(before)
        if r['status']==LOCAL_CLOCK_DISCARDED:
            discarded=r['discarded_clock']
            if (i or not origin or not strict_clock_followup or len(reads)>2 or 'origin' in r or 'observed' in r
                    or 'after' in r or r['checked']!=discarded['at']):
                raise ValueError('invalid or reused locally discarded scene read')
            if ('controller_frame_binding' in discarded and
                    (task.get('fixed_pad_diagnostic') is not True or task.get('enable_held_dispatch') is not True)):
                raise ValueError('controller frame reobservation is outside qualified held descent')
            _check_local_clock_discard(event,r,discarded)
            continue
        if i and reads[i-1]['status']==LOCAL_CLOCK_DISCARDED:
            if r['local_clock_revisions']!=reads[i-1]['discarded_clock']['revisions']:
                raise ValueError('replacement scene read used changed held evidence')
            _check_local_clock_replacement(reads[i-1],before,r['sent'])
        if r['status']=='PENDING' and i==len(reads)-1 and event['status']=='REFUSED':continue
        after=r['after'];check_feedback(after)
        if (not r['sent']<=r['checked']<=event['started']+MAX_AGE or after['received_monotonic_s']<r['sent']
                or after['stamp_ns']<=before['stamp_ns'] or not within(after['positions'],reads[0]['before']['positions'])):
            raise ValueError('invalid or stale scene/feedback evidence')
        if r['status']==CLOCK_UNCONFIRMED:
            if (not origin or not allow_clock_confirmation or used_clock_confirmation or 'observed' in r
                    or (strict_clock_followup and (i!=0 or len(reads)>2))
                    or not _unconfirmed_clock(r['origin'],anchor['stamp_ns'])):
                raise ValueError('invalid or repeated unconfirmed producer clock')
            used_clock_confirmation=True
            confirm_ns=r['origin']['monitor_after_ns']
            continue
        if confirm_ns is not None:
            _confirm_prior_clock(r['origin'],confirm_ns)
            confirm_ns=None
        obs=r['observed']
        if (obs['full'] is not True or obs['model']!=admission['model_name'] or obs['static_hash']!=identity(admission['signature']['objects'])
                or snapshot_errors(owner,obs['scope']) or phase_errors(obs['scope'],phase) or obs['names']!=NAMES
                or len(obs['positions'])!=9 or not all(map(isfinite,obs['positions']))
                or type(obs['stamp_ns'])!=int or obs['stamp_ns']<0
                or (obs['stamp_ns'] and not 0<=after['ros_now_s']-obs['stamp_ns']*1e-9<=MAX_AGE)):
            raise ValueError('invalid or stale scene/feedback evidence')
        agree=within(obs['positions'],before['positions']) and within(obs['positions'],after['positions'])
        if origin:
            aligned=producer_agrees(r['origin'],anchor['stamp_ns'],obs['positions'],after['positions'])
            agree=agree and aligned
        if r['status']!=('MATCHED' if agree else 'DISAGREED'):raise ValueError('scene handoff decision differs')
    if event['status']=='ACCEPTED' and (not reads or reads[-1]['status']!='MATCHED' or reads[-1]['after']!=event['accepted']):
        raise ValueError('accepted handoff missing matched scene read')
