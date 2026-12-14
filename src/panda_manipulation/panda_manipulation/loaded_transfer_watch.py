"""Opt-in simulated carry interlock using time-aligned object and hand poses."""
from collections import deque
from copy import deepcopy
from hashlib import sha256
from math import dist, isfinite, radians
from pathlib import Path
import re
from xml.etree import ElementTree as ET

from .attachment_calibration import measured_object_pose, rotation_distance, xyz
from .execution_scene_readback import _pose, snapshot_errors
from .geometry import pose_from_dict, relative_pose

POLICY = 'owned_loaded_transfer_watch_v1'
SPEC = dict(policy=POLICY, maximum_age_s=.15, maximum_gap_s=.25, max_samples=4096,
            maximum_translation_m=.002, maximum_rotation_rad=radians(1.),
            timestamp_scope='simulator Pose receipt time, not source acquisition time',
            physical_stop_verified=False)
RECEIPT_CLOCK = 'receipt'
ACQUISITION_CLOCK = 'acquisition'
ACQUISITION_TOPIC = '/gazebo/target_pose_acquired'
GAZEBO_CHILD = 'target_cube'
ACQUISITION_SPEC = dict(SPEC, timestamp_scope='Gazebo PosePublisher acquisition time and separate ROS receipt time',
                        source_topic=ACQUISITION_TOPIC, child_frame_id=GAZEBO_CHILD)
FAILURE = 'loaded transfer watch: '
ADMISSION_POLICY='bounded_receipt_alignment_v1'
ADMISSION_SPEC=dict(policy=ADMISSION_POLICY,maximum_wait_s=.15,timer_period_s=.005,
                    drift_retry_allowed=False,command_during_wait=False)


def validate_route(*, reverse, calibrated, refresh, clock, fixed_prefix=False):
    from .post_lift_refresh import POLICY as REFRESH
    from .private_loaded_reverse import POLICY as REVERSE
    if calibrated:
        if reverse!='none' or refresh!=REFRESH or clock!=ACQUISITION_CLOCK or fixed_prefix:
            raise ValueError('calibrated transfer watch requires stamped feedback, post-lift refresh and no fixed prefix')
    elif reverse!=REVERSE or refresh!='none':
        raise ValueError('loaded transfer watch requires guarded private execution')


class PoseReceipts:
    def __init__(self):
        self.rows = deque(maxlen=32)
        self.sequence = 0

    def push(self, pose, ros_ns, steady_s):
        if ros_ns == 0 and not self.rows:
            return
        _pose(pose)
        if (pose['frame_id'] != 'world' or type(ros_ns) is not int or ros_ns <= 0
                or not isfinite(steady_s) or self.rows and (
                    ros_ns < self.rows[-1]['ros_ns'] or steady_s <= self.rows[-1]['steady_s'])):
            raise ValueError('invalid world pose receipt or clock regression')
        self.sequence += 1
        self.rows.append(dict(sequence=self.sequence, pose=deepcopy(pose), ros_ns=ros_ns, steady_s=steady_s))

    def after(self, sequence, latest_tf_ns):
        return next((row for row in reversed(self.rows)
                     if row['sequence'] > sequence and row['ros_ns'] <= latest_tf_ns), None)


def gazebo_world_binding(path):
    data=Path(path).read_bytes()
    root=ET.fromstring(data)
    worlds=root.findall('./world')
    if len(worlds)!=1 or len(worlds[0].findall(f'./model[@name="{GAZEBO_CHILD}"]'))!=1:
        raise ValueError('acquisition pose requires one SDF world and one top-level target cube')
    binding=dict(frame_id=worlds[0].get('name'),world_sha256=sha256(data).hexdigest())
    clock_contract(ACQUISITION_CLOCK,binding)
    return binding


def clock_contract(clock, binding=None):
    if clock == RECEIPT_CLOCK:
        return SPEC
    if clock == ACQUISITION_CLOCK:
        if (not isinstance(binding,dict) or set(binding)!={'frame_id','world_sha256'}
                or not isinstance(binding['frame_id'],str) or not re.fullmatch('[A-Za-z][A-Za-z0-9_-]*',binding['frame_id'])
                or not isinstance(binding['world_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',binding['world_sha256'])):
            raise ValueError('acquisition pose clock requires a bound Gazebo world')
        return dict(ACQUISITION_SPEC,source_frame_id=binding['frame_id'],source_world_sha256=binding['world_sha256'])
    raise ValueError('unknown loaded transfer pose clock')


def acquisition_receipt_skew(row, source_frame):
    source, received = row['ros_ns'], row['received_ros_ns']
    if row['source_frame_id']!=source_frame or row['child_frame_id']!=GAZEBO_CHILD:
        raise ValueError(f'Gazebo pose entity {row["source_frame_id"]!r}/{row["child_frame_id"]!r} '
                         f'differs from bound {source_frame!r}/{GAZEBO_CHILD!r}')
    if type(source) is not int or type(received) is not int or min(source,received) <= 0:
        raise ValueError(f'Gazebo acquisition/receipt clock differs: source={source!r}ns, received={received!r}ns')
    return received-source


def check_acquisition_receipt(row, source_frame):
    if abs(acquisition_receipt_skew(row,source_frame))>round(SPEC['maximum_age_s']*1e9):
        raise ValueError('Gazebo acquisition pose transport exceeded the unchanged freshness bound')


def task_clock_binding(task):
    clock=task.get('loaded_transfer_pose_clock',RECEIPT_CLOCK)
    binding=task.get('loaded_transfer_pose_world_binding')
    clock_contract(clock,binding)
    if clock==ACQUISITION_CLOCK and (task.get('start_scene_admission') or {}).get('world_sha256')!=binding['world_sha256']:
        raise ValueError('acquisition pose world differs from the admitted scene')
    transport=task.get('loaded_transfer_pose_transport')
    if transport is not None:
        count=transport['received'];drops=transport['rejected_clock_skew'];last=transport['last_clock_rejection']
        if (clock!=ACQUISITION_CLOCK or type(count) is not int or type(drops) is not int or not 0<=drops<=count
                or bool(drops)!=(last is not None)):
            raise ValueError('acquisition transport rejection count differs')
        if last is not None:
            source,received=last['source_stamp_ns'],last['received_ros_ns']
            if (type(source) is not int or type(received) is not int or min(source,received)<=0
                    or type(last['sequence']) is not int or not drops<=last['sequence']<=count
                    or not isfinite(last['received_monotonic_s']) or last['skew_ns']!=received-source
                    or abs(last['skew_ns'])<=round(SPEC['maximum_age_s']*1e9)):
                raise ValueError('acquisition transport rejection does not replay')
    return clock,binding


class AcquiredPoseReceipts(PoseReceipts):
    def __init__(self,binding):
        super().__init__()
        self.source_frame=clock_contract(ACQUISITION_CLOCK,binding)['source_frame_id']
        self.fault = None
        self.last_seen = None
        self.clock_drops = 0
        self.last_clock_drop = None

    def push_transform(self, message, received_ros_ns, steady_s):
        if self.fault is not None:
            return
        try:
            stamp = message.header.stamp
            if not 0 <= stamp.nanosec < 10**9 or stamp.sec < 0:
                raise ValueError('invalid Gazebo acquisition stamp')
            source_ns = stamp.sec*10**9 + stamp.nanosec
            if received_ros_ns == 0 and self.last_seen is None:
                return  # ROS has not received its first simulation clock tick.
            raw = message.transform
            pose = dict(frame_id='world',position={k:getattr(raw.translation,k) for k in 'xyz'},
                        orientation={k:getattr(raw.rotation,k) for k in 'xyzw'})
            row = dict(ros_ns=source_ns,received_ros_ns=received_ros_ns,
                       source_frame_id=message.header.frame_id,child_frame_id=message.child_frame_id,
                       pose=pose,steady_s=steady_s)
            skew=acquisition_receipt_skew(row,self.source_frame)
            _pose(pose)
            previous=self.last_seen
            if not isfinite(steady_s) or previous is not None and (
                    source_ns<=previous[0] or received_ros_ns<previous[1] or steady_s<=previous[2]):
                raise ValueError('Gazebo acquisition or receipt clock did not advance')
            self.last_seen=source_ns,received_ros_ns,steady_s
            self.sequence += 1
            if abs(skew)>round(SPEC['maximum_age_s']*1e9):
                # Do not keep a usable older sample behind a transport gap.
                self.rows.clear()
                self.clock_drops+=1
                self.last_clock_drop=dict(sequence=self.sequence,source_stamp_ns=source_ns,
                    received_ros_ns=received_ros_ns,received_monotonic_s=steady_s,skew_ns=skew)
                return
            self.rows.append(dict(sequence=self.sequence,**row))
        except (ValueError,TypeError,AttributeError) as error:
            self.fault = str(error)

    def after(self, sequence, latest_tf_ns):
        if self.fault is not None:
            raise ValueError(self.fault)
        return super().after(sequence,latest_tf_ns)

    def transport_readback(self):
        return dict(received=self.sequence,rejected_clock_skew=self.clock_drops,
                    last_clock_rejection=deepcopy(self.last_clock_drop),permanent_fault=self.fault)


def sample_metrics(context, receipt, hand, tf_ns, ros_ns, steady_s, *, contract=SPEC):
    if contract != SPEC:
        binding=dict(frame_id=contract.get('source_frame_id'),world_sha256=contract.get('source_world_sha256'))
        if contract!=clock_contract(ACQUISITION_CLOCK,binding):
            raise ValueError('acquisition watch world or clock contract differs')
        check_acquisition_receipt(receipt,binding['frame_id'])
        if not 0 <= (ros_ns-receipt['received_ros_ns'])*1e-9 <= SPEC['maximum_age_s']:
            raise ValueError('Gazebo acquisition pose ROS receipt is stale or future')
    elif any(key in receipt for key in ('received_ros_ns','source_frame_id','child_frame_id')):
        raise ValueError('receipt-aligned watch cannot consume acquisition evidence')
    if (any(type(v) is not int or v <= 0 for v in (receipt['ros_ns'], tf_ns, ros_ns))
            or tf_ns != receipt['ros_ns'] or hand['frame_id'] != 'world'
            or not 0 <= (ros_ns - tf_ns) * 1e-9 <= SPEC['maximum_age_s']
            or not 0 <= steady_s - receipt['steady_s'] <= SPEC['maximum_age_s']):
        raise ValueError('pose receipt and hand TF are not fresh and aligned')
    base = pose_from_dict(context['world_from_base'])
    base_hand = relative_pose(base, pose_from_dict(hand), 'panda_link0')
    measured = measured_object_pose(context['nominal_object'], context['reference_world'],
                                    receipt['pose'], context['world_from_base'])
    local = relative_pose(base_hand, pose_from_dict(measured), 'panda_hand').as_dict()
    model = context['owned_model']
    translation = dist(xyz(model), xyz(local))
    angle = rotation_distance(model, local)
    return dict(local=local, translation_m=translation, rotation_rad=angle,
                passed=translation <= SPEC['maximum_translation_m'] and angle <= SPEC['maximum_rotation_rad'])


def replay_sample(context, row, contract):
    inputs={key:row[key] for key in ('receipt','hand','tf_ns','ros_ns','steady_s')}
    values=sample_metrics(context,**inputs,contract=contract)
    if 'receipt_time_hand' in row:
        if contract==SPEC:
            raise ValueError('receipt comparison requires acquisition-aligned primary evidence')
        source=inputs['receipt'];other=row['receipt_time_hand']
        alternate={key:source[key] for key in ('sequence','pose','steady_s')}
        alternate['ros_ns']=source['received_ros_ns']
        values['receipt_time_counterfactual']=sample_metrics(context,alternate,other['hand'],other['tf_ns'],
            inputs['ros_ns'],inputs['steady_s'])
    elif 'receipt_time_counterfactual' in row:
        raise ValueError('receipt comparison lacks a transform at the original receipt clock')
    return values


class TransferWatch:
    def __init__(self, context, observe, owner, now, clock=RECEIPT_CLOCK, binding=None):
        self.observe, self.owner, self.now = observe, owner, now
        self.last_sequence = 0
        self.acquisition_aligned = clock == ACQUISITION_CLOCK
        self.record = dict(contract=deepcopy(clock_contract(clock,binding)), context=deepcopy(context), samples=[], trigger=None)
        self.last_good_s = None
        self.sent_s = None

    def mark_acquisition_start(self, ros_ns):
        if self.acquisition_aligned:
            if type(ros_ns) is not int or ros_ns <= 0 or 'acquisition_start_ros_ns' in self.record:
                raise ValueError('missing or repeated watch acquisition floor')
            self.record['acquisition_start_ros_ns'] = ros_ns

    def sample(self, preflight=False):
        if not self.owner():
            raise ValueError('calibrated attachment owner changed')
        if len(self.record['samples']) >= SPEC['max_samples']:
            raise ValueError('pose evidence capacity exhausted')
        source = self.observe(self.last_sequence)
        if source is None:
            return None
        receipt = source['receipt']
        if receipt['sequence'] <= self.last_sequence:
            raise ValueError('reused pose receipt')
        if not preflight and (self.sent_s is None or receipt['steady_s'] < self.sent_s):
            return None
        if (self.acquisition_aligned and not preflight
                and receipt['ros_ns'] < self.record['acquisition_start_ros_ns']):
            return None
        metrics = replay_sample(self.record['context'], source, self.record['contract'])
        row = dict(preflight=preflight, **deepcopy(source), **metrics)
        self.record['samples'].append(row)
        self.last_sequence = receipt['sequence']
        if metrics['passed']:
            self.last_good_s = source['steady_s']
        return row

    def prepare(self):
        row = self.sample(preflight=True)
        if row is None or not row['passed']:
            raise ValueError('fresh in-bounds attachment pose required before dispatch')

    def require_dispatch_freshness(self,sent):
        if self.sent_s is not None or not self.owner() or not 0<=sent-self.last_good_s<=SPEC['maximum_age_s']:
            raise ValueError('loaded transfer watch dispatch observation stale, reused or foreign')

    def tick(self):
        try:
            if not 0 <= self.now() - self.last_good_s <= SPEC['maximum_gap_s']:
                return self.trigger('pose observation gap')
            row = self.sample()
            if row is not None and not row['passed']:
                return self.trigger('drift')
            if not 0 <= self.now() - self.last_good_s <= SPEC['maximum_gap_s']:
                return self.trigger('pose observation gap')
        except (ValueError, TypeError, KeyError, AttributeError, IndexError) as error:
            return self.trigger(str(error))
        return None

    def completion_error(self):
        if len(self.record['samples']) < 2:
            return self.trigger('no in-flight observation')
        return None

    def trigger(self, reason):
        self.record['trigger'] = dict(reason=reason, monotonic_s=self.now())
        return FAILURE + reason


def build_for_node(node):
    from rclpy.time import Time
    from tf2_ros import TransformException

    operation = node.private_loaded_execution
    session = node.payload_contact_session
    anchor = operation.anchor
    proof = operation.audit['pre_transfer_attachment_check']
    if (operation.audit.get('bridge_probe') or {}).get('tail_state')=='READY':
        proof=operation.audit['post_bridge_attachment_check']
    clock = getattr(node,'loaded_transfer_pose_clock',RECEIPT_CLOCK)
    binding = getattr(node,'loaded_transfer_pose_world_binding',None)
    contract = clock_contract(clock,binding)
    if clock==ACQUISITION_CLOCK and (node.start_scene_admission or {}).get('world_sha256')!=binding['world_sha256']:
        raise ValueError('acquisition pose world differs from the admitted scene')
    if not proof['passed']:
        raise ValueError('stationary attachment check did not pass')
    context = observation_context(proof, anchor)

    def owner():
        return (node.private_loaded_execution is operation and node.payload_contact_session is session
                and session.phase == 'ATTACHED_TRANSFER' and not session.busy
                and session.events[-1]['sequence'] == context['source_event_sequence']
                and not snapshot_errors(anchor['source_expected'], session.expected)
                and node.candidate['object_in_hand_pose'] == context['owned_model'])

    def observe(sequence):
        def stamp(msg):
            return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        def hand_pose(msg):
            return dict(frame_id=msg.header.frame_id,
                position={k:float(getattr(msg.transform.translation,k)) for k in 'xyz'},
                orientation={k:float(getattr(msg.transform.rotation,k)) for k in 'xyzw'})
        try:
            latest = node.tf_buffer.lookup_transform('world', 'panda_hand', Time())
            receipt = node.loaded_transfer_pose_receipts.after(sequence, stamp(latest))
            if receipt is None:
                drops=getattr(node.loaded_transfer_pose_receipts,'last_clock_drop',None)
                watch.observation_status=('new pose at or before latest TF unavailable' if drops is None else
                    f'new pose at or before latest TF unavailable; last rejected transport skew={drops["skew_ns"]}ns')
                return None
            transform = node.tf_buffer.lookup_transform('world', 'panda_hand', Time(nanoseconds=receipt['ros_ns']))
        except TransformException as error:
            watch.observation_status='receipt-aligned TF unavailable: '+str(error)
            return None
        now_ros = node.get_clock().now().nanoseconds
        now_steady = node.loaded_transfer_now()
        if (not 0 <= (now_ros - receipt['ros_ns']) * 1e-9 <= SPEC['maximum_age_s']
                or not 0 <= now_steady - receipt['steady_s'] <= SPEC['maximum_age_s']
                or clock==ACQUISITION_CLOCK and not 0 <= (now_ros-receipt['received_ros_ns'])*1e-9 <= SPEC['maximum_age_s']):
            watch.observation_status='receipt-aligned pose is stale or future'
            return None
        watch.observation_status=f'fresh {clock}-aligned sample'
        row=dict(receipt=receipt,hand=hand_pose(transform),tf_ns=stamp(transform),ros_ns=now_ros,steady_s=now_steady)
        if clock==ACQUISITION_CLOCK and receipt['received_ros_ns']<=stamp(latest):
            # This alternate TF is for diagnosis only. Never substitute it for the source clock.
            try:
                received_tf=node.tf_buffer.lookup_transform('world','panda_hand',Time(nanoseconds=receipt['received_ros_ns']))
                if stamp(received_tf)==receipt['received_ros_ns'] and received_tf.header.frame_id=='world':
                    row['receipt_time_hand']=dict(hand=hand_pose(received_tf),tf_ns=stamp(received_tf))
                    replay_sample(context,row,contract)
            except (TransformException,ValueError,TypeError,KeyError,AttributeError):
                row.pop('receipt_time_hand',None)
        return row

    watch = TransferWatch(context, observe, owner, node.loaded_transfer_now, clock=clock, binding=binding)
    watch.observation_status='not attempted'
    return watch


def prepare_for_node(node):
    watch=build_for_node(node)
    watch.prepare()
    return watch


def admit_for_node(node,complete,failed,*,ready_state=None,require_new_receipts=False):
    from rclpy.clock import Clock,ClockType
    from .computation_budget import BudgetExceeded
    began=node.loaded_transfer_now();timer=[None];finished=[False]
    event=dict(contract=deepcopy(ADMISSION_SPEC),started_monotonic_s=began,
        completed_monotonic_s=None,outcome='PENDING',attempts=[],watch=None,reason=None,used=False)
    if ready_state is not None:event['joint_readiness_required']=True
    if require_new_receipts:event['require_new_receipts']=True
    node.loaded_transfer_preflight_events.append(event)

    def stop(outcome,reason=None):
        finished[0]=True
        event.update(outcome=outcome,reason=reason,completed_monotonic_s=node.loaded_transfer_now())
        if timer[0] is not None:
            timer[0].cancel();node.destroy_timer(timer[0]);timer[0]=None

    try:
        if len(node.loaded_transfer_preflight_events)>4:
            raise ValueError('loaded preflight capacity exhausted')
        watch=build_for_node(node);event['watch']=watch.record
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        stop('FAILED',str(error));failed('loaded transfer watch preflight: '+str(error));return

    def attempt():
        if finished[0]:return
        if not node.active:stop('ABANDONED','task ended during preflight');return
        now=node.loaded_transfer_now()
        if not 0<=now-began<=ADMISSION_SPEC['maximum_wait_s']:
            reason='receipt alignment admission timed out: '+watch.observation_status
            stop('FAILED',reason);failed('loaded transfer watch preflight: '+reason);return
        try:
            receipts={}
            pending=(ready_state(began,receipts) if require_new_receipts else
                     ready_state() if ready_state is not None else None)
            if require_new_receipts and pending is None and not (
                    set(receipts)=={'joint','payload'} and all(began<v<=node.loaded_transfer_now() for v in receipts.values())):
                raise ValueError('missing post-preflight receipts')
            row=watch.sample(preflight=True) if pending is None else None
            if pending is not None:watch.observation_status=pending
            attempt_row=dict(monotonic_s=now,status=watch.observation_status,sample_received=row is not None)
            if ready_state is not None:attempt_row['joint_ready']=pending is None
            if require_new_receipts:attempt_row['held_receipts']=receipts
            event['attempts'].append(attempt_row)
            if row is not None:
                if not row['passed']:raise ValueError('fresh attachment sample exceeds original pose limits')
                if node.loaded_transfer_now()-began>ADMISSION_SPEC['maximum_wait_s']:
                    raise ValueError('receipt alignment admission exceeded deadline')
                stop('ACCEPTED')
        except (ValueError,KeyError,TypeError,AttributeError,IndexError,BudgetExceeded) as error:
            stop('FAILED',str(error));failed('loaded transfer watch preflight: '+str(error));return
        if finished[0]:
            complete(watch);return
        if timer[0] is None:
            timer[0]=node.create_timer(ADMISSION_SPEC['timer_period_s'],attempt,clock=Clock(clock_type=ClockType.STEADY_TIME))
    attempt()


def consume_admission(node,watch):
    events=node.loaded_transfer_preflight_events
    if not events:raise ValueError('loaded transfer admission missing')
    event=events[-1]
    if (event['outcome']!='ACCEPTED' or event['used'] or event['watch'] is not watch.record
            or not watch.owner() or watch.sent_s is not None
            or not 0<=node.loaded_transfer_now()-watch.last_good_s<=SPEC['maximum_age_s']):
        raise ValueError('loaded transfer admission is foreign, reused or stale')
    event['used']=True


def observation_context(proof, anchor):
    return dict(nominal_object=proof['nominal_object_pose'],
        reference_world=proof['original_reference']['sample']['pose'], owned_model=proof['owned_model'],
        world_from_base=proof['observation']['fk_sampling']['response_poses'][1],
        source_event_sequence=anchor['source_event_sequence'])


def admission_readback_errors(task,guarded):
    events=task.get('loaded_transfer_preflight_events',[])
    admission=task.get('loaded_transfer_watch_admission_policy')
    if admission is None and not events:return []
    try:
        if task.get('loaded_transfer_watch_policy','none')=='none':
            if events or admission!='none':raise ValueError('unrequested preflight activity')
            return []
        if admission!=ADMISSION_POLICY or len(events)>4:
            raise ValueError('loaded preflight policy/capacity differs')
        used=[]
        for event in events:
            began=event['started_monotonic_s'];ended=event['completed_monotonic_s']
            if (event['contract']!=ADMISSION_SPEC or not isfinite(began) or not isfinite(ended) or ended<began
                    or event['outcome'] not in ('ACCEPTED','FAILED','ABANDONED')):
                raise ValueError('loaded preflight contract/terminal differs')
            attempts=event['attempts']
            if task.get('loaded_transfer_post_start_receipts_required') and event.get('require_new_receipts') is not True:
                raise ValueError('missing required post-preflight receipt guard')
            if 'require_new_receipts' in event:
                if (event['require_new_receipts'] is not True or task.get('select_projection_reference') is not True
                        or event.get('joint_readiness_required') is not True or any(row['joint_ready'] and
                        (set(row['held_receipts'])!={'joint','payload'} or not all(began<v<=ended
                            for v in row['held_receipts'].values())) for row in attempts)):
                    raise ValueError('post-preflight joint/payload receipt evidence differs')
            if 'joint_readiness_required' in event and (
                    event['joint_readiness_required'] is not True
                    or any(type(row['joint_ready']) is not bool or row['sample_received'] and not row['joint_ready']
                           for row in attempts)):
                raise ValueError('loaded preflight sampled a pose without fresh joint readiness')
            if (any(not began<=row['monotonic_s']<=min(ended,began+.15) or type(row['sample_received']) is not bool
                    or not row['status'] for row in attempts)
                    or any(a['monotonic_s']>b['monotonic_s'] for a,b in zip(attempts,attempts[1:]))):
                raise ValueError('loaded preflight attempts/deadline differ')
            record=event['watch']
            if event['outcome']=='ACCEPTED':
                if (ended-began>.15 or event['reason'] is not None or not attempts or not attempts[-1]['sample_received']
                        or record is None or not record['samples'] or not record['samples'][0]['passed']):
                    raise ValueError('loaded preflight accepted without bounded fresh sample')
            elif not event['reason'] or event['used']:
                raise ValueError('failed loaded preflight lost reason or reached dispatch')
            if event['used']:
                used.append(record)
        if used!=[event['loaded_transfer_watch'] for event in guarded]:
            raise ValueError('loaded preflight-to-command ownership differs')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return [FAILURE+'preflight evidence: '+str(error)]


def readback_errors(task):
    try:
        policy = task.get('loaded_transfer_watch_policy','none')
        events = task.get('arm_action_deadline_events', [])
        guarded = [event for event in events if 'loaded_transfer_watch' in event]
        admission_errors=admission_readback_errors(task,guarded)
        if admission_errors:return admission_errors
        if policy == 'none':
            if guarded: raise ValueError('unrequested loaded transfer watch')
            return []
        if policy != POLICY:
            raise ValueError('unknown loaded transfer watch policy')
        calibrated = task.get('enable_calibrated_suffix') is True
        if calibrated:
            validate_route(reverse=task.get('loaded_reverse_branch_policy','none'), calibrated=True,
                           refresh=task.get('post_lift_refresh_policy','none'),
                           clock=task.get('loaded_transfer_pose_clock',RECEIPT_CLOCK),
                           fixed_prefix=task.get('grip_compare_prefix') is not None)
            if task.get('loaded_transfer_watch_admission_policy')!=ADMISSION_POLICY:
                raise ValueError('calibrated transfer watch lacks the bounded admission policy')
        transfers = [row for row in task.get('arm_timing_events', [])
                     if row['phase'] == 'ATTACHED_TRANSFER' and row['controller_commanded']]
        from .loaded_start_alignment import EXECUTION_POLICY,STEP
        from .carry_prefix_join import STEP as JOIN
        from .carry_prefix_execution import ROLES,STEP as FROZEN
        from .calibrated_bridge_probe import STEP as BRIDGE,TAIL
        stages=[row['stage'] for row in guarded if row.get('transport_attempted',True)]
        allowed=([],['ompl_to_pre_place'])
        bridge=calibrated and 'bridge_probe' in (task.get('calibrated_suffix_audit') or {})
        if bridge:
            allowed=([],[BRIDGE])
            if task['calibrated_suffix_audit']['bridge_probe'].get('carry_role','none') in ('reference','slower'):
                allowed+=([BRIDGE,TAIL],)
        if task.get('loaded_start_alignment_policy')==EXECUTION_POLICY:
            allowed+=([STEP],[STEP,'ompl_to_pre_place'])
        if task.get('enable_carry_prefix_join') is True:
            allowed+=([JOIN],)
            if task.get('loaded_start_alignment_policy')==EXECUTION_POLICY:allowed+=([STEP,JOIN],)
        if task.get('carry_prefix_execution_role','none') in ROLES:
            allowed+=tuple(prefix+[FROZEN] for prefix in allowed if 'ompl_to_pre_place' not in prefix)
        if stages not in allowed or [stage for stage in stages if stage!=FROZEN]!=[row['step'] for row in transfers]:
            raise ValueError('loaded transfer watch command coverage differs')
        if not guarded:
            if task['final_state'] == 'SUCCESS':raise ValueError('successful task lacks guarded transfer')
            return []
        expected_last=TAIL if bridge and task['calibrated_suffix_audit']['bridge_probe'].get('placement_admitted') is True else 'ompl_to_pre_place'
        if task['final_state']=='SUCCESS' and (not stages or stages[-1]!=expected_last):
            raise ValueError('successful task lacks guarded transfer')
        clock,binding=task_clock_binding(task)
        if calibrated:
            audit=task['calibrated_suffix_audit']
            if (audit['preview_passed'] is not (not bridge) or task.get('loaded_reverse_execution_audits')
                    or 'common_prefix' in audit or ([e['stage'] for e in guarded] not in allowed if bridge
                        else len(guarded)!=1 or guarded[0]['stage']!='ompl_to_pre_place')):
                raise ValueError('calibrated watch does not bind a single previewed transfer')
        else:
            audit, = task['loaded_reverse_execution_audits']
        for event in guarded:
            if event['stage']==STEP:
                alignment=audit['start_alignment']
                proof,anchor=alignment['pre_attachment'],alignment['initial_anchor']
            elif event['stage']==JOIN:
                join=audit['prefix_start_join']
                proof,anchor=join['pre_attachment'],join['initial_anchor']
            elif bridge and event['stage']==TAIL:
                proof,anchor=audit['post_bridge_attachment_check'],audit['bridge_probe']['endpoint']
            else:
                proof,anchor=audit['pre_transfer_attachment_check'],audit['anchor']
            errors=watch_event_errors(event,proof,anchor,clock=clock,binding=binding)
            if errors:return errors
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
        return [FAILURE+str(error)]


def watch_event_errors(event,proof,anchor,*,clock=RECEIPT_CLOCK,binding=None):
    try:
        watch = event['loaded_transfer_watch'];context = watch['context']
        contract=clock_contract(clock,binding)
        floor=watch.get('acquisition_start_ros_ns')
        attempted=event.get('transport_attempted',True)
        if (watch['contract'] != contract or proof['passed'] is not True
                or type(attempted) is not bool
                or clock==ACQUISITION_CLOCK and (attempted or floor is not None) and (type(floor) is not int or floor<=0)
                or clock==RECEIPT_CLOCK and floor is not None
                or context != observation_context(proof, anchor)):
            raise ValueError('loaded transfer watch owner/contract differs')
        rows = watch['samples'];previous = None
        if not 1 <= len(rows) <= SPEC['max_samples']:
            raise ValueError('loaded transfer watch sample coverage invalid')
        for i, row in enumerate(rows):
            if (row['preflight'] is not (i==0) or type(row['receipt']['sequence']) is not int
                    or row['receipt']['sequence'] <= 0
                    or i>0 and row['receipt']['steady_s']<event['sent_monotonic_s']
                    or i>0 and floor is not None and row['receipt']['ros_ns']<floor
                    or previous is not None and (
                        row['receipt']['sequence'] <= previous['receipt']['sequence']
                        or floor is not None and (row['receipt']['ros_ns']<=previous['receipt']['ros_ns']
                            or row['receipt']['received_ros_ns']<previous['receipt']['received_ros_ns'])
                        or not 0 <= row['steady_s']-previous['steady_s'] <= SPEC['maximum_gap_s'])):
                raise ValueError('loaded transfer watch sample order/gap differs')
            values = replay_sample(context,row,contract)
            if any(values[key] != row[key] for key in values):
                raise ValueError('loaded transfer watch metrics differ')
            if not row['passed'] and (i==0 or i!=len(rows)-1 or (watch['trigger'] or {}).get('reason')!='drift'):
                raise ValueError('loaded transfer watch continued after drift')
            previous=row
        if not attempted:
            if (len(rows)!=1 or not rows[0]['passed'] or watch['trigger'] is not None or event['outcome']!='FAILED'
                    or event['accepted_monotonic_s'] is not None or event['goal_uuid'] or event['cancellation'] is not None
                    or event['stop_unconfirmed'] is not False):
                raise ValueError('pre-send refusal contains controller activity')
            return []
        if not 0 <= event['sent_monotonic_s']-rows[0]['steady_s'] <= SPEC['maximum_age_s']:
            raise ValueError('loaded transfer dispatch preflight stale')
        trigger = watch['trigger']
        if trigger is not None:
            cancel_time = event['cancel_requested_monotonic_s']
            if (event['outcome']!='FAILED' or event['original_reason']!=FAILURE+trigger['reason']
                    or trigger['monotonic_s']<rows[-1]['steady_s']
                    or trigger['reason']=='drift' and rows[-1]['passed']
                    or trigger['reason']!='no in-flight observation' and (
                        cancel_time is None or cancel_time<trigger['monotonic_s'] or event['cancellation'] is None)):
                raise ValueError('loaded transfer watch trigger/owned cancellation differs')
        if event['outcome']=='SUCCESS' and (trigger is not None or len(rows)<2
                or not 0 <= event['terminal_monotonic_s']-rows[-1]['steady_s'] <= SPEC['maximum_gap_s']):
            raise ValueError('successful loaded transfer lacks fresh monitoring')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
        return [FAILURE+str(error)]
