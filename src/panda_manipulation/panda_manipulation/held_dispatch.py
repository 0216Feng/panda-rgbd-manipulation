"""A single-use send gate for already checked, simulated loaded trajectories."""
from collections import deque
import json
from threading import RLock
from time import monotonic_ns, time_ns

from .finger_contact_geometry import STOCK, collision_names
from .hand_effort_observation import delivery_record
from .held_state_window import ContactContinuityError, DEADLINE_NS, MAX_GAP_NS, coherent_snapshot, identity
from .outside_scene_handoff import within
from .postplan_hold import TARGET
from .shared_arm_timing import trajectory_digest
from .velocity_limited_descent import measured_state, verify_start

POLICY = 'checked_online_held_dispatch_v1'
TAIL_TOPIC = '/held_contact_tail'
TAIL_SCHEMA = 'held_contact_tail_batch_v1'
TAIL_BATCH_JUMP = 'contact tail batch counter jumped'
PHASES = {'cartesian_pre_place_transfer_stage_': 'ATTACHED_TRANSFER',
          'cartesian_place_descent_stage_': 'ATTACHED_DESCENT'}


def loaded_phase(step):
    return next((p for prefix, p in PHASES.items() if step.startswith(prefix)), None)


def stamp_ns(stamp):
    return stamp.sec*10**9 + stamp.nanosec if stamp.sec >= 0 and 0 <= stamp.nanosec < 10**9 else 0


def tail_issuer(node):
    endpoints=node.get_publishers_info_by_topic(TAIL_TOPIC)
    if len(endpoints)!=1:
        raise ValueError('contact tail does not have one independent publisher')
    ep=endpoints[0]
    if (ep.node_name,ep.node_namespace,ep.topic_type)!=('held_contact_tail_witness','/','std_msgs/msg/String'):
        raise ValueError('contact tail is not from the declared independent reader')
    return bytes(ep.endpoint_gid).hex()


def without_stamps(value):
    if isinstance(value, dict):
        return {k: without_stamps(v) for k,v in value.items() if k != 'stamp'}
    if isinstance(value, list):
        return [without_stamps(v) for v in value]
    return value


def _tail_batch_witness(marker):
    batch,emitted,delivered,wall,first,last,count,info=marker
    return dict(batch=batch,emitted_ns=emitted,delivered_ns=delivered,rows=count,
                first_native=first,last_native=last,rmw=delivery_record(info,delivered/1e9,wall))


def validate_tail_batch_fault(fault):
    witness=fault.get('batch_witness')
    if witness is None:
        return
    if fault['reason']!=TAIL_BATCH_JUMP or set(witness)!={'previous','current'}:
        raise ValueError('unexpected contact tail batch witness')
    a,b=witness['previous'],witness['current']
    for value in (a,b):
        emitted,delivered=value['emitted_ns'],value['delivered_ns']
        first,last=value['first_native'],value['last_native']
        rmw=value['rmw'];wall=rmw['callback_wall_ns']
        counters=(value['batch'],value['rows'],emitted,delivered,wall,*first,*last)
        if (any(type(v) is not int or v<=0 for v in counters) or len(first)!=2 or len(last)!=2
                or not first[1]<=last[1]<=emitted<=delivered or not 1<=value['rows']<=128
                or rmw!=delivery_record(rmw,delivered/1e9,wall)):
            raise ValueError('invalid contact tail batch witness')
    if (b['batch']==a['batch']+1 or a['delivered_ns']>b['delivered_ns']
            or b['delivered_ns']!=fault['delivered_ns'] or b['emitted_ns']!=fault['native_cut_ns']):
        raise ValueError('contact tail batch witness differs from the refusal')


class LiveInputs:
    """The local, observed tail; the independent reader certifies the earlier window."""
    def __init__(self, now=monotonic_ns, *, contact_profile=STOCK, read_tail_clock=False):
        self.now = now
        self.contact_profile = contact_profile
        self.touch = {frozenset((TARGET,finger)) for finger in collision_names(contact_profile)}
        self.contacts = deque(maxlen=256)
        self.scene_revision = 0
        self.scene_components = {}
        self.scene_changes = deque(maxlen=16)
        self.pose_stamp_ns = 0
        self.pose_fault_revision = 0
        self.joints = deque(maxlen=128)
        self.joint_fault_revision = 0
        self.tail_marker = None
        self.tail_fault_revision = 0
        self.tail_fault_records = deque(maxlen=128)
        self.tail_lock = RLock()
        self.tail_receiver_error = None
        self.tail_source = None
        self.tail_snapshot_receipt = None
        self.read_tail_clock = read_tail_clock
        self.tail_clock = None
        self.tail_clock_invalid = False

    def refresh_tail(self, *, confirm_clock=False):
        if self.tail_receiver_error is not None:
            raise ValueError(self.tail_receiver_error)
        if self.tail_source is not None:
            return self.tail_source.refresh(confirm_clock=confirm_clock)

    def contact(self, message, info):
        seq = info.get('publication_sequence_number')
        src = info.get('source_timestamp')
        pairs = {frozenset((row.collision1.name, row.collision2.name)) for row in message.contacts}
        self.contacts.append(dict(sequence=seq, source_time_ns=src, stamp_ns=stamp_ns(message.header.stamp),
                                  wall_ns=self.now(), bilateral=pairs == self.touch and len(message.contacts) <= 32))

    def contact_batch(self,message,info):
        delivered=self.now()
        callback_wall=time_ns()
        with self.tail_lock:
            self._record_batch(message,info,delivered,callback_wall)

    def _record_batch(self,message,info,delivered,callback_wall):
        def fault(reason,native_cut_ns=None,**evidence):
            self.tail_fault_revision+=1
            self.tail_fault_records.append(dict(revision=self.tail_fault_revision,reason=reason,
                native_cut_ns=native_cut_ns,delivered_ns=delivered,**evidence))
        try:
            if len(message.data)>65536:raise ValueError('oversized contact tail batch')
            wire=json.loads(message.data)
            token,rows=wire['batch'],wire['rows']
            if (wire['schema']!=TAIL_SCHEMA or type(token) is not int or token<=0
                    or wire.get('finger_contact_profile',STOCK)!=self.contact_profile
                    or type(wire['overflow']) is not bool or not isinstance(rows,list) or not 1<=len(rows)<=128
                    or type(wire['emitted_ns']) is not int or not 0<wire['emitted_ns']<=delivered):
                raise ValueError('malformed contact tail batch')
            emitted=wire['emitted_ns']
            for row in rows:
                identity(row)
                if (row['valid_stamp'] is not True or type(row['bilateral']) is not bool
                        or any(type(row[k]) is not int or row[k]<=0 for k in ('source_time_ns','stamp_ns','wall_ns'))
                        or row['wall_ns']>emitted):
                    raise ValueError('invalid contact tail sample')
                row.update(delivered_ns=delivered,batch=token)
            if self.read_tail_clock:
                self._record_tail_clock(wire,token,emitted)
            previous=self.tail_marker
            first,last=rows[0],rows[-1]
            marker=(token,emitted,delivered,callback_wall,[first['sequence'],first['wall_ns']],
                    [last['sequence'],last['wall_ns']],len(rows),info)
            self.tail_marker=marker
            if previous is not None and token!=previous[0]+1:
                fault(TAIL_BATCH_JUMP,emitted,batch_witness=dict(
                    previous=_tail_batch_witness(previous),current=_tail_batch_witness(marker)))
            if wire['overflow']:
                fault('contact tail native overflow',emitted)
                return
            old=[row['wall_ns'] for row in rows if delivered-row['wall_ns']>MAX_GAP_NS]
            if old:fault('contact tail sample arrived too late',max(old))
            self.contacts.extend(row for row in rows if delivered-row['wall_ns']<=MAX_GAP_NS)
        except (ValueError,KeyError,TypeError,AttributeError) as error:
            fault(str(error))

    def _record_tail_clock(self,wire,batch,emitted):
        from .held_tail_receiver import decode_clock_sample
        sample,invalid=wire['clock'],wire['clock_invalid']
        if (type(invalid) is not bool or invalid and sample is not None
                or self.tail_clock_invalid and not invalid):
            raise ValueError('native clock witness became invalid or lost its fault latch')
        prior=self.tail_clock
        if sample is not None:
            sample=decode_clock_sample(sample,emitted)
            if prior and (sample['stamp_ns']<prior['stamp_ns'] or sample['received_ns']<prior['received_ns']
                          or sample['publisher']!=prior['publisher']):
                raise ValueError('native clock witness regressed or changed publisher')
        elif prior is not None and not invalid:
            raise ValueError('native clock witness disappeared')
        self.tail_clock=dict(sample,batch=batch) if sample is not None else None
        self.tail_clock_invalid=invalid

    def tail_faults_since(self, revision):
        return self.tail_fault_snapshot(revision)[1]

    def tail_fault_snapshot(self, revision):
        with self.tail_lock:
            if self.tail_receiver_error is not None:
                raise ValueError('independent contact tail receiver failed: '+self.tail_receiver_error)
            values=[f for f in self.tail_fault_records if f['revision']>revision]
            current=self.tail_fault_revision
            if len(values)!=current-revision:
                raise ValueError('independent contact tail fault history overrun')
            return current,values

    def pose(self, message):
        stamp = stamp_ns(message.header.stamp)
        if stamp <= self.pose_stamp_ns or message.header.frame_id != 'panda_table' or message.child_frame_id != 'target_cube':
            self.pose_fault_revision += 1
        else:
            self.pose_stamp_ns = stamp

    def joint(self, message, received_ns):
        from .start_scene_admission import NAMES

        stamp = stamp_ns(message.header.stamp)
        if (len(message.name)!=9 or len(message.position)!=9 or len(message.velocity)!=9
                or set(message.name)!=set(NAMES) or not stamp):
            self.joint_fault_revision += 1
            return
        if self.joints and stamp<=self.joints[-1]['stamp_ns']:
            self.joint_fault_revision += 1
            return
        ix = {name:i for i,name in enumerate(message.name)}
        self.joints.append(dict(stamp_ns=stamp,received_ns=received_ns,
            positions=[message.position[ix[n]] for n in NAMES],velocities=[message.velocity[ix[n]] for n in NAMES]))

    def scene(self, message):
        from rosidl_runtime_py.convert import message_to_ordereddict

        matrix = message.allowed_collision_matrix
        full = not message.is_diff
        components = self.scene_components
        changed = []

        def convert(value):
            return without_stamps(message_to_ordereddict(value))

        def record(key, value):
            if key not in components or value != components[key]:
                changed.append(key)
                components[key] = value

        def objects(key, values, body):
            if not values and not full:
                return
            old = components.get(key, {})
            updated = {} if full else dict(old)
            for value in values:
                obj = body(value)
                if obj.operation == obj.ADD and obj.id:
                    updated[obj.id] = convert(value)
                else:
                    # Remove, move and append are changes, not duplicate snapshot fields.
                    changed.append(key+':operation')
                    if obj.operation == obj.REMOVE:
                        updated.pop(obj.id, None)
            record(key, updated)

        objects('world', message.world.collision_objects, lambda value: value)
        objects('attached', message.robot_state.attached_collision_objects, lambda value: value.object)
        if full or matrix.entry_names or matrix.default_entry_names:
            record('acm', convert(matrix))
        if full or message.world.octomap.octomap.data:
            record('octomap', convert(message.world.octomap))
        if full or message.fixed_frame_transforms:
            record('fixed_frames', sorted((convert(t) for t in message.fixed_frame_transforms),key=lambda t:t['child_frame_id']))
        for key in ('link_padding','link_scale'):
            rows = getattr(message,key)
            if full or rows:
                record(key, sorted((convert(row) for row in rows),key=lambda row:row['link_name']))
        if message.robot_model_name:
            record('model', message.robot_model_name)
        if changed:
            self.scene_revision += 1
            self.scene_changes.append(dict(revision=self.scene_revision, fields=sorted(set(changed)), at_ns=self.now()))

    def scene_delta(self, since):
        return [change for change in self.scene_changes if change['revision'] > since]

    def tail(self, anchor, read_ns, now_ns):
        keys = ('sequence', 'source_time_ns', 'stamp_ns')
        if any(type(anchor.get(k)) is not int or anchor[k] <= 0 for k in keys):
            raise ValueError('unbound C++ contact anchor')
        with self.tail_lock:
            rows = list(self.contacts)
        matches = [i for i, row in enumerate(rows) if all(row[k] == anchor[k] for k in keys)]
        if not matches:
            if any(type(r['sequence']) is int and r['sequence'] >= anchor['sequence'] for r in rows):
                raise ValueError('local contact stream passed native anchor without matching it')
            return None
        if len(matches) != 1:
            raise ValueError('ambiguous local contact anchor')
        tail = rows[matches[0]:]
        validate_tail(tail, anchor, read_ns, now_ns)
        return tail

    def tail_status(self, anchor):
        with self.tail_lock:
            rows = list(self.contacts)
        return dict(retained=len(rows), anchor_sequence=anchor['sequence'],
                    first=rows[0] if rows else None, last=rows[-1] if rows else None,
                    missing_metadata=sum(row['sequence'] is None or row['source_time_ns'] is None for row in rows))


def validate_tail(tail, anchor, read_ns, now_ns):
    keys = ('sequence', 'source_time_ns', 'stamp_ns')
    if not 1 <= len(tail) <= 256 or any(tail[0][k] != anchor[k] for k in keys):
        raise ValueError('local contact tail does not bind native scan')
    for i, row in enumerate(tail):
        if (row['bilateral'] is not True or any(type(row[k]) is not int or row[k] <= 0 for k in keys)
                or type(row['wall_ns']) is not int or row['wall_ns'] > now_ns):
            raise ValueError('non-bilateral or invalid contact at actual send boundary')
        if 'delivered_ns' in tail[0]:
            if (identity(row)!=anchor['publisher'] or row['valid_stamp'] is not True
                    or type(row['batch']) is not int or row['batch']<=0 or type(row['delivered_ns']) is not int
                    or not 0<=row['delivered_ns']-row['wall_ns']<=MAX_GAP_NS or row['delivered_ns']>now_ns):
                raise ValueError('contact tail does not authenticate native contact receipts')
        if i:
            previous = tail[i-1]
            if (row['sequence'] != previous['sequence']+1 or not 0 < row['stamp_ns']-previous['stamp_ns'] <= 20_000_000
                    or not 0 < row['wall_ns']-previous['wall_ns'] <= MAX_GAP_NS):
                raise ValueError('contact stream discontinuity at actual send boundary')
            if 'delivered_ns' in tail[0] and (not 0<=row['batch']-previous['batch']<=1
                    or not 0<=row['delivered_ns']-previous['delivered_ns']<=MAX_GAP_NS):
                raise ValueError('contact tail batch delivery discontinuity')
    if not 0 <= now_ns-tail[-1]['wall_ns'] <= MAX_GAP_NS or not 0 <= now_ns-read_ns <= MAX_GAP_NS:
        raise ValueError('contact tail or authoritative read is stale at actual send')
    if 'delivered_ns' in tail[0] and not 0<=now_ns-tail[-1]['delivered_ns']<=MAX_GAP_NS:
        raise ValueError('local delivery of contact tail is stale at actual send')


CONTACT_CLOCK_REFUSAL = 'latest send-side contact is stale or future in simulation'


def contact_clock_witness(ros_ns, contact_stamp_ns):
    age = ros_ns-contact_stamp_ns
    return dict(ros_ns=ros_ns,contact_stamp_ns=contact_stamp_ns,age_ns=age,
                decision='FUTURE' if age<0 else 'STALE' if age>DEADLINE_NS else 'CONFIRMED')


def select_contact_clock(task_ns, contact, receipt, issuer, at):
    from .held_tail_receiver import clock_confirmation
    stamp_ns=contact['stamp_ns']
    task=contact_clock_witness(task_ns,stamp_ns)
    confirmed=clock_confirmation(receipt,issuer,task_ns,stamp_ns,contact.get('batch'),at)
    return task,task if confirmed is None else contact_clock_witness(confirmed,stamp_ns)


def replay_tail_snapshot(row, sent, at):
    from .held_tail_receiver import validate_receipt
    first,last=row['tail_window_snapshot'],sent['tail_snapshot']
    validate_receipt(first);validate_receipt(last)
    if (first['pid']!=last['pid'] or first['request']>=last['request']
            or first['captured_ns']!=row['began_ns'] or first['revision']!=row['tail_fault_revision']
            or last['revision']!=sent['tail_fault_revision']
            or not row['ended_ns']<=last['captured_ns']<=last['observed_ns']<=at):
        raise ValueError('action is not bound to a current owned tail snapshot')


def replay_contact_clock(row, sent):
    hit=sent['contact_clock']
    tail=sent['contact_tail']
    at=sent['attempt_ns']
    replay_tail_snapshot(row,sent,at)
    validate_tail(tail,row['anchor'],row['raw']['read_ns'],at)
    if 'clock_issuer' in row:
        from .held_tail_receiver import validate_clock_id
        issuer=validate_clock_id(row['clock_issuer'])
        if (issuer!=sent['clock_issuer'] or row['tail_window_snapshot']['clock_invalid'] is not False
                or sent['tail_snapshot']['clock_invalid'] is not False):
            raise ValueError('send-side confirmation differs from the held clock publisher')
        task,expected=select_contact_clock(sent['task_contact_clock']['ros_ns'],tail[-1],
                                           sent['tail_snapshot'],issuer,at)
        if (type(task['ros_ns']) is not int or sent['task_contact_clock']!=task or hit!=expected
                or not faults_precede_window(sent['tail_faults'],row['began_ns'],
                                             row['tail_fault_revision'],sent['tail_fault_revision'])):
            raise ValueError('send-side owned clock confirmation does not reproduce')
    if (type(hit['ros_ns']) is not int or hit!=contact_clock_witness(hit['ros_ns'],tail[-1]['stamp_ns'])
            or at>row['began_ns']+DEADLINE_NS
            or (sent['status']=='AUTHORIZED')!=(hit['decision']=='CONFIRMED')
            or (sent['status']=='REFUSED' and sent['reason']!=CONTACT_CLOCK_REFUSAL)):
        raise ValueError('send-side contact clock witness does not reproduce')


def faults_precede_window(faults,began,start_revision,end_revision):
    return (type(end_revision) is int and end_revision>=start_revision
            and [f['revision'] for f in faults]==list(range(start_revision+1,end_revision+1))
            and all(type(f['native_cut_ns']) is int and 0<f['native_cut_ns']<began<=f['delivered_ns'] for f in faults))


class Permit:
    """Consume synchronously inside the action client's transport callback."""
    def __init__(self, node, event, trajectory, owner_still, now=monotonic_ns):
        self.node, self.event, self.trajectory, self.now = node, event, trajectory, now
        self.owner_still = owner_still
        self.used = False

    def consume(self, goal):
        from .late_held_diagnostic import publishers
        from . import held_clock_reacquisition as reacquire

        if self.used:
            raise ValueError('held approval is single use')
        self.used = True
        row = self.event['late_held_dispatch']
        journal = self.node.held_dispatch_inputs
        outcome = row['send'] = dict(status='REFUSED', consumed=True)
        try:
            if row['status'] != 'READY' or not self.owner_still():
                raise ValueError('held approval no longer owns the task or scene phase')
            if journal.scene_revision != row['scene_revision']:
                outcome['scene_delta'] = journal.scene_delta(row['scene_revision'])
                raise ValueError('observed planning geometry changed after scene read')
            if publishers(self.node) != row['publishers']:
                raise ValueError('held publisher identity changed before send')
            if reacquire.FIELD in row:
                outcome['clock_recovery_sources'] = reacquire.source_ids(self.node)
                if outcome['clock_recovery_sources'] != row[reacquire.FIELD]['source_ids']:
                    raise ValueError('held clock reacquisition input publisher changed before send')
            if 'tail_issuer' in row:
                if tail_issuer(self.node)!=row['tail_issuer']:
                    raise ValueError('independent tail delivery changed before send')
            if 'clock_issuer' in row:
                from .held_tail_receiver import clock_id
                outcome['clock_issuer']=clock_id(self.node)
                if outcome['clock_issuer']!=row['clock_issuer']:
                    raise ValueError('simulation clock publisher changed during hold')
            if goal.trajectory is not self.trajectory or trajectory_digest(goal.trajectory) != row['trajectory_sha256']:
                raise ValueError('actual goal differs from the checked held trajectory')
            _, fb = measured_state(self.node)
            verify_start(fb, row['path_start'])
            if fb['stamp_ns'] < row['latest']['stamp_ns'] or not within(fb['positions'], row['latest']['positions']):
                raise ValueError('joint feedback regressed or drifted after hold approval')
            if (journal.pose_fault_revision != row['pose_fault_revision']
                    or not 0 < journal.pose_stamp_ns <= row['pose_seen_through_ns']):
                raise ValueError('new or invalid acquired pose arrived after hold approval')
            if 'joint_fault_revision' in row and journal.joint_fault_revision != row['joint_fault_revision']:
                raise ValueError('joint history changed identity or time order after hold approval')
            if 'tail_issuer' in row:
                receipt=journal.refresh_tail(confirm_clock=True) if 'clock_issuer' in row else journal.refresh_tail()
                if receipt is not None:outcome['tail_snapshot']=receipt
                if 'clock_issuer' in row and receipt['clock_invalid']:
                    raise ValueError('owned simulation clock regressed or changed publisher')
                revision,faults=journal.tail_fault_snapshot(row['tail_fault_revision'])
                outcome.update(tail_faults=faults,tail_fault_revision=revision)
                if not faults_precede_window(faults,row['began_ns'],row['tail_fault_revision'],revision):
                    raise ValueError('independent tail delivery changed before send')
            at = self.now()
            outcome['attempt_ns'] = at
            outcome['authoritative_age_ns'] = at-row['raw']['read_ns']
            if not row['ended_ns'] <= at <= row['began_ns']+DEADLINE_NS:
                raise ValueError('held evidence expired before send')
            tail = journal.tail(row['anchor'], row['raw']['read_ns'], at)
            if tail is None:
                raise ValueError('local contact stream has not reached native anchor')
            ros_ns=self.node.get_clock().now().nanoseconds
            stamp=tail[-1]['stamp_ns']
            if 'clock_issuer' in row:
                task,clock=select_contact_clock(ros_ns,tail[-1],outcome['tail_snapshot'],row['clock_issuer'],at)
                outcome['task_contact_clock']=task
            else:
                clock=contact_clock_witness(ros_ns,stamp)
            if 'tail_snapshot' in outcome:
                outcome.update(contact_clock=clock,contact_tail=tail)
            if clock['decision']!='CONFIRMED':
                raise ValueError(CONTACT_CLOCK_REFUSAL)
            outcome.update(status='AUTHORIZED', at_ns=at, feedback=fb, contact_tail=tail,
                           scene_revision=journal.scene_revision, pose_stamp_ns=journal.pose_stamp_ns,
                           pose_fault_revision=journal.pose_fault_revision,
                           trajectory_sha256=row['trajectory_sha256'])
            if 'joint_fault_revision' in row:outcome['joint_fault_revision']=journal.joint_fault_revision
            if 'tail_issuer' in row:
                outcome['tail_issuer']=row['tail_issuer']
        except (ValueError, TypeError, KeyError, RuntimeError, AttributeError, IndexError) as err:
            outcome['reason'] = str(err)
            raise


def readback_errors(task):
    """Require each transported loaded stage to have exactly one matching consumed seal."""
    if not task.get('enable_held_dispatch',False):
        return []
    from .finger_contact_geometry import task_contact_profile
    from . import held_clock_reacquisition as reacquire
    from .late_held_diagnostic import (
        DRIFT, replay_evidence, replay_held_entry, replay_inline_scene_request, replay_midwindow_clock,
        replay_phase_monitor_alignment,
    )
    try:
        receiver_policy=task.get('held_tail_receiver_policy')
        process_tail=aligned_clock=False
        if 'held_tail_receiver_policy' in task:
            from .held_tail_receiver import POLICY as RECEIVER_POLICY, PROCESS_POLICY, THREAD_POLICY
            from .late_held_diagnostic import held_entry_enabled
            aligned_clock=receiver_policy==RECEIVER_POLICY
            process_tail=receiver_policy in (RECEIVER_POLICY,PROCESS_POLICY)
            if (receiver_policy not in (RECEIVER_POLICY,PROCESS_POLICY,THREAD_POLICY) or not held_entry_enabled(task)
                    or 'held_executor_timing' in task or 'hand_executor_timing' in task):
                raise ValueError('unexpected independent tail receiver scope')
        contact_profile = task_contact_profile(task)
        timing = [r for r in task['arm_timing_events'] if loaded_phase(r['step']) is not None]
        arm = [r for r in task['arm_action_deadline_events'] if loaded_phase(r['stage']) is not None]
        transports = {r['stage']:r for r in arm if r['transport_attempted']}
        if len(transports) != sum(r['transport_attempted'] for r in arm):
            raise ValueError('duplicate loaded transport stage')
        seen = []
        for event in timing:
            step = event['step']
            if event['controller_commanded'] is not (step in transports):
                raise ValueError('loaded schedule and action transport disagree: '+step)
            row = event.get('late_held_dispatch')
            if row:
                replay_held_entry(row, task)
                replay_phase_monitor_alignment(row, task)
                replay_inline_scene_request(row, task)
                replay_midwindow_clock(row, task)
                if reacquire.FIELD in row:
                    from .late_held_diagnostic import HELD_ENTRY_POLICY, held_entry_enabled
                    if row.get('held_entry_policy') != HELD_ENTRY_POLICY or not held_entry_enabled(task):
                        raise ValueError('unexpected held clock reacquisition profile')
                    protected_transfer = False
                    if row[reacquire.FIELD]['policy'] == reacquire.TRANSFER_POLICY:
                        from .outside_handoff import transfer_clock_entry_allowed
                        from .qualified_python_success import FIELD as QUALIFIED
                        protected_transfer = (task.get('require_scene_handoff') is True
                            and task.get('settled_transfer_handoff') is True
                            and transfer_clock_entry_allowed((task.get(QUALIFIED) or {}).get('policy'),
                                task.get('use_scene_origin'),task.get('enable_held_dispatch'),row['phase'],
                                row['step'],task['arm_timing_events']))
                    reacquire.replay_reacquisition(row,task.get('fixed_pad_scene'),
                                                   protected_transfer=protected_transfer)
            if row and 'evidence' in row and row['evidence'].get('contact_profile',STOCK)!=contact_profile:
                raise ValueError('held observation surface differs from the declared diagnostic model')
            sent = row.get('send', {}) if row else {}
            if row:
                for f in (*row.get('tail_faults',[]),*sent.get('tail_faults',[])):
                    validate_tail_batch_fault(f)
                if 'contact_clock' in sent:
                    if not process_tail or ('clock_issuer' in row)!=aligned_clock:
                        raise ValueError('contact clock witness has no owned tail receiver')
                    replay_contact_clock(row,sent)
            prepared = event.get('held_dispatch_prepared_ns')
            if row and prepared is not None and not 0<prepared<=row['began_ns']:
                raise ValueError('trajectory was prepared after hold capture started')
            if step not in transports:
                if sent.get('status') == 'AUTHORIZED':
                    raise ValueError('authorization cannot outlive action transport: '+step)
                if row and row['status'] == 'READY':
                    replay_evidence(row,task)
                    if sent and (sent['status']!='REFUSED' or sent['consumed'] is not True):
                        raise ValueError('sealed but unsent command has an invalid terminal guard state')
                if row and row['status'] == 'REFUSED' and row['reason'] == DRIFT:
                    replay_evidence(row, task)
                if row and 'contact_refusal' in row:
                    try:
                        coherent_snapshot(row['raw'],**row['evidence'])
                    except ContactContinuityError as err:
                        if err.witness != row['contact_refusal'] or str(err)!=row['reason']:
                            raise ValueError('contact refusal evidence does not reproduce') from err
                    else:
                        raise ValueError('reported contact refusal has continuous samples')
                continue
            if (row is None or row['step'] != step or row['phase'] != loaded_phase(step) or row['commands'] != 0
                    or row['status'] != 'READY' or sent['status'] != 'AUTHORIZED' or sent['consumed'] is not True):
                raise ValueError('missing consumed held authorization: '+step)
            if aligned_clock and 'contact_clock' not in sent:
                raise ValueError('new owned receiver is missing the send-side contact clock')
            if row.get(reacquire.FIELD) is not None and sent.get('clock_recovery_sources') != (
                    row[reacquire.FIELD]['source_ids']):
                raise ValueError('held clock reacquisition source evidence differs at transport')
            replay_evidence(row, task)
            at = sent['at_ns']; digest = row['trajectory_sha256']
            if (digest != sent['trajectory_sha256'] or digest != event['outside_final_trajectory_sha256']
                    or digest != event['execution_trajectory_sha256']
                    or sent['feedback'] != event['outside_before_dispatch_feedback']
                    or not row['ended_ns'] <= at <= row['began_ns']+DEADLINE_NS
                    or sent['scene_revision'] != row['scene_revision'] or sent['pose_fault_revision'] != row['pose_fault_revision']
                    or sent.get('joint_fault_revision')!=row.get('joint_fault_revision')
                    or not 0 < sent['pose_stamp_ns'] <= row['pose_seen_through_ns']
                    or sent['feedback']['stamp_ns'] < row['latest']['stamp_ns']
                    or not within(sent['feedback']['positions'], row['latest']['positions'])):
                raise ValueError('send-side evidence differs from checked goal: '+step)
            if ('attempt_ns' in sent and (sent['attempt_ns']!=at
                    or sent['authoritative_age_ns']!=at-row['raw']['read_ns'])):
                raise ValueError('action send age differs from original receipt')
            if row['anchor'] != next(c for c in reversed(row['raw']['contacts'])
                                     if row['began_ns'] <= c['wall_ns'] <= row['raw']['read_ns']):
                raise ValueError('send-side contact anchor differs from native evidence')
            verify_start(sent['feedback'], row['path_start'])
            if task.get('batched_held_tail',False):
                if (not row.get('tail_issuer') or sent.get('tail_issuer')!=row['tail_issuer']
                        or any('delivered_ns' not in r for r in sent['contact_tail'])):
                    raise ValueError('action lacks independent batch delivery evidence')
                faults=sent.get('tail_faults')
                if faults is None:
                    if sent.get('tail_fault_revision')!=row['tail_fault_revision']:
                        raise ValueError('archived batch transport changed after hold')
                elif not faults_precede_window(faults,row['began_ns'],row['tail_fault_revision'],sent['tail_fault_revision']):
                    raise ValueError('action skipped a delivery fault without bounded provenance')
                if process_tail and 'contact_clock' not in sent:
                    replay_tail_snapshot(row,sent,at)
            validate_tail(sent['contact_tail'], row['anchor'], row['raw']['read_ns'], at)
            seen.append(step)
        if set(seen) != set(transports) or len(seen) != len(transports):
            raise ValueError('orphan loaded transport or duplicate held approval')
        expected = [f'cartesian_pre_place_transfer_stage_{n}_of_4' for n in range(1,5)]+[
            f'cartesian_place_descent_stage_{n}_of_6' for n in range(1,7)]
        if task['final_state'] == 'SUCCESS' and seen != expected:
            raise ValueError('successful task lacks guarded loaded stage coverage')
        return []
    except (ValueError, TypeError, KeyError, RuntimeError, AttributeError, IndexError, StopIteration) as err:
        return ['held dispatch replay: '+str(err)]
