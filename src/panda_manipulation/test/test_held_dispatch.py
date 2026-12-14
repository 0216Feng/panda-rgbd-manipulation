from types import SimpleNamespace as NS

import pytest

from panda_manipulation import held_dispatch as guard, late_held_diagnostic as observation
from panda_manipulation.arm_action_deadlines import ArmActionExecution
from panda_manipulation.start_scene_admission import NAMES


BASE = 1_000_000_000
MS = 1_000_000


def fixture(monkeypatch):
    trajectory = NS(digest='fingerprinted command')
    goal = NS(trajectory=trajectory)
    original = dict(names=NAMES, positions=[0.]*9, velocities=[0.]*9, stamp_ns=3*BASE,
                    header_age_s=.001, receipt_age_s=.001, positions_rewritten=False, timestamps_rewritten=False)
    latest = dict(original)
    monkeypatch.setattr(guard, 'measured_state', lambda node: (None, latest))
    monkeypatch.setattr(guard, 'trajectory_digest', lambda msg: msg.digest)
    monkeypatch.setattr(observation, 'publishers', lambda node: {'contact':'a', 'pose':'b'})

    inputs = guard.LiveInputs()
    inputs.pose_stamp_ns = 3*BASE-2*MS
    first = dict(sequence=20, source_time_ns=500*BASE, stamp_ns=3*BASE-MS,
                 bilateral=True, wall_ns=BASE+52*MS)
    inputs.contacts.append(first)
    inputs.contacts.append(dict(first, sequence=21, source_time_ns=500*BASE+MS, stamp_ns=3*BASE, wall_ns=BASE+53*MS))
    row = dict(status='READY', trajectory_sha256=trajectory.digest, path_start=[0.]*7, pose_fault_revision=0,
               scene_revision=0, pose_seen_through_ns=inputs.pose_stamp_ns, latest=original, anchor=dict(first),
               publishers={'contact':'a', 'pose':'b'}, began_ns=BASE, ended_ns=BASE+60*MS,
               raw={'read_ns':BASE+55*MS})
    node = NS(held_dispatch_inputs=inputs, get_clock=lambda: NS(now=lambda: NS(nanoseconds=3*BASE+MS)),
              create_timer=lambda *args,**kwargs:NS(cancel=lambda: None), destroy_timer=lambda timer:None)
    authority = {'unchanged':True}
    now = [BASE+65*MS]
    permit = guard.Permit(node, {'late_held_dispatch': row}, trajectory, lambda: authority['unchanged'], now=lambda: now[0])
    return node, goal, permit, latest, row, authority, now


def use_transport(node, goal, permit):
    calls, errors = [], []
    future = NS(add_done_callback=lambda fn: None)
    client = NS(send_goal_async=lambda packet: calls.append(packet.trajectory.digest) or future)
    operation = ArmActionExecution(node, client, goal, '/execute_trajectory', 'stage', lambda handle: None,
                                   lambda result: None, errors.append, None, before_send=lambda: permit.consume(goal))
    operation.start()
    return calls, errors, operation.record


def test_stable_seal_sends_only_the_checked_goal_once(monkeypatch):
    node, goal, permit, _, row, _, _ = fixture(monkeypatch)
    calls, errors, op = use_transport(node, goal, permit)
    assert calls == ['fingerprinted command'] and not errors and op['transport_attempted']
    assert row['send']['status'] == 'AUTHORIZED' and len(row['send']['contact_tail']) == 2
    calls, errors, op = use_transport(node, goal, permit)
    assert not calls and 'single use' in errors[0] and not op['transport_attempted']
    assert row['send']['status'] == 'AUTHORIZED'


@pytest.mark.parametrize('age,decision',[
    (-MS,'FUTURE'),(0,'CONFIRMED'),(guard.DEADLINE_NS,'CONFIRMED'),(guard.DEADLINE_NS+1,'STALE'),
])
def test_process_tail_clock_witness_matches_transport_and_replay(monkeypatch,age,decision):
    node,goal,permit,_,row,_,now=fixture(monkeypatch)
    def snapshot(request,captured):
        return dict(pid=12,request=request,revision=0,captured_ns=captured,
                    requested_ns=captured-1,observed_ns=captured+1)
    row.update(tail_issuer='c'*32,tail_fault_revision=0,
               tail_window_snapshot=snapshot(1,row['began_ns']))
    monkeypatch.setattr(guard,'tail_issuer',lambda node:'c'*32)
    monkeypatch.setattr(node.held_dispatch_inputs,'refresh_tail',lambda:snapshot(2,now[0]-MS))
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=3*BASE+age))
    calls,errors,op=use_transport(node,goal,permit)
    sent=row['send']
    allowed=decision=='CONFIRMED'
    assert sent['contact_clock']==dict(ros_ns=3*BASE+age,contact_stamp_ns=3*BASE,age_ns=age,decision=decision)
    assert bool(calls) is allowed and op['transport_attempted'] is allowed
    assert errors==([] if allowed else ['arm goal dispatch failed: '+guard.CONTACT_CLOCK_REFUSAL])
    guard.replay_contact_clock(row,sent)
    sent['contact_clock']['age_ns']+=1
    with pytest.raises(ValueError,match='clock witness does not reproduce'):
        guard.replay_contact_clock(row,sent)


@pytest.mark.parametrize('fault',[
    None,'missing','wrong_worker_issuer','changed_graph','stale_clock','clock_behind','old_task',
    'far_ahead','recent_contact_fault','contact_gap','deadline','clock_regressed','wrong_batch',
])
def test_owned_clock_only_confirms_fresh_authoritative_tail(monkeypatch,fault):
    from panda_manipulation import held_tail_receiver as receiver
    node,goal,permit,_,row,_,now=fixture(monkeypatch)
    issuer='c'*32
    first=dict(pid=12,request=1,revision=0,captured_ns=BASE,requested_ns=BASE-1,observed_ns=BASE+1,
               clock=None,clock_invalid=False)
    row.update(tail_issuer='d'*32,tail_fault_revision=0,clock_issuer=issuer,
               tail_window_snapshot=first)
    ros=3*BASE-MS if fault!='old_task' else 3*BASE+guard.DEADLINE_NS+1
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros))
    monkeypatch.setattr(guard,'tail_issuer',lambda _:row['tail_issuer'])
    monkeypatch.setattr(receiver,'clock_id',lambda _:'e'*32 if fault=='changed_graph' else issuer)
    journal=node.held_dispatch_inputs
    journal.contacts[-1]['batch']=4
    def refresh(*,confirm_clock):
        assert confirm_clock
        stamp=3*BASE-(2*MS if fault=='clock_behind' else 0)+(60*MS if fault=='far_ahead' else 0)
        sample=dict(stamp_ns=stamp,received_ns=now[0]-(51 if fault=='stale_clock' else 2)*MS,
                    publisher='a'*32 if fault=='wrong_worker_issuer' else issuer,
                    batch=3 if fault=='wrong_batch' else 4)
        if fault=='recent_contact_fault':
            journal.tail_fault_revision=1
            journal.tail_fault_records.append(dict(revision=1,native_cut_ns=BASE+5*MS,delivered_ns=now[0]-1))
        return dict(first,request=2,revision=journal.tail_fault_revision,captured_ns=now[0]-MS,
                    requested_ns=now[0]-2*MS,observed_ns=now[0]-1,
                    clock=None if fault in ('missing','clock_regressed') else sample,
                    clock_invalid=fault=='clock_regressed')
    monkeypatch.setattr(journal,'refresh_tail',refresh)
    if fault=='contact_gap':journal.contacts[-1]['sequence']+=1
    if fault=='deadline':now[0]=BASE+guard.DEADLINE_NS+1
    calls,errors,op=use_transport(node,goal,permit)
    sent=row['send']
    if fault in ('changed_graph','recent_contact_fault','contact_gap','deadline','clock_regressed'):
        assert not calls and errors and not op['transport_attempted'] and 'contact_clock' not in sent
        return
    assert bool(calls) is (fault is None)
    if fault is None:
        assert sent['task_contact_clock']['decision']=='FUTURE' and sent['contact_clock']['age_ns']==0
    else:
        assert sent['contact_clock']==sent['task_contact_clock']
    guard.replay_contact_clock(row,sent)
    sent['clock_issuer']='f'*32
    with pytest.raises(ValueError,match='differs from the held clock publisher'):
        guard.replay_contact_clock(row,sent)


def test_receipt_worker_cannot_change_tail_between_authorization_and_transport(monkeypatch):
    from threading import Thread
    node,goal,permit,_,_,_,_=fixture(monkeypatch)
    lock=node.held_dispatch_inputs.tail_lock
    attempts=[]
    def query_from_worker():
        acquired=lock.acquire(blocking=False)
        attempts.append(acquired)
        if acquired:lock.release()
    def verify_then_send():
        permit.consume(goal)
        worker=Thread(target=query_from_worker)
        worker.start();worker.join(timeout=1.)
        assert not worker.is_alive() and attempts==[False]
    sent=[]
    client=NS(send_goal_async=lambda packet: sent.append(packet) or NS(add_done_callback=lambda fn:None))
    op=ArmActionExecution(node,client,goal,'/execute_trajectory','held stage',lambda _:None,lambda _:None,
                          pytest.fail,None,before_send=verify_then_send,send_context=lock)
    op.start()
    assert sent==[goal] and op.record['transport_attempted']
    worker=Thread(target=query_from_worker)
    worker.start();worker.join(timeout=1.)
    assert attempts==[False,True]


def transfer_monitor_scene(*, support=False, offset=0.):
    from geometry_msgs.msg import Pose,Quaternion
    from moveit_msgs.msg import AllowedCollisionEntry,AttachedCollisionObject,CollisionObject,PlanningScene
    from shape_msgs.msg import SolidPrimitive

    scene=PlanningScene()
    body=CollisionObject(id='target_cube',pose=Pose(orientation=Quaternion(w=1.)),
                         primitives=[SolidPrimitive(type=1,dimensions=[.05,.05,.08])],
                         primitive_poses=[Pose(orientation=Quaternion(w=1.))])
    body.header.frame_id='panda_hand'
    body.pose.position.x=offset
    scene.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name='panda_hand',object=body)]
    names=['target_cube','table','panda_leftfinger','panda_rightfinger']
    allowed={frozenset(('target_cube',finger)) for finger in names[2:]}
    if support:
        allowed.add(frozenset(('target_cube','table')))
    scene.allowed_collision_matrix.entry_names=names
    scene.allowed_collision_matrix.entry_values=[
        AllowedCollisionEntry(enabled=[frozenset((a,b)) in allowed for b in names]) for a in names]
    return scene


def test_first_transfer_waits_for_monitored_phase_before_read_but_still_refuses_later_change():
    from panda_manipulation.payload_contact_session import scene_snapshot
    journal=guard.LiveInputs()
    target=transfer_monitor_scene()
    scope=scene_snapshot(target)
    read=dict(sent=(BASE+22*MS)/1e9)
    row=dict(step=observation.FIRST_TRANSFER,phase='ATTACHED_TRANSFER',held_entry_policy=observation.HELD_ENTRY_POLICY,
             began_ns=BASE,ended_ns=BASE+28*MS,scene_owner_sequence=7,scene_reads=[])
    calls=[]
    gate=NS(owner=scope,poll=lambda fb,at:(calls.append(at),row['scene_reads'].append(read),False)[-1])
    target.is_diff=True
    journal.scene(target)
    observation.poll_scene_agreement(row,gate,{},BASE+5*MS,journal)
    assert observation.monitored_transfer_scope(journal) is None
    assert not calls and 'scene_revision' not in row
    assert row['phase_monitor_last_deferral']==dict(revision=journal.scene_revision,checked_ns=BASE+5*MS,
                                                   missing_components=['world'],scope=None,errors=[])
    old_phase=transfer_monitor_scene(support=True)
    journal.scene(old_phase)
    observation.poll_scene_agreement(row,gate,{},BASE+8*MS,journal)
    assert not calls and 'scene_revision' not in row
    deferral=row['phase_monitor_last_deferral']
    assert deferral==dict(revision=journal.scene_revision,checked_ns=BASE+8*MS,missing_components=[],
                          scope=observation.monitored_transfer_scope(journal),errors=['ACM entries or defaults differ'])
    assert not observation.snapshot_errors(scene_snapshot(old_phase),deferral['scope'])
    observation.poll_scene_agreement(row,gate,{},BASE+9*MS,journal)
    assert row['phase_monitor_last_deferral'] is deferral and not calls
    journal.scene(transfer_monitor_scene(offset=.001))
    observation.poll_scene_agreement(row,gate,{},BASE+15*MS,journal)
    assert not calls and 'scene_revision' not in row
    assert row['phase_monitor_last_deferral']['errors']==['payload position differs']
    deferral=row['phase_monitor_last_deferral']
    journal.scene(target)
    observation.poll_scene_agreement(row,gate,{},BASE+22*MS,journal)
    assert calls==[read['sent']] and row['phase_monitor_alignment']['waited'] is True
    assert row['phase_monitor_last_deferral'] is deferral
    assert row['scene_revision']==journal.scene_revision
    task={name:True for name in observation.HELD_ENTRY_FIELDS}
    task['payload_contact_events']=[dict(sequence=7,phase='ATTACHED_TRANSFER',
                                        apply_acknowledged=True,errors=[],expected=scope)]
    observation.replay_phase_monitor_alignment(row,task)
    journal.scene(transfer_monitor_scene(offset=.001))
    with pytest.raises(ValueError,match='geometry changed'):
        observation.poll_scene_agreement(row,gate,{},BASE+26*MS,journal)
    assert calls==[read['sent']]
    # Missing or post-dated readiness must not be accepted by independent replay.
    with pytest.raises(ValueError,match='lacks monitored'):
        observation.replay_phase_monitor_alignment({k:v for k,v in row.items() if k!='phase_monitor_alignment'},task)
    row['phase_monitor_alignment']['checked_ns']+=MS
    with pytest.raises(ValueError,match='alignment differs'):
        observation.replay_phase_monitor_alignment(row,task)


def test_previous_lift_acm_requests_one_publication_and_does_not_authorize():
    from copy import deepcopy
    from panda_manipulation.payload_contact_session import scene_snapshot

    journal=guard.LiveInputs()
    target=transfer_monitor_scene()
    scope=scene_snapshot(target)
    row=dict(step=observation.FIRST_TRANSFER,phase='ATTACHED_TRANSFER',
             held_entry_policy=observation.HELD_ENTRY_POLICY,began_ns=BASE,ended_ns=BASE+80*MS,
             scene_owner_sequence=7,scene_reads=[])
    queries,requests=[],[]
    gate=NS(owner=scope,poll=lambda fb,at:queries.append(at) or False)

    def request(prior):
        requests.append(deepcopy(prior))
        row['phase_monitor_publication_request']=dict(policy=observation.TRANSFER_PUBLICATION_POLICY,
            request_ns=prior['checked_ns']+MS,prior_monitor=deepcopy(prior))

    def observe(t):
        observation.poll_scene_agreement(row,gate,{},BASE+t*MS,journal,request_publication=request)

    journal.scene(transfer_monitor_scene(support=True,offset=.001))
    observe(10)
    assert not requests and not queries
    journal.scene(transfer_monitor_scene(support=True))
    observe(20)
    observe(25)
    assert len(requests)==1 and not queries
    assert 'phase_monitor_alignment' not in row and 'accepted' not in row
    journal.scene(transfer_monitor_scene(offset=.001))
    observe(35)
    assert len(requests)==1 and not queries
    journal.scene(target)
    observe(45)
    assert len(queries)==1 and len(requests)==1 and 'accepted' not in row
    assert row['phase_monitor_alignment']['waited'] is True
    task=dict.fromkeys(observation.HELD_ENTRY_FIELDS,True)
    task['payload_contact_events']=[dict(sequence=7,phase='ATTACHED_TRANSFER',apply_acknowledged=True,
        errors=[],expected=scope,observed=scope)]
    observation.replay_phase_monitor_alignment(row,task)
    for request_values in (dict(request_ns=BASE+151*MS),dict(reply=dict(acknowledged=True,observed_ns=BASE+200*MS)),
                           dict(prior_monitor=dict(requests[0],scope=scope))):
        mutated=deepcopy(row)
        mutated['phase_monitor_publication_request'].update(request_values)
        with pytest.raises(ValueError,match='publication'):
            observation.replay_phase_monitor_alignment(mutated,task)


def test_cold_monitor_requests_once_and_waits_for_matching_frame_and_scene_read():
    from copy import deepcopy
    from panda_manipulation.payload_contact_session import scene_snapshot

    journal=guard.LiveInputs()
    target=transfer_monitor_scene()
    scope=scene_snapshot(target)
    row=dict(step=observation.FIRST_TRANSFER,phase='ATTACHED_TRANSFER',
             held_entry_policy=observation.HELD_ENTRY_POLICY,began_ns=BASE,ended_ns=BASE+80*MS,
             scene_owner_sequence=7,scene_reads=[],commands=0,status='REFUSED')
    queried,requested=[],[]

    def read_authority(fb,at):
        queried.append(at)
        row['scene_reads'].append(dict(sent=at))
        return False

    gate=NS(owner=scope,poll=read_authority)

    def request(prior):
        requested.append(deepcopy(prior))
        row['phase_monitor_publication_request']=dict(policy=observation.COLD_TRANSFER_PUBLICATION_POLICY,
            request_ns=prior['checked_ns']+MS,prior_monitor=deepcopy(prior))

    def observe(t):
        observation.poll_scene_agreement(row,gate,{},BASE+t*MS,journal,request_publication=request)

    observe(5)
    observe(10)
    assert len(requested)==1 and not queried and 'accepted' not in row
    assert requested[0]['observed_components']==[] and requested[0]['revision']==0
    assert 'scene_revision' not in row and 'phase_monitor_alignment' not in row
    row['phase_monitor_publication_request']['reply']=dict(acknowledged=True,observed_ns=BASE+12*MS)
    observe(15)
    assert not queried and 'accepted' not in row

    task=dict.fromkeys(observation.HELD_ENTRY_FIELDS,True)
    task['payload_contact_events']=[dict(sequence=7,phase='ATTACHED_TRANSFER',apply_acknowledged=True,
        errors=[],expected=scope,observed=scope)]
    observation.replay_phase_monitor_alignment(row,task)
    with pytest.raises(ValueError,match='cold scene publication'):
        observation.replay_phase_monitor_alignment(dict(row,commands=1),task)

    journal.scene(transfer_monitor_scene(offset=.001))
    observe(25)
    assert len(requested)==1 and not queried
    journal.scene(target)
    observe(35)
    assert queried==[(BASE+35*MS)/1e9] and len(requested)==1 and 'accepted' not in row
    assert row['phase_monitor_alignment']['waited'] is True
    observation.replay_phase_monitor_alignment(row,task)

    invalid=deepcopy(row)
    invalid['phase_monitor_publication_request']['prior_monitor'].pop('observed_components')
    with pytest.raises(ValueError,match='publication'):
        observation.replay_phase_monitor_alignment(invalid,task)
    invalid=deepcopy(row)
    invalid['scene_reads'][0]['sent']=(BASE+5*MS)/1e9
    with pytest.raises(ValueError,match='publication'):
        observation.replay_phase_monitor_alignment(invalid,task)


def test_partial_monitor_is_not_the_cold_start_publication_case():
    from panda_manipulation.payload_contact_session import scene_snapshot

    journal=guard.LiveInputs()
    full=transfer_monitor_scene()
    partial=transfer_monitor_scene()
    partial.is_diff=True
    journal.scene(partial)
    row=dict(step=observation.FIRST_TRANSFER,phase='ATTACHED_TRANSFER',held_entry_policy=observation.HELD_ENTRY_POLICY)
    gate=NS(owner=scene_snapshot(full),poll=lambda *_:pytest.fail('partial scene must not be read'))
    observation.poll_scene_agreement(row,gate,{},BASE+5*MS,journal,
        request_publication=lambda _:pytest.fail('partial scene must not request cold publication'))
    assert row['phase_monitor_last_deferral']['missing_components']==['world']
    assert row['phase_monitor_pending_revision']>0 and 'accepted' not in row


@pytest.mark.parametrize('fault', [None, 'elapsed', 'duplicate', 'finger_drift', 'scene_change',
                                    'post_window_stale', 'contact_gap', 'outside_profile', 'inline_scene',
                                    'monitor_timeout'])
def test_expired_first_poll_waits_only_for_fresh_state_in_the_original_hold(monkeypatch, fault):
    from std_msgs.msg import Header

    pose_ready=fault in ('inline_scene','monitor_timeout')
    tick = [BASE]
    monkeypatch.setattr(observation, 'monotonic_ns', lambda: tick[0])
    monkeypatch.setattr(observation, 'publishers', lambda node: {'contact':'a'*32,'pose':'b'*32})
    monkeypatch.setattr(observation, 'calibration_event', lambda *_: {'sequence':1})
    monkeypatch.setattr(observation, 'prepare_gc_boundary', lambda node: {})
    monkeypatch.setattr(guard, 'tail_issuer', lambda node: 'c'*32)

    def gate(node, row, owner, *, allow_clock_confirmation):
        assert allow_clock_confirmation == config['fixed_pad_diagnostic']
        row['scene_endpoint']='/move_group/read_scene_origin'
        def poll(fb, at):
            row['scene_reads'].append(dict(sent=at,before=fb,status='PENDING'))
            return False
        return NS(close=lambda:None,poll=poll,owner=owner)

    monkeypatch.setattr(observation, 'SceneAgreement', gate)
    old = dict(names=NAMES, positions=[0.]*9, velocities=[0.]*9, stamp_ns=3*BASE,
               header_age_s=.001, receipt_age_s=.17, ros_now_s=3.001,
               observed_monotonic_s=1., received_monotonic_s=.83,
               positions_rewritten=False, timestamps_rewritten=False)
    if fault=='post_window_stale':
        old.update(ros_now_s=3.17,header_age_s=.17,receipt_age_s=0.,received_monotonic_s=1.)
    fresh = dict(old, stamp_ns=3*BASE+MS, ros_now_s=3.002, header_age_s=.001,
                 observed_monotonic_s=1.05, received_monotonic_s=1.049, receipt_age_s=.001)
    if fault=='duplicate':
        fresh.update(stamp_ns=old['stamp_ns'],ros_now_s=3.001)
    if fault=='finger_drift':
        fresh['positions']=[0.]*8+[.0011]
    newer = dict(fresh, stamp_ns=3*BASE+3*MS,ros_now_s=3.004,
                 observed_monotonic_s=1.065,received_monotonic_s=1.064)
    callbacks, failures, dispatched, reads = [], [], [], []
    journal = guard.LiveInputs()
    owner = {}
    if pose_ready:
        from panda_manipulation.payload_contact_session import scene_snapshot
        target=transfer_monitor_scene()
        owner=scene_snapshot(target)
        journal.scene(transfer_monitor_scene(support=True) if fault=='monitor_timeout' else target)
    future = NS(done=lambda:fault=='contact_gap' or pose_ready,result=lambda:NS(success=True,message='native'))
    if fault=='contact_gap' or pose_ready:
        from panda_manipulation.held_state_window import SCHEMA
        from panda_manipulation.postplan_hold import TARGET,FINGERS
        samples = [(5,0),(61,1)] if fault=='contact_gap' else [(5,0),(30,1),(61,3)]
        raw = dict(schema=SCHEMA,read_ns=BASE+64*MS,poses=[],contact_dropped_until_ns=0,pose_dropped_until_ns=0,
                   contacts=[dict(wall_ns=BASE+wall*MS, stamp_ns=3*BASE+stamp*MS,received_ros_ns=3*BASE+stamp*MS,
                                  sequence=48+j,publisher='a'*32,valid_stamp=True,complete=True,
                                  pairs=[[TARGET,f] for f in FINGERS]) for j,(wall,stamp) in enumerate(samples)])
        if pose_ready:
            raw['poses'].append(dict(wall_ns=BASE+58*MS, stamp_ns=3*BASE+2*MS,received_ros_ns=3*BASE+2*MS,
                                    sequence=92,publisher='b'*32,valid_stamp=True,frame='panda_table',
                                    child='target_cube',xyz=[0.5,0.,.8],xyzw=[0.,0.,0.,1.]))
        monkeypatch.setattr(observation,'decode_receipts',lambda *args,**kwargs:raw)
    config = {name:True for name in observation.HELD_ENTRY_FIELDS}
    if fault=='outside_profile':
        config['fixed_pad_diagnostic']=False
    node = NS(payload_contact_session=NS(phase='ATTACHED_TRANSFER',busy=False,expected=owner,events=[{'sequence':1}]),
        candidate={'object_in_hand_pose':{}}, held_dispatch_inputs=journal, fresh_handoff_entry=False,
        latest_joint_state=NS(header=Header()), **config,
        active=True, latest_joint_state_received_monotonic_s=old['received_monotonic_s'],
        computation_budget=NS(check=lambda:None),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=3*BASE+(4 if pose_ready else 2)*MS)),
        create_timer=lambda dt,cb,clock:callbacks.append(cb) or NS(cancel=lambda:None), destroy_timer=lambda t:None,
        late_held_reader_client=NS(service_is_ready=lambda:True,remove_pending_request=lambda f:None,
                                  call_async=lambda request:reads.append(request) or future))

    monkeypatch.setattr('panda_manipulation.start_scene_admission.joint_record',
                        lambda *args,**kwargs: old if tick[0]==BASE else
                        newer if pose_ready and tick[0]>=BASE+65*MS else fresh)
    event = dict(step='cartesian_pre_place_transfer_stage_1_of_4',outside_final_trajectory_sha256='original')
    observation.capture(node,event,[0.]*7,failures.append,trajectory=object(),
                        ready=lambda *args:dispatched.append(args))
    row = event['late_held_dispatch']
    if fault in ('post_window_stale','outside_profile'):
        assert row['status']=='REFUSED' and 'fresh_held_entry' not in row and not reads and not dispatched
        assert ('held_entry_policy' not in row) is (fault=='outside_profile')
        return
    assert not reads and not dispatched and row['status']=='PENDING'
    assert row['held_entry_policy']==observation.HELD_ENTRY_POLICY
    assert row['fresh_held_entry']['discarded']==old
    if fault=='scene_change':
        journal.scene_revision+=1
    tick[0] = BASE+(151 if fault=='elapsed' else 50)*MS
    node.latest_joint_state_received_monotonic_s=fresh['received_monotonic_s']
    callbacks[0]()
    if fault is None or fault=='contact_gap' or pose_ready:
        assert row['status']=='PENDING' and row['stable']==fresh and len(reads)==1
        assert row['fresh_held_entry']['replacement']==fresh and row['began_ns']==BASE
        tick[0] = BASE+(65 if fault=='contact_gap' or pose_ready else 151)*MS
        if pose_ready:
            node.latest_joint_state_received_monotonic_s=newer['received_monotonic_s']
        callbacks[0]()
        if fault=='contact_gap':
            assert row['evidence']['began_ns']==BASE and row['contact_refusal']['kind']=='monotonic_receipt'
        elif fault=='inline_scene':
            assert row['pose_ready']==3*BASE+2*MS and row['scene_reads'][0]['sent']==1.065
            assert row['scene_reads'][0]['before']==newer and 'accepted' not in row and not dispatched
            tick[0]=BASE+151*MS
            callbacks[0]()
            observation.replay_inline_scene_request(row,config)
            row['inline_scene_request']['ros_ns']+=200*MS
            with pytest.raises(ValueError,match='fresh bracketing feedback'):
                observation.replay_inline_scene_request(row,config)
        elif fault=='monitor_timeout':
            assert row['status']=='PENDING' and 'observed attachment and ACM' in row['waiting_for']
            deferral=row['phase_monitor_last_deferral']
            assert deferral['errors']==['ACM entries or defaults differ'] and deferral['scope']!=owner
            assert not row['scene_reads'] and 'inline_scene_request' not in row and not dispatched
            tick[0]=BASE+151*MS
            callbacks[0]()
            assert '150 ms deadline' in row['reason'] and row['began_ns']==BASE
            assert not row['scene_reads'] and row['commands']==0
            assert row['phase_monitor_last_deferral'] is deferral
    else:
        assert not reads and 'replacement' not in row['fresh_held_entry']
    assert failures and row['status']=='REFUSED' and not dispatched
    observation.replay_held_entry(row,dict(config,fresh_handoff_entry=False))
    with pytest.raises(ValueError,match='unexpected wait'):
        observation.replay_held_entry(row,dict(config,fixed_pad_diagnostic=False,fresh_handoff_entry=True))
    if fault is None:
        row['stable']=dict(fresh,stamp_ns=fresh['stamp_ns']+MS)
        with pytest.raises(ValueError,match='not bound'):
            observation.replay_held_entry(row,config)


@pytest.mark.parametrize('mutation,reason',[
    ('finger', 'stationary'), ('contact_loss', 'non-bilateral'), ('contact_gap', 'discontinuity'),
    ('wrong_anchor', 'without matching'), ('scene', 'geometry changed'), ('holder', 'no longer owns'),
    ('different_goal', 'differs from the checked'), ('modified_goal', 'differs from the checked'),
    ('deadline', 'expired'), ('new_pose', 'new or invalid acquired pose'), ('duplicate_pose', 'new or invalid acquired pose'),
])
def test_changed_evidence_after_sealing_never_reaches_transport(monkeypatch, mutation, reason):
    node, goal, permit, latest, row, owner, now = fixture(monkeypatch)
    if mutation == 'finger': latest['velocities'] = [0.]*8+[.0021]
    if mutation == 'contact_loss': node.held_dispatch_inputs.contacts[-1]['bilateral'] = False
    if mutation == 'contact_gap': node.held_dispatch_inputs.contacts[-1]['sequence'] += 1
    if mutation == 'wrong_anchor': node.held_dispatch_inputs.contacts[0]['source_time_ns'] += 1
    if mutation == 'scene': node.held_dispatch_inputs.scene_revision += 1
    if mutation == 'holder': owner['unchanged'] = False
    if mutation == 'different_goal': goal.trajectory = NS(digest=goal.trajectory.digest)
    if mutation == 'modified_goal': goal.trajectory.digest = 'mutated'
    if mutation == 'deadline': now[0] = BASE+150*MS+1
    if mutation == 'new_pose': node.held_dispatch_inputs.pose_stamp_ns += MS
    if mutation == 'duplicate_pose': node.held_dispatch_inputs.pose_fault_revision += 1
    calls, errors, op = use_transport(node, goal, permit)
    assert not calls and not op['transport_attempted'] and not op['stop_unconfirmed']
    assert row['send']['status'] == 'REFUSED' and reason in errors[0]


def test_success_without_guarded_transports_cannot_replay():
    errors = guard.readback_errors(dict(enable_held_dispatch=True, final_state='SUCCESS',
                                        arm_timing_events=[], arm_action_deadline_events=[]))
    assert 'coverage' in errors[0]


@pytest.mark.parametrize('fault', [None,'second_lead','large_lead','rollback','duplicate','expired',
                                   'scene_change','outside_profile','before_window','drift'])
def test_clock_lead_is_discarded_once_before_first_scene_read(monkeypatch,fault):
    from panda_manipulation.start_scene_admission import JointReadbackError
    tick=[BASE];ros=[3*BASE]
    callbacks=[];reads=[];failures=[];dispatched=[]
    monkeypatch.setattr(observation,'monotonic_ns',lambda:tick[0])
    monkeypatch.setattr(observation,'prepare_gc_boundary',lambda _: {})
    monkeypatch.setattr(observation,'publishers',lambda _: {'contact':'a'*32,'pose':'b'*32})
    monkeypatch.setattr(observation,'calibration_event',lambda *_: {'sequence':1})
    monkeypatch.setattr(guard,'tail_issuer',lambda _: 'c'*32)
    def gate(node,row,owner,**kwargs):
        row['scene_endpoint']='/move_group/read_scene_origin'
        return NS(close=lambda:None,poll=lambda *_:False)
    monkeypatch.setattr(observation,'SceneAgreement',gate)
    journal=guard.LiveInputs()
    config={name:True for name in observation.HELD_ENTRY_FIELDS}
    config['fixed_pad_diagnostic']=fault!='outside_profile'
    node=NS(**config,active=True,payload_contact_session=NS(phase='ATTACHED_DESCENT',busy=False,expected={},
            events=[{'sequence':1}]),candidate={'object_in_hand_pose':{}},held_dispatch_inputs=journal,
        latest_joint_state_received_monotonic_s=.999,computation_budget=NS(check=lambda:None),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])),
        create_timer=lambda dt,cb,clock:callbacks.append(cb) or NS(cancel=lambda:None),
        destroy_timer=lambda _:None,
        late_held_reader_client=NS(service_is_ready=lambda:True,
            call_async=lambda request:reads.append(request) or NS(done=lambda:False),
            remove_pending_request=lambda _:None))
    feedback=dict(names=NAMES,positions=[0.]*9,velocities=[0.]*9,positions_rewritten=False,
                  timestamps_rewritten=False,header_age_s=.001,receipt_age_s=.001)
    def measured(_,**kwargs):
        if tick[0]==BASE+5*MS or (fault=='second_lead' and tick[0]==BASE+12*MS):
            lead=(2 if fault=='large_lead' else 1)*MS
            raise JointReadbackError('future_joint_stamp','initial joints are future-dated',
                witness=dict(reason='future_joint_stamp',now_ns=ros[0],stamp_ns=ros[0]+lead,age_ns=-lead))
        if tick[0]==BASE:
            return None,dict(feedback,stamp_ns=3*BASE-MS,received_monotonic_s=.999)
        stamp=3*BASE+(1 if fault=='duplicate' else 2)*MS
        return None,dict(feedback,stamp_ns=stamp,ros_now_s=stamp/1e9+.001,received_monotonic_s=1.011,
                         observed_monotonic_s=1.012,positions=[.0051]+[0.]*8 if fault=='drift' else [0.]*9)
    monkeypatch.setattr(observation,'measured_state',measured)
    event=dict(step='cartesian_place_descent_stage_4_of_6',outside_final_trajectory_sha256='fingerprint')
    observation.capture(node,event,[0.]*7,failures.append,trajectory=object(),ready=lambda *a:dispatched.append(a))
    row=event['late_held_dispatch']
    assert 'stable' not in row and not reads
    tick[0]=BASE+5*MS
    if fault!='before_window':node.latest_joint_state_received_monotonic_s=1.004
    callbacks[0]()
    if fault in ('large_lead','outside_profile','before_window'):
        assert row['status']=='REFUSED' and 'fresh_held_entry' not in row and not reads and not dispatched
        return
    entry=row['fresh_held_entry']
    assert entry['kind']==observation.CLOCK_ENTRY and row['polls']==2 and not reads and not dispatched
    if fault=='scene_change':journal.scene_revision+=1
    ros[0]+= -MS if fault=='rollback' else 3*MS
    tick[0]=BASE+(151 if fault=='expired' else 12)*MS
    node.latest_joint_state_received_monotonic_s=1.011
    callbacks[0]()
    if fault is None:
        assert len(reads)==1 and entry['replacement']==row['stable'] and row['began_ns']==BASE
        tick[0]=BASE+151*MS
        callbacks[0]()
    else:
        assert 'replacement' not in entry and not reads
    assert row['status']=='REFUSED' and failures and not dispatched
    observation.replay_held_entry(row,config)
    entry['discarded']['age_ns']=-2*MS
    with pytest.raises(ValueError,match='refusal clock arithmetic'):
        observation.replay_held_entry(row,config)


@pytest.mark.parametrize('scene_state', ['not_requested','requested','accepted_transfer'])
@pytest.mark.parametrize('fault', [None,'second_lead','large_lead','rollback','duplicate','expired',
                                   'scene_change','outside_profile','nonfinite','moving','drift'])
def test_clock_lead_during_held_reads_requires_new_feedback(monkeypatch, scene_state, fault):
    from panda_manipulation.start_scene_admission import JointReadbackError
    prior_scene=scene_state!='not_requested'
    matched=scene_state=='accepted_transfer'
    tick=[BASE];ros=[3*BASE];callbacks=[];reads=[];polls=[];measurements=[];failures=[];dispatched=[]
    monkeypatch.setattr(observation,'monotonic_ns',lambda:tick[0])
    monkeypatch.setattr(observation,'prepare_gc_boundary',lambda _: {})
    monkeypatch.setattr(observation,'publishers',lambda _: {'contact':'a'*32,'pose':'b'*32})
    monkeypatch.setattr(observation,'calibration_event',lambda *_: {'sequence':1})
    monkeypatch.setattr(guard,'tail_issuer',lambda _: 'c'*32)
    def gate(node,row,owner,**kwargs):
        row['scene_endpoint']='/move_group/read_scene_origin'
        return NS(close=lambda:None,poll=lambda *args:polls.append(args) or False)
    monkeypatch.setattr(observation,'SceneAgreement',gate)
    journal=guard.LiveInputs()
    config={name:True for name in observation.HELD_ENTRY_FIELDS}
    config['fixed_pad_diagnostic']=fault!='outside_profile'
    phase='ATTACHED_TRANSFER' if matched else 'ATTACHED_DESCENT'
    node=NS(**config,active=True,payload_contact_session=NS(phase=phase,busy=False,expected={},
        events=[{'sequence':1}]),candidate={'object_in_hand_pose':{}},held_dispatch_inputs=journal,
        latest_joint_state_received_monotonic_s=.999,computation_budget=NS(check=lambda:None),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])),
        create_timer=lambda dt,cb,clock:callbacks.append(cb) or NS(cancel=lambda:None),destroy_timer=lambda _:None,
        late_held_reader_client=NS(service_is_ready=lambda:True,
            call_async=lambda request:reads.append(request) or NS(done=lambda:False),remove_pending_request=lambda _:None))

    lead=(2 if fault=='large_lead' else 1)*MS
    failed_stamp=3*BASE+5*MS+lead
    def measured(_,**kwargs):
        measurements.append(tick[0])
        if tick[0]==BASE+10*MS or (fault=='second_lead' and tick[0]==BASE+17*MS):
            raise JointReadbackError('future_joint_stamp','initial joints are future-dated',
                witness=dict(reason='future_joint_stamp',now_ns=ros[0],stamp_ns=ros[0]+lead,age_ns=-lead))
        stamp=failed_stamp if fault=='duplicate' and tick[0]==BASE+17*MS else ros[0]-MS
        received=node.latest_joint_state_received_monotonic_s
        return None,dict(names=NAMES,positions=[.006]+[0.]*8 if fault=='drift' and tick[0]==BASE+17*MS else [0.]*9,
            velocities=[0.]*9,positions_rewritten=False,timestamps_rewritten=False,stamp_ns=stamp,
            ros_now_s=ros[0]/1e9,header_age_s=(ros[0]-stamp)/1e9,receipt_age_s=tick[0]/1e9-received,
            observed_monotonic_s=tick[0]/1e9,received_monotonic_s=received)
    monkeypatch.setattr(observation,'measured_state',measured)

    step='cartesian_pre_place_transfer_stage_3_of_4' if matched else 'cartesian_place_descent_stage_5_of_6'
    event=dict(step=step,outside_final_trajectory_sha256='fingerprint')
    observation.capture(node,event,[0.]*7,failures.append,trajectory=object(),ready=lambda *a:dispatched.append(a))
    row=event['late_held_dispatch'];assert not reads
    tick[0]=BASE+5*MS;ros[0]+=4*MS;node.latest_joint_state_received_monotonic_s=1.004
    callbacks[0]()
    assert len(reads)==1 and 'stable' in row
    if prior_scene:
        scene=dict(sent=1.005)
        if matched:
            row['accepted']=row['stable']
            scene.update(sequence=1,checked=1.006,status='MATCHED',after=row['accepted'])
        row['scene_reads'].append(scene)
        row['pose_ready']=row['stable']['stamp_ns'];row['scene_revision']=journal.scene_revision

    tick[0]=BASE+10*MS;ros[0]+=MS;node.latest_joint_state_received_monotonic_s=1.009
    journal.joints.append(dict(stamp_ns=failed_stamp,received_ns=BASE+9*MS,
        positions=[float('nan')]+[0.]*8 if fault=='nonfinite' else [0.]*9,
        velocities=[.03]+[0.]*8 if fault=='moving' else [0.]*9))
    callbacks[0]()
    assert not polls and not dispatched
    if fault in ('large_lead','outside_profile','nonfinite','moving'):
        assert row['status']=='REFUSED' and 'midwindow_clock' not in row
        return
    gap=row['midwindow_clock']
    tick[0]=BASE+12*MS;ros[0]+=MS
    before=len(measurements);callbacks[0]()
    assert len(measurements)==before and not polls and len(reads)==1 and 'replacement' not in gap
    if fault=='scene_change':journal.scene_revision+=1
    ros[0]=gap['discarded']['now_ns']-MS if fault=='rollback' else 3*BASE+9*MS
    tick[0]=BASE+(151 if fault=='expired' else 17)*MS
    node.latest_joint_state_received_monotonic_s=1.016
    callbacks[0]()
    if fault is None:
        assert gap['replacement']['stamp_ns']>failed_stamp and row['began_ns']==BASE
        assert len(polls)==int(prior_scene and not matched)
        tick[0]=BASE+151*MS;callbacks[0]()
    else:
        assert 'replacement' not in gap and not polls
    assert row['status']=='REFUSED' and failures and not dispatched and len(reads)==1
    observation.replay_midwindow_clock(row,config)
    if matched:
        assert gap['retained_scene']==observation.matched_scene_anchor(row)
        gap['retained_scene']['stamp_ns']+=MS
        with pytest.raises(ValueError,match='retain the earlier matched scene'):
            observation.replay_midwindow_clock(row,config)
        gap['retained_scene']['stamp_ns']-=MS
    if fault is None:
        row['wire_reads'].append(dict(send_ns=BASE+13*MS))
        with pytest.raises(ValueError,match='advanced before confirmed replacement'):
            observation.replay_midwindow_clock(row,config)
        row['wire_reads'].pop()
        if not matched:
            row['accepted']=row['stable']
            with pytest.raises(ValueError,match='predates the confirmed replacement'):
                observation.replay_midwindow_clock(row,config)
            del row['accepted']
    else:
        row['reads']+=1
        with pytest.raises(ValueError,match='advanced while joint feedback was unconfirmed'):
            observation.replay_midwindow_clock(row,config)
        row['reads']-=1
    gap['discarded']['age_ns']=-2*MS
    with pytest.raises(ValueError,match='refusal clock arithmetic'):
        observation.replay_midwindow_clock(row,config)


def test_reported_drift_refusal_requires_full_measurement_replay():
    event=dict(step='cartesian_pre_place_transfer_stage_1_of_4',controller_commanded=False,
               late_held_dispatch=dict(status='REFUSED',reason=observation.DRIFT))
    errors=guard.readback_errors(dict(enable_held_dispatch=True,final_state='FAILED',arm_timing_events=[event],
                                      arm_action_deadline_events=[]))
    assert errors and 'held dispatch replay' in errors[0]


def test_scene_monitor_invalidates_geometry_not_state_position_or_message_stamp():
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
    from shape_msgs.msg import SolidPrimitive

    journal = guard.LiveInputs()
    scene = PlanningScene(is_diff=True)
    body = CollisionObject(id='placed_cube', primitives=[SolidPrimitive(type=1, dimensions=[.05,.05,.05])])
    scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='panda_hand',object=body)]
    journal.scene(scene)
    sealed = journal.scene_revision
    body.header.stamp.sec += 1
    scene.robot_state.joint_state.name = ['panda_joint1']
    scene.robot_state.joint_state.position = [.3]
    journal.scene(scene)
    assert journal.scene_revision == sealed
    body.primitives[0].dimensions = [.05,.10,.05]
    journal.scene(scene)
    assert journal.scene_delta(sealed)[0]['fields'] == ['attached']
    prior = journal.scene_revision
    body.operation = CollisionObject.REMOVE
    journal.scene(scene)
    assert 'attached:operation' in journal.scene_delta(prior)[0]['fields']


def test_source_followup_requires_a_pose_before_latest_stationary_joint():
    raw = dict(read_ns=100,poses=[dict(stamp_ns=s,wall_ns=w) for s,w in [(30,40),(50,70),(60,85),(90,99),(100,102)]])
    assert observation.newer_pose_stamps(raw,35,30,89)==[50,60]


def test_reacquire_before_approval_only_with_advancing_finger_only_feedback(monkeypatch):
    _, _, _, initial, _, _, _ = fixture(monkeypatch)
    previous=dict(initial)
    witness=dict(joint=NAMES[-1],stamp_ns=initial['stamp_ns']+MS,positions=[0.]*9,
                 velocities=[0.]*8+[.003],header_age_s=.001,receipt_age_s=.001)
    observation.check_stationary_restart(previous,witness,BASE+100*MS,BASE)
    for bad, at in [(dict(witness,joint=NAMES[0]),BASE+100*MS),
                    (dict(witness,velocities=[.021]+[0.]*7+[.003]),BASE+100*MS),
                    (dict(witness,stamp_ns=initial['stamp_ns']),BASE+100*MS),
                    (dict(witness,positions=[0.]*8+[.0011]),BASE+100*MS),
                    (witness,BASE+150*MS+1)]:
        with pytest.raises(ValueError,match='cannot reacquire'):
            observation.check_stationary_restart(previous,bad,at,BASE)
