from types import SimpleNamespace as NS

import pytest
from panda_manipulation import held_clock_reacquisition as recovery
from panda_manipulation import held_dispatch as guard, late_held_diagnostic as held
from panda_manipulation import velocity_limited_descent as descent
from panda_manipulation.held_state_window import IncompleteWindow
from panda_manipulation.outside_route import CARRY_STEPS
from panda_manipulation.qualified_python_success import POLICY as QUALIFIED
from panda_manipulation.start_scene_admission import HOME, NAMES
from sensor_msgs.msg import JointState


MS = 1_000_000
BASE = 1_000 * MS
SCENE = 'obstacle.negative_y_barrier.03'
IDS = {'clock':'b'*32,'joint':'a'*32}


@pytest.mark.parametrize('mode', ('missing', 'same_stamp', 'changed_publisher', 'after_deadline', 'new_read', 'stale_pose'))
@pytest.mark.parametrize('route', ('descent', 'later_transfer'))
def test_one_wait_without_early_read_scene_request_or_transport(monkeypatch, mode, route):
    transfer = route == 'later_transfer'
    step = CARRY_STEPS[2] if transfer else recovery.STEP
    phase = 'ATTACHED_TRANSFER' if transfer else 'ATTACHED_DESCENT'
    scene = 'obstacle.center_tall_barrier.01' if transfer else SCENE
    lead = MS if transfer else 8*MS
    tick, ros = [BASE], [3*BASE]
    callbacks, requests, polls, failures, ready = [], [], [], [], []
    source_ids = IDS.copy()
    journal = guard.LiveInputs(now=lambda: tick[0])
    settings = {name:True for name in held.HELD_ENTRY_FIELDS}
    node = NS(**settings, fixed_pad_scene=scene, active=True,
              qualified_python_success_path=QUALIFIED, require_scene_handoff=True, settled_transfer_handoff=True,
              arm_timing_events=[dict(step=CARRY_STEPS[1],controller_commanded=True,executed=True)] if transfer else [],
              payload_contact_session=NS(phase=phase, busy=False, expected={}, events=[{'sequence':1}]),
              candidate={'object_in_hand_pose':{}}, held_dispatch_inputs=journal,
              get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])), computation_budget=NS(check=lambda:None),
              create_timer=lambda dt,cb,clock:callbacks.append(cb) or NS(cancel=lambda:None),
              destroy_timer=lambda _:None)

    def send(request):
        entry = NS(available=False,id=len(requests)+1)
        entry.done = lambda: entry.available
        entry.result = lambda: NS(success=True,message=str(entry.id))
        requests.append(entry)
        return entry

    node.late_held_reader_client = NS(service_is_ready=lambda:True, call_async=send, remove_pending_request=lambda _:None)

    def receive(stamp, at):
        message = JointState(name=list(NAMES),position=list(HOME),velocity=[0.]*9)
        message.header.stamp.sec,message.header.stamp.nanosec = divmod(stamp,1_000_000_000)
        journal.joint(message,at)
        node.latest_joint_state = message
        node.latest_joint_state_received_monotonic_s = at/1e9

    def scene_gate(node,row,owner,**kwargs):
        row['scene_endpoint'] = '/move_group/read_scene_origin'
        return NS(close=lambda:None,poll=lambda *args:polls.append(args))

    def decode(text, **kwargs):
        return dict(read_ns=tick[0]-MS, id=int(text),
                    poses=[dict(stamp_ns=ros[0],wall_ns=BASE+14*MS)])

    def coherent(raw,**kwargs):
        if mode=='stale_pose' and raw['id']==2:
            return {'pose_stamp_ns':ros[0]}
        raise IncompleteWindow(recovery.INCOMPLETE)

    monkeypatch.setattr(descent,'time',NS(monotonic=lambda:tick[0]/1e9))
    monkeypatch.setattr(held,'monotonic_ns',lambda:tick[0])
    monkeypatch.setattr(held,'prepare_gc_boundary',lambda _: {})
    monkeypatch.setattr(held,'publishers',lambda _:{'contact':'a'*32,'pose':'b'*32})
    monkeypatch.setattr(held,'calibration_event',lambda *_: {'sequence':1})
    monkeypatch.setattr(held,'SceneAgreement',scene_gate)
    monkeypatch.setattr(held,'decode_receipts',decode)
    monkeypatch.setattr(held,'coherent_snapshot',coherent)
    monkeypatch.setattr(guard,'tail_issuer',lambda _: 'c'*32)
    monkeypatch.setattr(recovery,'source_ids',lambda _:source_ids.copy())

    receive(ros[0]-2*MS, BASE-MS)
    event = dict(step=step,outside_final_trajectory_sha256='only-readback')
    held.capture(node,event,HOME[:7],failures.append,trajectory=object(),ready=lambda *args:ready.append(args))
    row = event['late_held_dispatch']
    assert not requests

    tick[0] = BASE+5*MS
    receive(ros[0]-MS,tick[0]-MS)
    callbacks[0]()
    assert len(requests)==1
    requests[0].available=True
    tick[0] = BASE+14*MS
    callbacks[0]()
    assert row['waiting_for']==recovery.INCOMPLETE and row['raw']['id']==1 and len(row['wire_reads'])==1

    tick[0] = BASE+97*MS
    ros[0] += 3*MS
    rejected_stamp = ros[0]+lead
    receive(rejected_stamp,tick[0]-MS)
    callbacks[0]()
    saved = row[recovery.FIELD]
    assert saved['policy']==(recovery.TRANSFER_POLICY if transfer else recovery.POLICY)
    assert saved['discarded_refusal']['age_ns']==-lead and saved['prior']['raw']['id']==1
    assert row['began_ns']==BASE and not any(k in row for k in recovery.RAW_FIELDS)
    assert len(requests)==1 and not polls and not ready

    tick[0] = BASE+101*MS
    ros[0] = rejected_stamp+MS
    callbacks[0]()
    assert len(requests)==1 and 'replacement' not in saved and not failures

    tick[0] = BASE+(151 if mode=='after_deadline' else 109)*MS
    if mode!='missing':
        if mode=='same_stamp':
            # A later observer clock does not make a rejected message new.
            node.latest_joint_state_received_monotonic_s=(tick[0]-MS)/1e9
        else:
            receive(rejected_stamp+MS,tick[0]-MS)
    if mode=='changed_publisher':
        source_ids['joint']='d'*32
    callbacks[0]()

    if mode in ('new_read','stale_pose'):
        assert row['stable']['stamp_ns']==rejected_stamp+MS and saved['replacement']==row['stable']
        assert len(requests)==2 and len(row['wire_reads'])==1 and not polls and not ready
        requests[1].available=True
        tick[0]=BASE+117*MS
        callbacks[0]()
        assert row['raw']['id']==2 and len(row['wire_reads'])==2
        assert row['wire_reads'][1]['send_ns']>saved['discarded_ns']
        if mode=='stale_pose':
            assert 'after held clock reacquisition' in row['waiting_for']
        assert 'pose_ready' not in row and not polls and not ready
        tick[0]=BASE+151*MS
        callbacks[0]()
    elif mode=='missing':
        assert len(requests)==1 and not failures
        tick[0]=BASE+151*MS
        callbacks[0]()
    else:
        assert len(requests)==1 and 'replacement' not in saved
    assert row['status']=='REFUSED' and row['commands']==0 and len(failures)==1 and not ready and not polls


@pytest.mark.parametrize('fault', ('wrong_scope','first_transfer','late_stage','two_ticks',
                                  'pending_scene','repeat','already_commanded','missing_source'))
def test_later_transfer_reobservation_denies_outside_the_pre_scene_boundary(fault):
    row = dict(step=CARRY_STEPS[2],phase='ATTACHED_TRANSFER',reads=1,wire_reads=[{}],
               scene_reads=[],waiting_for=recovery.INCOMPLETE,commands=0,
               **{name:{} for name in recovery.RAW_FIELDS})
    options = dict(scene='obstacle.center_tall_barrier.01',future=None,decoded=object(),
                   scene_future=None,protected_transfer=True,refusal={'age_ns':-MS})
    assert recovery.proposed(row,**options)==recovery.TRANSFER_POLICY
    if fault=='wrong_scope':
        options['protected_transfer']=False
    elif fault=='first_transfer':
        row['step']=CARRY_STEPS[0]
    elif fault=='late_stage':
        row['phase']='ATTACHED_DESCENT'
    elif fault=='two_ticks':
        options['refusal']['age_ns']=-2*MS
    elif fault=='pending_scene':
        options['scene_future']=object()
    elif fault=='repeat':
        row[recovery.FIELD]={}
    elif fault=='already_commanded':
        row['commands']=1
    else:
        options['scene']=''
    assert recovery.proposed(row,**options) is None
