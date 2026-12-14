from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation import held_clock_reacquisition as recovery
from panda_manipulation import held_dispatch as dispatch, late_held_diagnostic as held
from panda_manipulation import velocity_limited_descent as descent
from panda_manipulation.outside_scene_handoff import MAX_READS, SPACING
from panda_manipulation.start_scene_admission import HOME, NAMES
from sensor_msgs.msg import JointState


MS = 1_000_000
BASE = 1_000 * MS
SCENE = 'obstacle.negative_y_barrier.03'
IDS = {'clock':'b'*32,'joint':'a'*32}


@pytest.mark.parametrize('old_reply_completed', (False,True))
def test_reacquire_discards_pending_scene_then_uses_one_later_read(monkeypatch, old_reply_completed):
    tick, ros = [BASE], [3*BASE]
    callbacks, private_reads, scene_reads, detached, failures, ready = [], [], [], [], [], []
    journal = dispatch.LiveInputs(now=lambda:tick[0])
    settings = {name:True for name in held.HELD_ENTRY_FIELDS}
    node = NS(**settings,fixed_pad_scene=SCENE,active=True,
              payload_contact_session=NS(phase='ATTACHED_TRANSFER',busy=False,expected={},events=[{'sequence':1}]),
              candidate={'object_in_hand_pose':{}},held_dispatch_inputs=journal,
              get_clock=lambda:NS(now=lambda:NS(nanoseconds=ros[0])),computation_budget=NS(check=lambda:None),
              create_timer=lambda dt,cb,clock:callbacks.append(cb) or NS(cancel=lambda:None),
              destroy_timer=lambda _:None)

    def private_send(request):
        entry = NS(available=False,index=len(private_reads)+1)
        entry.done = lambda:entry.available
        entry.result = lambda:NS(success=True,message=str(entry.index))
        private_reads.append(entry)
        return entry

    def scene_send(request):
        entry = NS(request=request,available=old_reply_completed if not scene_reads else False)
        entry.done = lambda:entry.available

        def forbidden_result():
            pytest.fail('discarded or still-pending scene result consumed')

        entry.result = forbidden_result
        scene_reads.append(entry)
        return entry

    node.late_held_reader_client = NS(service_is_ready=lambda:True,call_async=private_send,
                                     remove_pending_request=lambda _:None)
    node.scene_origin_client = NS(srv_name='/move_group/read_scene_origin',service_is_ready=lambda:True,
                                  call_async=scene_send,remove_pending_request=detached.append)

    def receive(stamp, at):
        message=JointState(name=list(NAMES),position=list(HOME),velocity=[0.]*9)
        message.header.stamp.sec,message.header.stamp.nanosec=divmod(stamp,1_000_000_000)
        journal.joint(message,at)
        node.latest_joint_state=message
        node.latest_joint_state_received_monotonic_s=at/1e9

    def decode(text, **kwargs):
        return dict(read_ns=tick[0]-MS,index=int(text),
                    poses=[dict(stamp_ns=ros[0]-MS,wall_ns=tick[0]-2*MS)])

    monkeypatch.setattr(descent,'time',NS(monotonic=lambda:tick[0]/1e9))
    monkeypatch.setattr(held,'monotonic_ns',lambda:tick[0])
    monkeypatch.setattr(held,'prepare_gc_boundary',lambda _: {})
    monkeypatch.setattr(held,'publishers',lambda _:{'contact':'a'*32,'pose':'b'*32})
    monkeypatch.setattr(held,'calibration_event',lambda *_:{'sequence':1})
    monkeypatch.setattr(held,'decode_receipts',decode)
    monkeypatch.setattr(held,'coherent_snapshot',lambda raw,**kwargs:dict(pose_stamp_ns=raw['poses'][0]['stamp_ns']))
    monkeypatch.setattr(dispatch,'tail_issuer',lambda _:'c'*32)
    monkeypatch.setattr(recovery,'source_ids',lambda _:IDS.copy())

    receive(ros[0]-2*MS,BASE-MS)
    event=dict(step=recovery.PENDING_STEP,outside_final_trajectory_sha256='only-readback')
    held.capture(node,event,HOME[:7],failures.append,trajectory=object(),ready=lambda *args:ready.append(args))
    row=event['late_held_dispatch']
    tick[0]=BASE+5*MS
    receive(ros[0]-MS,tick[0]-MS)
    callbacks[0]()
    private_reads[0].available=True

    tick[0]=BASE+85*MS
    ros[0]+=4*MS
    receive(ros[0]-MS,tick[0]-MS)
    callbacks[0]()
    assert len(scene_reads)==1 and row['scene_reads'][0]['status']=='PENDING'
    old=scene_reads[0]

    tick[0]=BASE+89*MS
    ros[0]+=3*MS
    rejected_stamp=ros[0]+MS
    receive(rejected_stamp,tick[0]-MS)
    callbacks[0]()
    recovery_row=row[recovery.FIELD]
    assert recovery_row['policy']==recovery.PENDING_POLICY
    assert recovery_row['discarded_scene_request']['status']=='PENDING'
    assert row['scene_reads']==[] and 'pose_ready' not in row and 'raw' not in row
    assert detached==([] if old_reply_completed else [old]) and not failures and not ready

    tick[0]=BASE+96*MS
    ros[0]=rejected_stamp+2*MS
    receive(rejected_stamp+MS,tick[0]-MS)
    callbacks[0]()
    assert len(private_reads)==2 and len(scene_reads)==1
    private_reads[1].available=True
    tick[0]=BASE+101*MS
    ros[0]+=2*MS
    receive(ros[0]-MS,tick[0]-MS)
    callbacks[0]()
    assert len(scene_reads)==1 and row['pose_ready']==ros[0]-MS and not ready
    assert 'inline_scene_request' not in row

    tick[0]=BASE+109*MS
    ros[0]+=2*MS
    receive(ros[0]-MS,tick[0]-MS)
    callbacks[0]()
    assert len(scene_reads)==2 and len(row['scene_reads'])==1
    assert row['scene_reads'][0]['sent']>=recovery_row['discarded_scene_request']['sent']+SPACING
    assert scene_reads[1].request.minimum_joint_stamp_ns>old.request.minimum_joint_stamp_ns
    assert recovery_row['replacement']['stamp_ns']>rejected_stamp and row['began_ns']==BASE
    assert not ready and not failures
    tick[0]=BASE+151*MS
    callbacks[0]()
    assert row['status']=='REFUSED' and row['commands']==0 and len(failures)==1 and not ready
    assert detached[-1] is scene_reads[1]


def test_pending_request_is_charged_against_original_scene_budget_without_blocking_its_last_reply():
    now=1.105
    row={recovery.FIELD:{'policy':recovery.PENDING_POLICY},'scene_reads':[{}]*(MAX_READS-1)}
    with pytest.raises(ValueError,match='budget includes'):
        recovery.cap_scene_poll(row,NS(future=None,next_at=1.105),now)
    recovery.cap_scene_poll(row,NS(future=object(),next_at=1.105),now)
    recovery.cap_scene_poll(row,NS(future=None,next_at=1.106),now)
    row['scene_reads'].pop()
    recovery.cap_scene_poll(row,NS(future=None,next_at=1.105),now)


def test_pending_recovery_does_not_extend_one_step_policy_to_larger_leads():
    row=dict(step=recovery.PENDING_STEP,phase='ATTACHED_TRANSFER',reads=1,wire_reads=[{}],
             scene_reads=[{'status':'PENDING'}],waiting_for='MoveIt scene agreement',
             pose_ready=1,inline_scene_request={},scene_revision=0,scene_owner_sequence=1,
             **{name:{} for name in recovery.RAW_FIELDS})
    kwargs=dict(scene=SCENE,future=None,decoded=object(),scene_future=object())
    assert recovery.proposed(row,refusal={'age_ns':-MS},**kwargs)==recovery.PENDING_POLICY
    assert recovery.proposed(row,refusal={'age_ns':-8*MS},**kwargs) is None
    preserved=deepcopy(row)
    preserved['accepted']={}
    assert recovery.proposed(preserved,refusal={'age_ns':-MS},**kwargs) is None
