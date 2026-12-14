"""Independently verify the native post-plan stationary observation, not the physical verdict."""
from math import dist,isfinite
from .attachment_calibration import rotation_distance,MAXIMUM_OBSERVATION_ROTATION_RAD
from .finger_contact_geometry import STOCK,collision_names,task_contact_profile
from .start_scene_admission import NAMES


CONTACT_REFUSAL = 'postplan bilateral-only contact changed during observation'
TARGET = 'target_cube::target_link::collision'
FINGERS = list(collision_names(STOCK))


def check_contact_witness(record,*,contact_profile=STOCK):
    if type(record['contact_witness_schema']) is not int or record['contact_witness_schema'] != 1:
        raise ValueError('unknown contact witness schema')
    frame=record['refusal_contact_frame']
    if record['reason'] != CONTACT_REFUSAL:
        if frame is not None:raise ValueError('loss frame on unrelated terminal')
        return
    if record['accepted'] or not isinstance(frame,dict) or not record['samples']:
        raise ValueError('missing refused contact callback')
    row=record['samples'][-1]
    receipt=frame['received']
    if (type(receipt) not in (float,int) or not isfinite(receipt) or not 0<receipt<=row['contact_received']<=row['checked']<=record['completed']
            or receipt!=row['last_contact_loss'] or type(frame['sequence']) is not int or frame['sequence']<1
            or type(frame['stamp_sec']) is not int or type(frame['stamp_nanosec']) is not int
            or not 0<=frame['stamp_nanosec']<10**9):
        raise ValueError('refusal callback is not bound to the rejected observation')
    pairs,count=frame['pairs'],frame['contact_count']
    if (type(pairs) is not list or type(count) is not int or count<0 or type(frame['pairs_complete']) is not bool
            or not frame['pairs_complete'] or len(pairs)!=count or count>32):
        raise ValueError('incomplete refused contact pair evidence')
    touched=set()
    for pair in pairs:
        if type(pair) is not list or len(pair)!=2 or any(not isinstance(n,str) or not n for n in pair):
            raise ValueError('invalid collision pair')
        a,b=pair
        touched.add(b if a==TARGET else a if b==TARGET else None)
    surfaces=collision_names(contact_profile)
    left,right=(n in touched for n in surfaces)
    foreign=bool(touched-set(surfaces))
    if (frame['left'] is not left or frame['right'] is not right or frame['foreign'] is not foreign
            or (left and right and not foreign) or (receipt<record['started'] and not foreign)):
        raise ValueError('refused contact classification differs from pairs or interval')


def check(record,calibration,*,require_witness=False,contact_profile=STOCK):
    started,end=record['started'],record['completed'];rows=record['samples'];accepted=record['accepted']
    if (record['policy']!='postplan_contact_hold_v1' or record['commands']!=0 or type(accepted)!=bool or
            not all(map(isfinite,(started,end))) or started<calibration['sampled_monotonic_s'] or end<started or len(rows)>64):
        raise ValueError('invalid hold interval or command evidence')
    if require_witness or 'contact_witness_schema' in record or 'refusal_contact_frame' in record:
        check_contact_witness(record,contact_profile=contact_profile)
    if not accepted:
        if not record['reason']:raise ValueError('hold refusal reason missing')
        return
    ref=calibration['feedback']['positions'];pose=calibration['sample'];first=previous=None;admitted=False
    if record['reason'] or not 0<=end-started<=.15:raise ValueError('accepted hold exceeds deadline')
    for row in rows:
        f=row['feedback'];q,v=f['positions'],f['velocities'];p=row['object'];stamp=row['stamp_ns']
        seen=row['checked'];receipt=row['received'];contact=row['contact_received']
        pairs={frozenset(names.split('|')) for names in row['contact_pairs']}
        both=pairs=={frozenset((TARGET,n)) for n in collision_names(contact_profile)}
        if (admitted or not started<=seen<=end or not 0<=seen-receipt<=.15 or not 0<=seen-contact<=.15 or
                not 0<=seen-p['received_monotonic_s']<=.15 or not 0<=row['last_contact_loss']<started or
                not both or row['left'] is not True or row['right'] is not True or type(stamp)!=int or stamp<=0 or
                f['joint_names']!=NAMES or len(q)!=9 or len(v)!=9 or not all(map(isfinite,q+v)) or
                not all(0<=f[k]<=.15 for k in ('header_age_s','receipt_age_s')) or abs(q[7]-q[8])>.001 or
                any(abs(x-.024)>.004 for x in q[7:]) or max(map(abs,v[:7]))>.02 or
                any(abs(x-y)>lim for x,y,lim in zip(q,ref,[.001]*7+[.0001]*2,strict=True)) or
                p['pose']['frame_id']!='world' or p['sequence']<pose['sequence'] or p['received_monotonic_s']<pose['received_monotonic_s'] or
                dist([p['pose']['position'][k] for k in 'xyz'],[pose['pose']['position'][k] for k in 'xyz'])>.002 or
                rotation_distance(p['pose'],pose['pose'])>MAXIMUM_OBSERVATION_ROTATION_RAD):
            raise ValueError('invalid grip, contact, joint or pose observation')
        if previous:
            if stamp<previous['stamp_ns'] or receipt<previous['received'] or seen<previous['checked']:
                raise ValueError('hold sample clock reversed')
            if stamp==previous['stamp_ns']:
                if q!=previous['feedback']['positions'] or v!=previous['feedback']['velocities']:
                    raise ValueError('repeated hold stamp changed')
                continue
        previous=row
        if max(map(abs,v[7:]))>.002 or receipt<started:first=None;continue
        if first is None:first=row;continue
        admitted=(stamp-first['stamp_ns']>=10000000 and receipt>first['received'] and contact>first['contact_received']
                  and contact>=started and p['received_monotonic_s']>=started
                  and p['sequence']>first['object']['sequence'] and p['received_monotonic_s']>first['object']['received_monotonic_s'])
    if not admitted:raise ValueError('two distinct stationary joint/contact/pose observations missing')


def hold_errors(task,*,require_witness=False):
    try:
        rec=task.get('postplan_hold_record')
        if rec is not None:check(rec,task['native_payload_calibration'],require_witness=require_witness,
                                 contact_profile=task_contact_profile(task))
        if task['final_state']=='SUCCESS' or task.get('native_payload_calibration_applied'):
            if not rec or not rec['accepted']:raise ValueError('calibration without verified postplan hold')
            stable,=[e for e in task['execution_events'] if e.get('event')=='native_calibration_stability'
                     and e.get('checkpoint')=='after_suffix_plan']
            if stable['feedback']!=rec['samples'][-1]['feedback'] or stable['observed_monotonic_s']<rec['completed']:
                raise ValueError('applied suffix differs from observed feedback')
        elif rec and not rec['accepted'] and task['reason']!=rec['reason']:
            raise ValueError('hold refusal differs from task reason')
        return []
    except (ValueError,KeyError,TypeError,IndexError) as err:return ['postplan hold: '+str(err)]
