"""Validate publisher-bound held measurements, never authorize a controller command."""
import json
from math import dist, isfinite, radians
import re
from .attachment_calibration import measured_object_pose, rotation_distance
from .geometry import pose_from_dict, relative_pose
from .finger_contact_geometry import STOCK, collision_names
from .postplan_hold import TARGET

SCHEMA='gazebo_held_state_receipts_v1'
COMPACT_SCHEMA='gazebo_held_state_symbols_v1'
DEADLINE_NS=150_000_000
MAX_GAP_NS=50_000_000
TOUCH={frozenset((TARGET,finger)) for finger in collision_names(STOCK)}
MAX_ATTACHMENT_TRANSLATION_M=.002
MAX_ATTACHMENT_ROTATION_RAD=radians(1.)


class IncompleteWindow(ValueError):
    """The bounded read can be retried without discarding any observed loss."""


class ContactContinuityError(ValueError):
    def __init__(self, kind, previous, following):
        sequence=following['sequence']-previous['sequence']
        simulated=following['stamp_ns']-previous['stamp_ns']
        wall=following['wall_ns']-previous['wall_ns']
        self.witness=dict(kind=kind,sequence_delta=sequence,source_delta_ns=simulated,receipt_delta_ns=wall,
                          previous_sequence=previous['sequence'],following_sequence=following['sequence'])
        super().__init__(f'contact discontinuity: {kind} (sequence={sequence}, source={simulated} ns, receipt={wall} ns)')


def require(ok,why):
    if not ok:raise ValueError(why)


def decode_receipts(message, *, compact):
    """Undo the wire dictionary without dropping duplicates or changing any timing field."""
    require(isinstance(message,str) and len(message)<=16*1024**2,'oversized held-state reply')
    raw=json.loads(message)
    require(raw['schema']==(COMPACT_SCHEMA if compact else SCHEMA),'wrong held-state transport schema')
    if not compact:return raw
    values=raw.pop('symbols')
    require(isinstance(values,list) and len(values)<=2*32*512+512+96 and
            all(isinstance(v,str) and len(v)<=256 for v in values) and len(set(values))==len(values),
            'invalid held-state symbol table')
    def expand(key):
        require(type(key) is int and 0<=key<len(values),'invalid held-state symbol index')
        return values[key]
    require(isinstance(raw['contacts'],list) and len(raw['contacts'])<=512 and isinstance(raw['poses'],list)
            and len(raw['poses'])<=32,'oversized compact held history')
    for row in raw['contacts']:
        row['publisher']=expand(row['publisher'])
        require(isinstance(row['pairs'],list) and len(row['pairs'])<=32 and
                all(isinstance(pair,list) and len(pair)==2 for pair in row['pairs']),'invalid compact contact pair')
        row['pairs']=[[expand(k) for k in pair] for pair in row['pairs']]
    for row in raw['poses']:
        for key in ('publisher','frame','child'):
            row[key]=expand(row[key])
    raw['schema']=SCHEMA
    return raw


def identity(row):
    p=row['publisher']
    if (type(p) is not str or not re.fullmatch('[a-f0-9]{32,64}',p) or not p.strip('0') or len(p)%2 or
            type(row['sequence']) is not int or not 0<row['sequence']<2**63):
        raise ValueError('DDS publisher identity or publication sequence unavailable')
    return p


def receipt(row,wall,ros):
    identity(row)
    stamp,received,at=(row[k] for k in ('stamp_ns','received_ros_ns','wall_ns'))
    require(all(type(n) is int and n>0 for n in (stamp,received,at)) and row['valid_stamp'] is True
            and 0<=wall-at<=DEADLINE_NS and 0<=ros-stamp<=DEADLINE_NS
            and 0<=ros-received<=DEADLINE_NS and abs(received-stamp)<=DEADLINE_NS,'stale or future held measurement')


def coherent_snapshot(raw,*,began_ns,read_ns,ros_ns,stable_joint_ns,source_frame,expected_publishers,
                      joint_through_ns=None,contact_profile=STOCK):
    """Return a checked post-stationarity pose, with all received contact pairs accounted for."""
    captured=raw['read_ns']
    require(raw['schema']==SCHEMA and type(captured) is int and 0<began_ns<=captured<=read_ns and
            0<=read_ns-began_ns<=DEADLINE_NS and type(stable_joint_ns) is int and 0<stable_joint_ns<=ros_ns,
            'wrong held observation identity or window')
    require(joint_through_ns is None or type(joint_through_ns) is int and stable_joint_ns<=joint_through_ns<=ros_ns,
            'invalid joint watermark for held observation')
    require(type(raw['contact_dropped_until_ns']) is int and raw['contact_dropped_until_ns']<began_ns and
            type(raw['pose_dropped_until_ns']) is int and raw['pose_dropped_until_ns']<began_ns,
            'held history overflow')
    require(set(expected_publishers)=={'contact','pose'},'unbound held publishers')
    contacts=raw['contacts'];poses=raw['poses']
    require(len(contacts)<=512 and len(poses)<=32,'oversized held history')
    touch=TOUCH if contact_profile==STOCK else {frozenset((TARGET,finger)) for finger in collision_names(contact_profile)}
    check=[r for r in contacts if began_ns<=r['wall_ns']<=captured]
    for r in check:
        receipt(r,read_ns,ros_ns)
        pairs=r['pairs']
        require(r['complete'] is True and identity(r)==expected_publishers['contact']
                and all(type(p) is list and len(p)==2 and all(isinstance(n,str) and n for n in p) for p in pairs)
                and {frozenset(p) for p in pairs}==touch,'non-bilateral, foreign or truncated contact')
    for prev,next_ in zip(check,check[1:]):
        if next_['sequence']!=prev['sequence']+1:
            raise ContactContinuityError('dds_sequence',prev,next_)
        if not 0<next_['stamp_ns']-prev['stamp_ns']<=20_000_000:
            raise ContactContinuityError('simulation_stamp',prev,next_)
        if not 0<next_['wall_ns']-prev['wall_ns']<=MAX_GAP_NS:
            raise ContactContinuityError('monotonic_receipt',prev,next_)
    if len(check)<2:raise IncompleteWindow('no contact coverage after window opened')
    require(0<=check[0]['wall_ns']-began_ns<=MAX_GAP_NS,'first contact too late after window opened')
    pose_rows=[r for r in poses if began_ns<=r['wall_ns']<=captured]
    for r in pose_rows:
        receipt(r,read_ns,ros_ns)
        require(r['frame']==source_frame and r['child']=='target_cube' and
                identity(r)==expected_publishers['pose'],'unexpected pose source or frames')
    for prev,next_ in zip(pose_rows,pose_rows[1:]):
        require(next_['sequence']==prev['sequence']+1 and next_['wall_ns']>prev['wall_ns'] and
                next_['stamp_ns']>prev['stamp_ns'],'pose sequence or time discontinuity')
    new=[r for r in pose_rows if r['stamp_ns']>stable_joint_ns and
         (joint_through_ns is None or r['stamp_ns']<=joint_through_ns)]
    if not new:raise IncompleteWindow('no acquired pose after stationary joint feedback')
    latest=new[-1]
    if check[-1]['stamp_ns']<latest['stamp_ns'] or captured-check[-1]['wall_ns']>MAX_GAP_NS:
        raise IncompleteWindow('no contact coverage to the new pose')
    p,q=latest['xyz'],latest['xyzw']
    require(len(p)==3 and len(q)==4 and all(type(x) in (int,float) and isfinite(x) for x in p+q)
            and abs(sum(x*x for x in q)-1.)<=1e-4,'nonfinite or nonunit payload pose')
    return dict(pose=dict(frame_id='world',position=dict(zip('xyz',p,strict=True)),orientation=dict(zip('xyzw',q,strict=True))),
                pose_stamp_ns=latest['stamp_ns'],pose_publisher=expected_publishers['pose'],
                first_contact_seq=check[0]['sequence'],last_contact_seq=check[-1]['sequence'],contact_count=len(check),
                commands_sent=0)


def attachment_delta(actual,expected):
    require(actual['frame_id']==expected['frame_id']=='panda_hand','wrong held pose frames')
    delta={k:actual['position'][k]-expected['position'][k] for k in 'xyz'}
    translation=dist([0.]*3,delta.values())
    rotation=rotation_distance(actual,expected)
    return dict(actual_in_hand=actual,delta_hand_m=delta,translation_m=translation,rotation_rad=rotation,
                passed=translation<=MAX_ATTACHMENT_TRANSLATION_M and rotation<=MAX_ATTACHMENT_ROTATION_RAD)


def attachment_evidence(snapshot,hand_world,expected):
    require(hand_world['frame_id']==snapshot['pose']['frame_id']=='world','wrong acquired pose frames')
    actual=relative_pose(pose_from_dict(hand_world),pose_from_dict(snapshot['pose']),'panda_hand').as_dict()
    return attachment_delta(actual,expected)


def calibrated_attachment_evidence(snapshot,hand_world,calibration):
    """Evaluate physical drift and model consistency against the original grasp calibration."""
    observed=calibration['observation']
    calibration_hand,base=observed['fk_sampling']['response_poses']
    reference=observed['sample']['pose']
    require(calibration_hand['frame_id']==base['frame_id']==reference['frame_id']==hand_world['frame_id']=='world',
            'wrong original held calibration frames')
    measured_reference=relative_pose(pose_from_dict(calibration_hand),pose_from_dict(reference),'panda_hand').as_dict()
    physical=attachment_evidence(snapshot,hand_world,measured_reference)
    projected=measured_object_pose(calibration['nominal_object_pose'],calibration['reference']['sample']['pose'],
                                   snapshot['pose'],base)
    base_hand=relative_pose(pose_from_dict(base),pose_from_dict(hand_world),'panda_link0')
    local=relative_pose(base_hand,pose_from_dict(projected),'panda_hand').as_dict()
    expected=calibration['measured_object_in_hand_pose']
    model=attachment_delta(local,expected)
    direct=attachment_evidence(snapshot,hand_world,expected)
    return dict(physical=physical,model=model,raw_against_model=direct,passed=physical['passed'] and model['passed'])
