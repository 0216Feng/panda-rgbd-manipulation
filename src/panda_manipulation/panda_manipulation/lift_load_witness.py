"""Source-clock replay of a bounded, passive Gazebo lift recording."""
from bisect import bisect_left, bisect_right
from hashlib import sha256
import json
from math import degrees, dist, isfinite
from pathlib import Path
from statistics import median

from .attachment_calibration import event_errors, rotation_distance
from .finger_contact_geometry import STOCK, collision_names, task_contact_profile
from .geometry import compose_pose, pose_from_dict, relative_pose
from .postplan_hold import TARGET
from .start_scene_admission import NAMES

CHANNELS = [['/joint_states','sensor_msgs/msg/JointState'],['/gazebo/target_cube/contacts','ros_gz_interfaces/msg/Contacts'],
            ['/gazebo/target_pose_acquired','geometry_msgs/msg/TransformStamped'],['/pick_demo_state','std_msgs/msg/String']]
SPEC = dict(schema='lift_native_cdr_v2', channels=CHANNELS, before_ns=500_000_000, limit_ns=16_000_000_000,
            after_ns=350_000_000, maximum_rows=16384, maximum_bytes=48*1024**2,
            max_joint_bracket_ns=20_000_000, max_contact_offset_ns=2_000_000, minimum_pair_fraction=.9,
            threshold_deg=1., controller_commanded=False, qualification=False,
            deferred_until_pipeline_terminal=True, file_spool='linux_tmp')
STEP = 'cartesian_lift'
FINGER_SCHEMA = 'finger_hold_native_cdr_v1'
FINGER_CHANNELS = [*CHANNELS[:2],['/panda_hand_controller/controller_state','control_msgs/msg/JointTrajectoryControllerState'],CHANNELS[3]]
FINGER_AFTER_NS = 1_400_000_000
CARRY_SCHEMA = 'first_carry_native_cdr_v1'
CARRY_CHANNELS = [*CHANNELS,FINGER_CHANNELS[2]]


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def xyz(v):
    return [v.x,v.y,v.z]


def stamp(msg):
    s = msg.header.stamp
    require(s.sec >= 0 and 0 <= s.nanosec < 1_000_000_000, 'invalid source header')
    return s.sec*1_000_000_000+s.nanosec


def pose(v, frame):
    require(len(v)==7 and all(map(isfinite,v)) and abs(sum(q*q for q in v[3:])-1.)<=1e-5,'invalid source pose')
    return dict(frame_id=frame,position=dict(zip('xyz',v[:3])),orientation=dict(zip('xyzw',v[3:])))


def forces(message, *, contact_profile=STOCK):
    left, right = collision_names(contact_profile)
    fingers = {f:dict(n=0,points=[],total=0.,valid=True,names=set(),frames=set()) for f in (left, right)}
    foreign = set()
    for c in message.contacts:
        ordered = (c.collision1.name,c.collision2.name)
        if ordered.count(TARGET)!=1:
            foreign.add('|'.join(ordered));continue
        target = ordered.index(TARGET)
        name = ordered[1-target]
        if name not in fingers:
            foreign.add(name);continue
        row = fingers[name];row['n'] += 1
        points = [xyz(p) for p in c.positions]
        values = []
        for w in c.wrenches:
            side = w.body_1_wrench if target==0 else w.body_2_wrench
            body = w.body_1_name if target==0 else w.body_2_name
            row['names'].add(body.data);row['frames'].add(w.header.frame_id)
            values.append(xyz(side.force))
        if (not points or len(points)!=len(values) or not all(isfinite(x) for p in points+values for x in p)):
            row['valid'] = False;continue
        row['points'].extend(points)
        row['total'] += sum(dist(f,(0.,0.,0.)) for f in values)
    make = lambda q: (dict(point_count=len(q['points']),point_force_magnitude_n=q['total'],
             centroid_reported=[sum(p[i] for p in q['points'])/len(q['points']) for i in range(3)])
             if q['valid'] and q['points'] else None)
    return dict(bilateral=all(q['n'] for q in fingers.values()) and not foreign,
                left=make(fingers[left]),right=make(fingers[right]),foreign=sorted(foreign),
                wrench_frames=sorted({f for q in fingers.values() for f in q['frames']}),
                target_body_names=sorted({n for q in fingers.values() for n in q['names']}))


def publication_order(records, *, equal_channels=(), duplicates=None):
    backwards=[]
    for k,rows in enumerate(records):
        for a,b in zip(rows,rows[1:]):
            same=k!=3 and b['stamp_ns']==a['stamp_ns']
            require(b['seq']>a['seq'] and (k==3 or b['stamp_ns']>a['stamp_ns'] or same and k in equal_channels),
                    'simulation acquisition stamp or DDS sequence regressed')
            if same and duplicates is not None:
                duplicates.append(dict(channel=k,stamp_ns=b['stamp_ns'],first_sequence=a['seq'],second_sequence=b['seq']))
            if b['publish_ns']<a['publish_ns']:
                # DDS system-clock timestamps are provenance, not the alignment clock.
                backwards.append(dict(channel=k,receipt_ns=b['wall_ns'],simulation_ns=b.get('stamp_ns'),
                                      source_system_delta_ns=b['publish_ns']-a['publish_ns']))
    return backwards


def decode(path, *, controller=None, carry=False, quarantine_same_stamp=False, contact_profile=STOCK):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    require(path.stat().st_size <= 2*SPEC['maximum_bytes']+8*1024**2,'oversized lift receipt')
    require(not carry or controller is not None,'carry trace needs controller-state decoder')
    require(not quarantine_same_stamp or carry,'source timestamp quarantine is only for offline carry diagnosis')
    finger = controller is not None and not carry
    channels = CARRY_CHANNELS if carry else FINGER_CHANNELS if finger else CHANNELS
    schemas = (CARRY_SCHEMA,) if carry else (FINGER_SCHEMA,) if finger else ('lift_native_cdr_v1',SPEC['schema'])
    classes = [get_message(t) for _,t in channels]
    records = [[] for _ in channels];gids = [set() for _ in channels]
    count = size = last = 0; footer = None
    with path.open(encoding='ascii') as src:
        header=json.loads(src.readline());schema=header.get('schema')
        require(header==dict(schema=schema,channels=channels) and schema in schemas,
                'wrong lift header')
        for line in src:
            raw = json.loads(line)
            require(footer is None,'trailing records after lift seal')
            if 'rows' in raw:
                footer = raw;continue
            k,wall,seq,gid,ros,source = (raw[key] for key in ('k','wall','seq','gid','ros','source_ns'))
            require(type(k) is int and 0<=k<len(channels) and type(wall) is int and wall>=last and wall>0
                    and type(ros) is int and ros>0 and type(seq) is int and 0<seq<2**63 and type(source) is int and source>0
                    and isinstance(gid,str) and len(gid)>=32 and any(bytes.fromhex(gid)),'bad publisher receipt')
            payload = bytes.fromhex(raw['cdr']);count+=1;size+=len(payload);last=wall;gids[k].add(gid)
            require(count<=SPEC['maximum_rows'] and size<=SPEC['maximum_bytes'],'lift receipt exceeds declared bounds')
            msg = deserialize_message(payload,classes[k])
            row = dict(wall_ns=wall,ros_receipt_ns=ros,seq=seq,publish_ns=source)
            if k==3:
                row['marker'] = json.loads(msg.data)
            else:
                row['stamp_ns'] = stamp(msg)
                require(0<row['stamp_ns'] and abs(ros-row['stamp_ns'])<=150_000_000,'stamp outside measured simulation window')
                if k==0:
                    require(len(msg.name)==len(msg.position)==len(msg.velocity)==9 and set(msg.name)==set(NAMES),'incomplete joint state')
                    row.update(q=[msg.position[msg.name.index(n)] for n in NAMES],v=[msg.velocity[msg.name.index(n)] for n in NAMES])
                    require(all(map(isfinite,row['q']+row['v'])),'invalid joint sample')
                elif k==1:
                    row['force'] = forces(msg, contact_profile=contact_profile)
                elif controller and (finger or k==4):
                    row.update(controller(msg))
                else:
                    require(msg.header.frame_id=='panda_table' and msg.child_frame_id=='target_cube','wrong Gazebo acquisition frame')
                    t,q = msg.transform.translation,msg.transform.rotation
                    row['pose'] = pose([*xyz(t),q.x,q.y,q.z,q.w],'world')
            records[k].append(row)
    after = FINGER_AFTER_NS if finger else SPEC['after_ns']
    require(footer is not None and footer['rows']==count and footer['bytes']==size and footer['last_overflow_ns']==0
            and 0<footer['trigger_ns']<=footer['end_ns'] and (footer['trigger_ns']==footer['end_ns'])==finger
            and footer['end_ns']-footer['trigger_ns']+after<=SPEC['limit_ns']
            and footer['captured_until_ns']>=footer['end_ns']+after and last<=footer['captured_until_ns'],
            'unsealed, truncated or capacity-limited lift window')
    require(all(len(x)==1 for x in gids),'multiple or missing publishers in captured lift')
    if schema != 'lift_native_cdr_v1':
        require(footer['terminal_ns']>footer['end_ns'] and footer['terminal_state'] in ('SUCCESS','FAILED')
                and footer['flush_start_ns']>=max(footer['terminal_ns'],footer['captured_until_ns']),
                'lift recording was flushed without a terminal or still capturing')
    footer['schema']=schema
    duplicates=[]
    footer['dds_system_clock_regressions']=publication_order(records,
        equal_channels=(0,4) if quarantine_same_stamp else (),duplicates=duplicates)
    footer['quarantined_same_stamp']=duplicates
    return records, footer


def align(joints,contacts,poses,fk,base,reference,*,excluded_joint_stamps=()):
    jst = [j['stamp_ns'] for j in joints]; cst = [c['stamp_ns'] for c in contacts]
    previous = None; aligned = []
    for sample in poses:
        at = sample['stamp_ns']; idx = bisect_right(jst,at); ci = bisect_left(cst,at)
        if idx==0 or idx==len(jst) or not cst or jst[idx]-jst[idx-1]>SPEC['max_joint_bracket_ns']:
            continue
        if any(jst[idx-1]<=bad<=jst[idx] for bad in excluded_joint_stamps):
            continue
        near = min((k for k in (ci-1,ci) if 0<=k<len(cst)),key=lambda k:abs(cst[k]-at))
        if abs(cst[near]-at)>SPEC['max_contact_offset_ns']:
            continue
        a,b=joints[idx-1],joints[idx];u=(at-a['stamp_ns'])/(b['stamp_ns']-a['stamp_ns'])
        q=[x+u*(y-x) for x,y in zip(a['q'],b['q'],strict=True)]
        v=[x+u*(y-x) for x,y in zip(a['v'],b['v'],strict=True)]
        hand=compose_pose(base,pose_from_dict(pose(fk.pose(q[:7]),'panda_link0')),'world').as_dict()
        world=sample['pose'];local=relative_pose(pose_from_dict(hand),pose_from_dict(world),'panda_hand').as_dict()
        row=dict(stamp_ns=at,joint_before_ns=a['stamp_ns'],joint_after_ns=b['stamp_ns'],contact_ns=cst[near],
                 relative_deg=degrees(rotation_distance(local,reference)),finger_position_m=q[7:],finger_speed_m_s=v[7:],
                 force=contacts[near]['force'],object_world=world,hand_world=hand)
        if previous:
            row['pose_gap_ns']=at-previous['stamp_ns']
        previous=row;aligned.append(row)
    return aligned


def classify(rows, lift_end):
    cutoff=SPEC['threshold_deg']
    during=[r for r in rows if r['phase']=='during']
    tail=[r for r in rows if lift_end<=r['stamp_ns']<=lift_end+150_000_000]
    crossed=next((r for r in during if r['relative_deg']>cutoff),None)
    if not during or len(tail)<3 or not all(r['force']['bilateral'] for r in tail):
        state='incomplete'
    elif crossed is None:
        state='no_crossing_during_lift'
    elif all(r['relative_deg']>cutoff for r in tail):
        state='persistent_at_lift_end'
    elif all(r['relative_deg']<=cutoff for r in tail):
        state='transient_above_limit'
    else:
        state='mixed_above_limit_after_lift'
    return state,crossed,tail


def replay(path,task,world):
    from .admission_model import installed_descriptions, model_hashes, verify_model, verify_fk
    from panda_manipulation_cpp.endpoint_fk import EndpointFk

    contact_profile=task_contact_profile(task)
    path=Path(path);data,footer=decode(path,contact_profile=contact_profile)
    if footer['schema']==SPEC['schema']:
        require(footer['terminal_state']==task['final_state'],'lift recorder and collector terminal verdict differ')
    native_joints,contacts,poses,markers=data
    arm,=[a for a in task['arm_action_deadline_events'] if a['stage']==STEP]
    markers=[m for m in markers if m['marker']['step']==STEP and m['marker']['mode'] in ('executing','executed')]
    require(len(markers)==2 and [m['marker']['mode'] for m in markers]==['executing','executed']
            and [m['wall_ns'] for m in markers]==[footer['trigger_ns'],footer['end_ns']]
            and arm['transport_attempted'] and arm['outcome']=='SUCCESS' and len(arm['goal_uuid'])==16,
            'lift markers do not identify one executed controller action')
    require(abs(markers[0]['wall_ns']/1e9-arm['sent_monotonic_s'])<=.15
            and abs(markers[1]['wall_ns']/1e9-arm['completed_monotonic_s'])<=.15,'lift markers not tied to action lifecycle')
    urdf,srdf=installed_descriptions(task['finger_contact_profile']);admission=task['start_scene_admission']
    verify_model(admission,model_hashes(urdf,srdf,world));fk=EndpointFk(urdf);verify_fk(admission,urdf,fk)
    event,=[e for e in task['payload_contact_events'] if 'calibration' in e]
    require(not event_errors(event),'invalid probe attachment reference')
    original=event['calibration']['observation'];hand,base=original['fk_sampling']['response_poses']
    measured=original['sample']['pose'];ref=relative_pose(pose_from_dict(hand),pose_from_dict(measured),'panda_hand').as_dict()
    start,end=[m['ros_receipt_ns'] for m in markers]
    begin=start-150_000_000;finish=end+150_000_000
    eligible=[p for p in poses if begin<=p['stamp_ns']<=finish]
    rows=align(native_joints,contacts,eligible,fk,pose_from_dict(base),ref)
    require(eligible and len(rows)>=len(eligible)*SPEC['minimum_pair_fraction'],'joint/pose/contact pairing coverage below limit')
    for row in rows:
        at=row['stamp_ns'];row['phase']='before' if at<start else ('during' if at<end else 'after')
    state,crossed,tail=classify(rows,end)
    peak=max(rows,key=lambda r:r['relative_deg'])
    complete=[r for r in rows if r['force']['bilateral'] and r['force']['left'] is not None and r['force']['right'] is not None]
    comparison={}
    if crossed:
        onset=crossed['stamp_ns']
        for label,lo,hi in [('baseline',onset-150_000_000,onset),('onset',onset,onset+150_000_000)]:
            window=[r for r in complete if lo<=r['stamp_ns']<hi]
            values=[[r['force'][f]['point_force_magnitude_n'] for f in ('left','right')] for r in window]
            comparison[label]=dict(samples=len(values),median_point_force_magnitude_n=[median(v[i] for v in values) for i in (0,1)] if values else None)
    return dict(classification=state,trace_sha256=sha256(path.read_bytes()).hexdigest(),paired=len(rows),eligible=len(eligible),
                counts=[len(x) for x in data],complete_paired_force_samples=len(complete),
                native_missing_sequences=[sum(b['seq']-a['seq']-1 for a,b in zip(x,x[1:])) for x in data],
                dds_system_clock_regressions=footer['dds_system_clock_regressions'],
                flush_after_terminal=footer['schema']==SPEC['schema'],
                maximum_joint_bracket_ns=max(r['joint_after_ns']-r['joint_before_ns'] for r in rows),
                maximum_contact_offset_ns=max(abs(r['contact_ns']-r['stamp_ns']) for r in rows),
                first_crossing=crossed,peak=peak,late_angles_deg=[r['relative_deg'] for r in tail],comparison=comparison,
                shared_clock_interpolation=True,contact_wrenches_assumed_world_frame=False,causal_claim=False,qualification=False),rows
