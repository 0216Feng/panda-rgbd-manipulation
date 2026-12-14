"""Replay post-lift finger excursion evidence without changing the physical verdict."""
from bisect import bisect_left
from hashlib import sha256
from math import isfinite
from pathlib import Path

from .lift_load_witness import FINGER_AFTER_NS, FINGER_CHANNELS, FINGER_SCHEMA, decode, require
from .start_scene_admission import NAMES

FINGERS=NAMES[7:]
SPEC=dict(schema=FINGER_SCHEMA,channels=FINGER_CHANNELS,window_after_lift_ns=FINGER_AFTER_NS,
          stationary_speed_m_s=.002,max_neighbor_gap_ns=10_000_000,min_signed_displacement_m=5e-6,
          max_controller_offset_ns=4_000_000,max_contact_offset_ns=2_000_000,commands=False,qualification=False)


def controller(msg):
    names=list(msg.joint_names)
    require(len(names)==2 and set(names)==set(FINGERS),'controller publishes wrong finger inventory')
    def ordered_field(point,field,*,optional=False):
        values=list(getattr(point,field))
        if optional and not values:return None
        require(len(values)==2 and all(map(isfinite,values)), 'missing or invalid controller '+field)
        return [values[names.index(j)] for j in FINGERS]
    return dict(reference_m=ordered_field(msg.reference,'positions'),
                reference_m_s=ordered_field(msg.reference,'velocities',optional=True),
                feedback_m=ordered_field(msg.feedback,'positions'),
                feedback_m_s=ordered_field(msg.feedback,'velocities'),
                output_effort=ordered_field(msg.output,'effort',optional=True))


def nearest(rows, stamps, stamp, max_delta):
    i=bisect_left(stamps,stamp)
    indices=[j for j in (i-1,i) if 0<=j<len(stamps)]
    if not indices:return None
    row=rows[min(indices,key=lambda j:abs(stamps[j]-stamp))]
    return row if abs(row['stamp_ns']-stamp)<=max_delta else None


def excursion(joints,index,finger):
    current=joints[index];stamp=current['stamp_ns'];axis=7+finger
    velocity=current['v'][axis]
    interval=[]
    for first,last in ((index-1,index),(index,index+1)):
        if first<0 or last>=len(joints):continue
        a,b=joints[first],joints[last];ns=b['stamp_ns']-a['stamp_ns']
        if not 0<ns<=SPEC['max_neighbor_gap_ns'] or b['seq']!=a['seq']+1:continue
        travel=b['q'][axis]-a['q'][axis]
        interval.append(dict(start_ns=a['stamp_ns'],end_ns=b['stamp_ns'],travel_m=travel,mean_speed_m_s=travel/(ns/1e9)))
    support=any(v['travel_m']*velocity>0 and abs(v['travel_m'])>=SPEC['min_signed_displacement_m']
                and abs(v['mean_speed_m_s'])>SPEC['stationary_speed_m_s'] for v in interval)
    if support:status='position_supported'
    elif len(interval)==2 and all(abs(v['travel_m'])<SPEC['min_signed_displacement_m']
                                  and abs(v['mean_speed_m_s'])<=SPEC['stationary_speed_m_s'] for v in interval):
        status='velocity_only_in_sampled_window'
    else:status='unresolved_between_samples'
    return dict(stamp_ns=stamp,joint=FINGERS[finger],velocity_m_s=velocity,position_m=current['q'][axis],
                adjacent_intervals=interval,classification=status)


def requested_refusals(task):
    rows=[]
    for event in task['arm_timing_events']:
        if event['step']!='cartesian_pre_place_transfer_stage_1_of_4':continue
        held=event.get('late_held_dispatch') or {}
        for name,w in [('reacquisition',(held.get('restart') or {}).get('moving')),
                       ('terminal',held.get('last_joint_refusal'))]:
            if w and w.get('joint') in FINGERS:
                velocity=w['velocity'] if name=='terminal' else w['velocities'][NAMES.index(w['joint'])]
                rows.append(dict(role=name,stamp_ns=w['stamp_ns'],joint=w['joint'],velocity_m_s=velocity))
    return rows


def replay(path,task):
    path=Path(path)
    (joints,contacts,jtc,markers),footer=decode(path,controller=controller)
    lift,=[e for e in task['arm_action_deadline_events'] if e['stage']=='cartesian_lift']
    end,=[r for r in markers if (r['marker'].get('step'),r['marker'].get('mode'))==('cartesian_lift','executed')]
    require(footer['terminal_state']==task['final_state'] and lift['transport_attempted'] and lift['outcome']=='SUCCESS'
            and footer['trigger_ns']==end['wall_ns'] and abs(end['wall_ns']/1e9-lift['completed_monotonic_s'])<=.15,
            'finger hold trace does not bracket the verified lift terminal')
    sent=[e for e in task['arm_action_deadline_events'] if e['stage'].startswith('cartesian_pre_place_transfer_stage_')
          and e['transport_attempted']]
    stop=min([footer['captured_until_ns'],footer['terminal_ns'],*[round(e['sent_monotonic_s']*1e9) for e in sent]])
    require(stop>end['wall_ns'],'post-lift stationary window is unavailable')
    stamps=[j['stamp_ns'] for j in jtc]
    touch_stamps=[j['stamp_ns'] for j in contacts]
    before_send=[r for r in joints if r['wall_ns']<=stop]
    half=[(i,r) for i,r in enumerate(before_send) if r['wall_ns']>=end['wall_ns']]
    require(half,'no joint feedback in the post-lift stationary window')
    qualified=[]
    for i,row in half:
        for axis in range(2):
            if abs(row['v'][axis+7])<=SPEC['stationary_speed_m_s']:continue
            event=excursion(before_send,i,axis)
            c=nearest(jtc,stamps,row['stamp_ns'],SPEC['max_controller_offset_ns'])
            d=nearest(contacts,touch_stamps,row['stamp_ns'],SPEC['max_contact_offset_ns'])
            event['controller']=c
            event['contact']=dict(stamp_ns=d['stamp_ns'],**d['force']) if d else None
            qualified.append(event)
    bind=[]
    for target in requested_refusals(task):
        matches=[row for row in qualified if row['stamp_ns']==target['stamp_ns'] and row['joint']==target['joint']]
        require(not matches or len(matches)==1 and abs(matches[0]['velocity_m_s']-target['velocity_m_s'])<1e-12,
                'independent joint velocity disagrees with the task refusal')
        bind.append(dict(**target,observed=matches[0] if matches else None))
    settings=[r for r in jtc if end['wall_ns']<=r['wall_ns']<=stop]
    reference_ranges=[[min(r['reference_m'][i] for r in settings),max(r['reference_m'][i] for r in settings)] for i in range(2)] if settings else None
    counts={name:sum(q['classification']==name for q in qualified) for name in
            ('position_supported','velocity_only_in_sampled_window','unresolved_between_samples')}
    result=dict(schema=FINGER_SCHEMA,trace_sha256=sha256(path.read_bytes()).hexdigest(),
        window_ns=stop-end['wall_ns'],joint_samples=len(half),controller_samples=len(settings),
        native_missing_sequences=[sum(b['seq']-a['seq']-1 for a,b in zip(rows,rows[1:])) for rows in (joints,contacts,jtc,markers)],
        reference_position_m=reference_ranges,peak_speed_m_s=[max(abs(r['v'][i+7]) for _,r in half) for i in range(2)],
        classification_counts=counts,refusals=bind,independent_sensor_claim=False,causal_claim=False,formal_slots=0)
    return result,qualified
