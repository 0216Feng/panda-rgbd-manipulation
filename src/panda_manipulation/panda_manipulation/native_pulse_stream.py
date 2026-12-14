"""Decode the original CDR and per-message RMW receipts. A graph query is not a publisher receipt."""
import json
from pathlib import Path
from .passive_joint_window import Capture
from .pulse_settling_window import extract,score

CHANNELS=[['/joint_states','sensor_msgs/msg/JointState'],['/gazebo/target_cube/contacts','ros_gz_interfaces/msg/Contacts'],
          ['/gazebo/target_pose','geometry_msgs/msg/Pose'],['/physical_disturbance_event','std_msgs/msg/String']]


def require(ok,why):
    if not ok:raise ValueError(why)


def decode(path):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    path=Path(path)
    require(path.stat().st_size<=72*1024**2,'oversized receipt file')
    classes=[get_message(t) for _,t in CHANNELS]
    c=Capture();poses=[];events=[];ids=[set() for _ in classes];count=size=last=0;end=None
    with path.open(encoding='ascii') as src:
        require(json.loads(next(src))==dict(schema='pulse_native_cdr_v1',channels=CHANNELS),'wrong header')
        for line in src:
            row=json.loads(line)
            require(end is None,'trailing data after receipt')
            if 'rows' in row:end=row;continue
            k=row['k'];wall=row['wall'];gid=row['gid'];seq=row['seq']
            require(type(k) is int and 0<=k<4 and type(wall) is int and wall>=last and wall>0,'invalid channel or clock')
            require(isinstance(gid,str) and len(gid)>=32 and len(gid)%2==0 and any(bytes.fromhex(gid))
                    and type(seq) is int and 0<seq<2**63,'publisher identity or sequence not provided by RMW')
            ids[k].add(gid);last=wall;count+=1
            payload=bytes.fromhex(row['cdr']);size+=len(payload)
            require(count<=8192 and size<=32*1024**2,'native memory bound exceeded')
            msg=deserialize_message(payload,classes[k])
            if k<2:
                c.add(('joint','contact')[k],msg,dict(publication_sequence_number=seq,publisher_gid=bytes.fromhex(gid)),wall,row['ros'])
                (c.joints if k==0 else c.contacts)[-1]['source_ns']=row['source_ns']
            elif k==2:
                p,q=msg.position,msg.orientation
                poses.append(dict(wall=wall,ros=row['ros'],gid=gid,seq=seq,source_ns=row['source_ns'],
                                  xyz=[p.x,p.y,p.z],xyzw=[q.x,q.y,q.z,q.w]))
            else:events.append(dict(wall=wall,seq=seq,gid=gid,data=json.loads(msg.data)))
    require(end is not None and end['rows']==count and end['bytes']==size and events and
            end['trigger_ns']==events[0]['wall'] and end['last_overflow_ns']<end['trigger_ns']-250_000_000,
            'unsealed, incomplete or overflowed native capture')
    return c,poses,events,ids


def replay(path,task,pulse):
    c,poses,events,ids=decode(path)
    require(all(len(s)==1 for s in ids),'ambiguous or absent publisher on a capture channel')
    require([e['data'] for e in events]==pulse['events'],'native pulse CDR differs from producer log')
    require(all(b['seq']==a['seq']+1 for a,b in zip(events,events[1:])),'pulse event sequence gap')
    raw=extract(c,poses,task);result=score(raw,task,pulse)
    stable=result.get('stable_after_ms')
    if stable is not None:
        start,end=result['clear_ns'],result['end_ns']
        at=start+round(stable*1e6)
        joint,=[r for r in raw['joints'] if r['wall']==at]
        nearby=[r for r in poses if start<=r['wall']<=end]
        require(joint['source_ns']>0 and all(p['source_ns']>0 for p in nearby) and
                all(b['seq']==a['seq']+1 and b['source_ns']>=a['source_ns'] for a,b in zip(nearby,nearby[1:])),
                'pose publication order unavailable')
        result['post_stable_pose_receipts']=sum(p['wall']>at for p in nearby)
        result['post_stable_pose_publications']=sum(p['wall']>at and p['source_ns']>joint['source_ns'] for p in nearby)
    return raw,result
