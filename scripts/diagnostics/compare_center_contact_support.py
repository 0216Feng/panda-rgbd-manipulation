"""Compare measured early hand rotation and available finger-contact geometry."""
import argparse
from collections import Counter
from math import dist
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from audit_center_drift_axis import ROOT, capture, carry_contact_window, read, require, rotation, sha
from panda_manipulation.resumable_experiment import atomic


def motion(rows, start_ns, end_ns):
    times=np.array([r['tf_ns'] for r in rows],dtype=np.int64)
    require(all(r['tf_ns']==r['receipt']['ros_ns'] for r in rows) and np.all(np.diff(times)>0),
            'unordered or misaligned acquisition samples')
    times-=times[0]
    require(0<=start_ns<end_ns<=times[-1],'comparison window not covered')
    i=times.searchsorted(start_ns,side='right')-1
    j=times.searchsorted(end_ns)
    ts=times[i:j+1]*1e-9
    require(np.diff(ts).max()<.151,'gap too large for interpolation')
    # Compare the two trajectories at identical offsets without inventing contact observations.
    grid=np.linspace(start_ns*1e-9,end_ns*1e-9,31)
    paths=[]
    for poses in ([r['hand'] for r in rows[i:j+1]], [r['receipt']['pose'] for r in rows[i:j+1]]):
        paths.append(Slerp(ts,Rotation.concatenate([rotation(p) for p in poses]))(grid))
    hand,obj=paths
    hand_delta=np.rad2deg((hand[0].inv()*hand).as_rotvec())
    rel=hand.inv()*obj
    slip=np.rad2deg((rel*rel[0].inv()).as_rotvec())
    return dict(source_samples=int(j-i+1),max_source_gap_ms=float(np.diff(ts).max()*1000),
                hand_y_net_deg=float(hand_delta[-1,1]),hand_y_peak_abs_deg=float(abs(hand_delta[:,1]).max()),
                hand_rotation_net_deg=float(np.linalg.norm(hand_delta[-1])),
                relative_y_net_deg=float(slip[-1,1]),relative_y_peak_abs_deg=float(abs(slip[:,1]).max()))


def patch_counts(packets,lo,hi):
    """Use point separations only; do not assign Gazebo contact positions a world frame."""
    counts={side:Counter() for side in ('left','right')}
    spans={side:[] for side in counts}
    stamps=[]
    for packet in packets:
        data=packet['data']; stamp=data['header']['stamp']
        ns=stamp['sec']*10**9+stamp['nanosec']
        if not lo<=ns<=hi:continue
        stamps.append(ns)
        points={side:[] for side in counts}
        for c in data['contacts']:
            pair=[c[k]['name'] for k in ('collision1','collision2')]
            if 'target_cube::target_link::collision' not in pair:continue
            link=pair[1-pair.index('target_cube::target_link::collision')]
            for side in counts:
                if link.startswith(f'panda::panda_{side}finger::'):
                    for pt in c['positions']:
                        xyz=tuple(pt[k] for k in 'xyz')
                        require(np.all(np.isfinite(xyz)),'invalid contact point')
                        points[side].append(xyz)
        for side,pts in points.items():
            counts[side][len(pts)]+=1
            if pts:spans[side].append(max(dist(a,b) for a in pts for b in pts)*1000)
    if not stamps:return dict(observed=False,packets=0)
    return dict(observed=True,packets=len(stamps),stamp_span_ms=(max(stamps)-min(stamps))*1e-6,
                counts={s:dict(sorted(v.items())) for s,v in counts.items()},
                median_point_span_mm={s:float(np.median(a)) if a else None for s,a in spans.items()})


def compare(case,control,manifest):
    bound=read(manifest)
    out={}
    for label,folder,digest in [('failed',case,bound['result_sha256']),('control',control,bound['control_sha256'])]:
        require(sha(folder/'result.json')==digest,'capture differs from archive')
        result,event=capture(folder)
        rows=event['loaded_transfer_watch']['samples']
        if label=='failed':
            require(event['loaded_transfer_watch']['trigger']['reason']=='drift','missing trigger')
            end=rows[-1]['tf_ns']-rows[0]['tf_ns']
        else:require(result['final_state']=='SUCCESS','missing successful control')
        lo,hi=end-300_000_000,end
        path,=folder.glob('*/carry_contacts.json')
        raw=read(path)
        require(sha(path)==result['carry_contact_observer']['trace_sha256'] and
                not carry_contact_window.readback_errors(raw,result['pipeline_result']),'contact capture not verified')
        win,=[w for w in raw['windows'] if w['goal_uuid']==event['goal_uuid']]
        out[label]=dict(motion=motion(rows,lo,hi),early_motion=motion(rows,0,hi),
                        patches=patch_counts(win['packets'],rows[0]['tf_ns']+lo,rows[0]['tf_ns']+hi),
                        source_result_sha256=digest)
    return dict(policy='common_preflight_center_contact_support_v1',start_ns=lo,end_ns=hi,
                trials=out,controller_commands=0,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('case','control','manifest','output'):p.add_argument('--'+key,type=Path,required=True)
    args=p.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT/'artifacts/runs'):
        p.error('new local output required')
    answer=compare(args.case,args.control,args.manifest)
    atomic(args.output,answer)
    print(answer)
