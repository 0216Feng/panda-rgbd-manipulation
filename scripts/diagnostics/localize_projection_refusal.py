"""Offline only: localize one bound refusal without returning a relaxed trajectory."""
import argparse
from hashlib import sha256
import json
from math import factorial
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.optimize import linprog
import yaml
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import RobotTrajectory
from panda_manipulation import transfer_spline_projection_worker as worker
from panda_manipulation.projection_refusal import decode,replay,PREFIX,selected_event
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_arm_timing import trajectory_digest


def necessary_rates(times,q,caps):
    """Order-k divided differences times k! bound the required peak derivative from below."""
    t=(np.asarray(times,dtype=np.int64)-times[0])*1e-9
    values=np.array(q,dtype=float)
    if len(t)<4 or not np.all(np.diff(t)>0) or not np.isfinite(values).all():
        raise ValueError('ordered finite knots required')
    out={}
    for k,name in enumerate(('velocity','acceleration','jerk'),1):
        values=np.diff(values)/(t[k:]-t[:-k])
        absolute=abs(values)*factorial(k)
        i=int(absolute.argmax());cap=float(caps[k-1])
        out[name]=dict(knots=[i,i+k],minimum_peak=float(absolute[i]),configured_cap=cap,
                       ratio=float(absolute[i]/cap))
    return out


def build_problem(path,dt,geometry,index,caps):
    class Captured(Exception): pass
    saved={}
    def grab(cost,**kw):
        saved.update(cost=cost,matrix=kw['A_ub'].tocsr(),rhs=kw['b_ub'],bounds=kw['bounds'])
        raise Captured
    try:
        with patch.object(worker,'linprog',grab):
            worker.solve_joint(path,dt,geometry,index,*caps,1)
    except Captured:pass
    n=len(dt)+1;labels=[];positions=[]
    for label,controls in [('geometry',6),('velocity',10),('acceleration',8),('jerk',6)]:
        for _ in range(2):
            labels.extend([label]*((n-1)*controls));positions.extend(np.repeat(np.arange(n-1),controls))
    for _ in range(2):
        labels.extend(['change']*(2*n));positions.extend(np.repeat(np.arange(n),2))
    if saved['matrix'].shape!=(len(labels),2*n+1):raise ValueError('solver row layout changed')
    saved.update(labels=np.array(labels),positions=np.array(positions))
    return saved


def feasible(p,start,end,omit=None):
    # Keep global endpoint bounds. The change rows apply to both ends of each retained segment.
    loc=p['positions'];labels=p['labels']
    mask=(loc>=start)&((loc<end)|((labels=='change')&(loc==end)))
    if omit is not None:mask &= labels!=omit
    m=p['matrix'][mask]
    used=np.unique(m.indices)
    if not len(used):return bool(np.all(p['rhs'][mask]>=0))
    ans=linprog(p['cost'][used],A_ub=m[:,used],b_ub=p['rhs'][mask],
                bounds=[p['bounds'][i] for i in used],method='highs',options={'time_limit':4.})
    if ans.status not in (0,2):raise ValueError('indeterminate solver status: '+ans.message)
    return ans.status==0


def conflict(problem,segments):
    if feasible(problem,0,segments):raise ValueError('original joint did not reproduce infeasibility')
    low,high=0,segments
    while high-low>1:
        mid=(high+low)//2
        if feasible(problem,0,mid):low=mid
        else:high=mid
    end=high
    low,high=0,end
    while high-low>1:
        mid=(high+low)//2
        if feasible(problem,mid,end):high=mid
        else:low=mid
    start=low
    if (feasible(problem,start,end) or end-start>1 and
            (not feasible(problem,start+1,end) or not feasible(problem,start,end-1))):
        raise ValueError('local conflict did not replay')
    return dict(knot_interval=[start,end],feasible_if_omitted={key:feasible(problem,start,end,key)
                for key in ('geometry','velocity','acceleration','jerk','change')})


def inspect(event):
    reason=replay(event)
    return analyze_trajectory(deserialize_message(decode(event),RobotTrajectory),reason)


def analyze_trajectory(original,reason):
    attempts=json.loads(reason[len(PREFIX):])
    if [r['stretch_milli'] for r in attempts]!=list(worker.STRETCH_PROFILES_MILLI):
        raise ValueError('unexpected refusal schedule')
    seed=worker.calibrated_rest_seed(original)[0]
    original_path,original_times=worker.trajectory_inputs(original,check_initial_velocity=False)
    geometry=worker.reference_controls(original_path,original_times)
    cfg=Path(worker.get_package_share_directory('moveit_resources_panda_moveit_config'))/'config/joint_limits.yaml'
    limits=yaml.safe_load(cfg.read_text())['joint_limits']
    rows=[]
    for attempt in attempts:
        name=attempt['infeasible_joint'];index=worker.ARM.index(name)
        caps=np.array([limits[name][k] for k in ('max_velocity','max_acceleration','max_jerk')])*[.03,.03,1.]
        path,times=worker.trajectory_inputs(worker.initial_timing(seed,attempt['stretch_milli']/1000))
        q=[p.positions[index] for p in path.points]
        row=dict(**attempt,necessary_rates=necessary_rates(times,q,caps))
        if attempt==attempts[-1]:
            info=conflict(build_problem(path,np.diff(times)*1e-9,geometry,index,caps),len(times)-1)
            a,b=info['knot_interval']
            info.update(time_interval_ns=[times[a],times[b]],positions_rad=q[a:b+1])
            row['local_conflict']=info
        rows.append(row)
    return dict(original_reason=reason,reference_sha256=trajectory_digest(original),profiles=rows,
                controller_commands=0,release_qualification=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--timing-sequence',type=int)
    args=parser.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(Path.cwd()/'artifacts/runs'):
        parser.error('new local run output required')
    raw=(args.capture/'result.json').read_bytes();result=json.loads(raw)
    event=selected_event(result,args.timing_sequence)
    report=dict(result_sha256=sha256(raw).hexdigest(),**inspect(event))
    atomic(args.output,report)
    print(json.dumps(report))
