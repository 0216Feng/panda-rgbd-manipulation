"""Propose a branch-continuous loaded transfer and descent; no collision check or dispatch."""
from math import ceil

import numpy as np
from scipy.spatial.transform import Rotation,Slerp


def section(fk,initial,goal,last_wrist,lo,hi,*,calibrated=False):
    from panda_manipulation_cpp.endpoint_fk import hand_solutions
    q=np.asarray(initial,dtype=float);target=np.asarray(goal,dtype=float)
    low=np.asarray(lo);high=np.asarray(hi)
    if (any(v.shape!=(7,) for v in (q,target,low,high)) or
            not np.isfinite([*q,*target,*low,*high,last_wrist]).all() or np.any(low>=high) or
            np.any(q<low) or np.any(q>high) or not low[6]<=last_wrist<=high[6] or abs(np.linalg.norm(target[3:])-1)>1e-6):
        raise ValueError('invalid bound, start or hand target for outside continuation')
    start=np.asarray(fk.pose(q));length=np.linalg.norm(target[:3]-start[:3])
    if not .001<=length<=.5:raise ValueError('unexpected section length')
    interp=Slerp([0.,1.],Rotation.from_quat([start[3:],target[3:]]))
    # No rotational detour: the intended upright carry has essentially constant orientation.
    if (interp(0.).inv()*interp(1.)).magnitude()>(np.deg2rad(30.) if calibrated else 1e-4):
        raise ValueError('section requires a change of hand attitude')
    ts=np.linspace(0.,1.,ceil(length/.001)+1);qs=[q.copy()];wrists=np.linspace(q[6],last_wrist,len(ts))
    for t,quat,wrist in zip(ts[1:],interp(ts[1:]).as_quat(),wrists[1:],strict=True):
        p=np.r_[start[:3]+t*(target[:3]-start[:3]),quat]
        branches=[np.array(v) for v in hand_solutions(p,wrist,qs[-1]) if np.all(v>=low) and np.all(v<=high)]
        if not branches:raise ValueError('no in-bounds IK solution along section')
        q=min(branches,key=lambda v:np.linalg.norm(v-qs[-1]))
        if np.max(abs(q-qs[-1]))>.03:raise ValueError('IK branch discontinuity')
        e=fk.residual(q,p)
        if not np.isfinite(e).all() or max(np.linalg.norm(e[:3]),np.linalg.norm(e[3:]))>1e-5:
            raise ValueError('kinematic section FK differs')
        qs.append(q)
    return ts,np.array(qs)


def connect(fk,lift,release,release_pose,height,lo,hi,*,calibrated=False):
    """Construct the descent backwards; connect the lift to its *actual joint endpoint*."""
    if abs(height-.12)>1e-9:raise ValueError('outside route requires the declared 120 mm descent')
    goal=np.asarray(release_pose,dtype=float);pre=goal.copy();pre[2]+=height
    residual=np.asarray(fk.residual(release,goal))
    if not np.isfinite(residual).all() or np.max(abs(residual))>1e-5:raise ValueError('release branch does not bind requested pose')
    u,up=section(fk,release,pre,release[6],lo,hi)
    t,carry=section(fk,lift,pre,up[-1,6],lo,hi,calibrated=calibrated)
    if np.max(abs(carry[-1]-up[-1]))>1e-8:raise ValueError('carry and descent terminate on different joint branches')
    return (t,carry),(1.-u[::-1],up[::-1].copy())


def time_section(fk,section,goal,limits,*,descent,single=False,calibrated=False):
    """Create four carry or six descent proposals. Timing is not scene approval."""
    from scipy.interpolate import CubicSpline
    from .placement_timing import rate_stage
    ts,qs=section;goal=np.asarray(goal);limits=np.asarray(limits)
    if limits.shape!=(7,3) or not np.isfinite(limits).all() or np.min(limits)<=0.:
        raise ValueError('incomplete joint velocity/acceleration/jerk bounds')
    count=1 if single else 6 if descent else 4
    caps=limits*([.01,.01,1.] if descent else [.03,.02,1.])
    curve=CubicSpline(ts,qs,axis=0);origin=np.asarray(fk.pose(qs[0]));last=qs[0];rows=[]
    for i in range(count):
        path,duration=rate_stage(curve,i/count,(i+1)/count,caps)
        points=np.asarray([p.positions for p in path.points])
        target=goal.copy();target[:3]=origin[:3]+(goal[:3]-origin[:3])*((i+1)/count)
        if calibrated and not descent:
            target[3:]=Slerp([0.,1.],Rotation.from_quat([origin[3:],goal[3:]]))((i+1)/count).as_quat()
        residual=np.asarray(fk.residual(points[-1],target))
        if (np.max(abs(last-points[0]))>1e-8 or not np.isfinite(residual).all() or np.max(abs(residual))>1e-5):
            raise ValueError('timed section joint continuity or endpoint FK differs')
        length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
        if not np.isfinite(length) or not 0.<duration<=(15. if descent else 30.) or (descent and length>.5):
            raise ValueError('timed stage exceeds original contact-zone motion limits')
        rows.append((path,target,duration,length));last=points[-1]
    if not descent and (sum(r[2] for r in rows)>30. or sum(r[3] for r in rows)>4.5):
        raise ValueError('combined carry time or length exceeded')
    return rows
