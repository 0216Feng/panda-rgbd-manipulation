"""Bounded time laws for canonical quintics, with an explicit curve proof for remeshing."""
from copy import deepcopy
from math import ceil
import numpy as np
from trajectory_msgs.msg import JointTrajectoryPoint
from .carry_time_law import MAX_PREVIEW_INITIAL_VELOCITY_RAD_S as ENTRY_LIMIT
from .carry_time_law import time_ns,set_time,trajectory_inputs


SHAPE_V1='outside_quintic_chord_hulls_v1'
SHAPE_V2='outside_quintic_monotone_correspondence_v2'
BOUNDARY='transfer spline requires stationary boundaries'
BUDGET_FIT='bounded_boundary_budget_fit_v1'
SHORT_TAIL='bounded_short_terminal_remesh_v1'
TRANSFER_RESERVATION='outside_equal_carry_reservation_v1'
CARRY_SEGMENTS=4
CARRY_BUDGET_S=30.
HALF_RATE_REFUSAL='outside half-rate entry speed, duration or knot count out of bounds'
SHORT_TAIL_LIMIT_NS=1_000_000
SHORT_TAIL_GEOMETRY_RAD=1e-5


class _TimeBudgetExceeded(ValueError):
    pass


class _HalfRateExceedsBudget(_TimeBudgetExceeded):
    pass


def half_rate_boundary(canonical,remaining):
    """Exactly double integer knot times; verify the changed command, never clip derivatives."""
    from .carry_time_law import ARM
    if not np.isfinite(remaining) or not 0.<remaining<=30.:raise ValueError('invalid remaining transfer time')
    # This input was explicitly refused; structural and terminal checks still apply.
    orig,ts=trajectory_inputs(canonical,check_initial_velocity=False)
    first=max(map(abs,orig.points[0].velocities))
    if not ENTRY_LIMIT<first<=2*ENTRY_LIMIT or len(ts)>1501:
        raise ValueError(HALF_RATE_REFUSAL)
    if 2*ts[-1]*1e-9>remaining:raise _HalfRateExceedsBudget(HALF_RATE_REFUSAL)
    if max(np.diff(ts))>20_000_000:raise ValueError('half-rate schedule exceeds 40 ms grid')
    out=deepcopy(canonical)
    for p,t in zip(out.joint_trajectory.points,ts,strict=True):
        set_time(p,2*t)
        p.velocities=[v*.5 for v in p.velocities];p.accelerations=[a*.25 for a in p.accelerations]
    adjusted,us=trajectory_inputs(out)
    if adjusted.joint_names!=ARM or us!=[2*t for t in ts]:raise ValueError('half-rate time conversion differs')
    worst=0.
    for i,(a,b) in enumerate(zip(orig.points[:-1],orig.points[1:],strict=True)):
        dt=(ts[i+1]-ts[i])*1e-9;c,d=adjusted.points[i:i+2]
        if a.positions!=c.positions or b.positions!=d.positions:raise ValueError('half-rate knot positions differ')
        worst=max(worst,float(np.max(np.abs(controls(a,b,dt)[0]-controls(c,d,2*dt)[0]))))
    if not np.isfinite(worst) or worst!=0.:raise ValueError('half-rate quintic control hull differs')
    return out,dict(policy='exact_dyadic_boundary_time_v1',remaining_s=remaining,input_ns=ts[-1],output_ns=us[-1],
                    knots=len(ts),control_delta_rad=worst,original_entry_rad_s=first,final_entry_rad_s=first*.5)


def shape_bound(canonical,proposal,tolerance=1e-5,*,policy=SHAPE_V2):
    """Bound both quintics against chords at common projected progress, not just knot locations."""
    if tolerance!=1e-5 or policy not in (SHAPE_V1,SHAPE_V2):raise ValueError('outside shape contract differs')
    path,ts=trajectory_inputs(canonical);other,us=trajectory_inputs(proposal)
    origin=np.asarray(path.points[0].positions);axis=np.array(path.points[-1].positions)-origin
    length=np.linalg.norm(axis)
    if not length>1e-8:raise ValueError('degenerate outside comparison')
    axis/=length
    def chords(points,times):
        ps=np.array([np.asarray(a.positions)+controls(a,b,(y-x)*1e-9)[0] for a,b,x,y in
                    zip(points[:-1],points[1:],times[:-1],times[1:],strict=True)])
        # Subdivide exactly at quarter intervals to tighten the hull without fitting new geometry.
        for _ in range(2):
            left=[ps[:,0]];right=[ps[:,-1]];q=ps
            while q.shape[1]>1:
                q=(q[:,:-1]+q[:,1:])*.5;left.append(q[:,0]);right.append(q[:,-1])
            ps=np.stack((np.stack(left,axis=1),np.stack(right[::-1],axis=1)),axis=1).reshape(-1,6,7)
        s=(ps-origin)@axis
        dx=s[:,-1]-s[:,0]
        stationary=dx<=0.
        if policy==SHAPE_V1 and (np.any(stationary) or np.min(np.diff(s,axis=1))< -1e-13):
            raise ValueError('outside comparison is not ordered along the joint chord')
        if np.any(np.linalg.norm(ps[stationary]-ps[stationary,0,None],axis=2)>1e-9):
            raise ValueError('outside comparison endpoints are not ordered along the joint chord')
        u=(s-s[:,0,None])/np.where(stationary,1.,dx)[:,None]
        # A nonmonotone projection is not a valid correspondence. On that
        # subcurve use its strictly increasing local time instead. The hull
        # below then bounds ALL excursions from the time-linear chord.
        clock=(np.any(np.diff(s,axis=1)<0.,axis=1)|stationary) if policy==SHAPE_V2 else np.zeros(len(dx),dtype=bool)
        u[clock]=np.linspace(0.,1.,6)
        residual=ps-(ps[:,0,None]+u[:,:,None]*(ps[:,-1,None]-ps[:,0,None]))
        bound=float(np.max(np.linalg.norm(residual,axis=2)))
        knots=np.vstack((ps[:,0],ps[-1,-1]));u=np.r_[s[:,0],s[-1,-1]]
        if np.any(stationary):
            # Parameterize a sub-nanoradian hold by positive clock progress;
            # its full control hull still counts against the geometric bound.
            u=np.r_[0.,np.cumsum(np.where(stationary,1e-13,dx))]
        if np.any(np.diff(u)<=0.):raise ValueError('outside knot progress differs')
        return (u-u[0])/(u[-1]-u[0]),knots,bound,int(clock.sum())
    a,p,pa,ka=chords(path.points,ts);b,q,pb,kb=chords(other.points,us);grid=np.union1d(a,b)
    diff=np.column_stack([np.interp(grid,a,p[:,j])-np.interp(grid,b,q[:,j]) for j in range(7)])
    worst=float(np.max(np.linalg.norm(diff,axis=1)));total=pa+pb+worst
    if not np.isfinite(total) or total>tolerance or np.max(np.abs(p[[0,-1]]-q[[0,-1]]))>1e-8:
        raise ValueError(f'outside canonical/reference geometric bound {total:.9g} exceeds equivalence policy')
    report=dict(policy=policy,canonical_hull_rad=pa,reference_hull_rad=pb,chord_gap_rad=worst,
                joint_curve_bound_rad=total,tolerance_rad=tolerance,subdivision=4)
    if policy==SHAPE_V2:report.update(canonical_time_linear_pieces=ka,reference_time_linear_pieces=kb)
    return report


def _eval(control,u):
    while len(control)>1:control=(1.-u)*control[:-1]+u*control[1:]
    return control[0]


def _split(poly,at):
    left=[poly[0]];right=[poly[-1]]
    while len(poly)>1:
        poly=(1-at)*poly[:-1]+at*poly[1:];left.append(poly[0]);right.append(poly[-1])
    return np.array(left),np.array(right[::-1])


def _restrict(poly,lo,hi):
    prefix,_=_split(poly,hi)
    return _split(prefix,lo/hi)[1]


def controls(a,b,dt):
    # Work relative to the first knot to avoid subtracting nearly equal joint angles.
    delta=np.asarray(b.positions)-a.positions;va=np.asarray(a.velocities)*dt;vb=np.asarray(b.velocities)*dt
    aa=np.asarray(a.accelerations)*(dt*dt);ab=np.asarray(b.accelerations)*(dt*dt)
    p=np.stack((np.zeros(7),va/5,2*va/5+aa/20,delta-2*vb/5+ab/20,delta-vb/5,delta))
    v=5*np.diff(p,axis=0)/dt;acc=4*np.diff(v,axis=0)/dt;jerk=3*np.diff(acc,axis=0)/dt
    return p,v,acc,jerk


def _derivative_envelope(original,times,caps):
    bounds=np.zeros(3);parts=[]
    for a,b,x,y in zip(original.points[:-1],original.points[1:],times[:-1],times[1:],strict=True):
        cs=controls(a,b,(y-x)*1e-9);parts.append(cs)
        for j in range(3):
            # Two Bernstein hulls are tighter than one and still enclose the entire interval.
            q=cs[j+1];halves=[q[0],q[-1]]
            while len(q)>1:
                q=.5*(q[:-1]+q[1:]);halves.extend((q[0],q[-1]))
            bounds[j]=max(bounds[j],float(np.max(np.abs(halves)/caps[:,j])))
    return bounds,parts


def _verify_boundary_envelope(motion,caps,remaining_s):
    final,ts=trajectory_inputs(motion);ratios,_=_derivative_envelope(final,ts,caps)
    if (not np.isfinite(ratios).all() or np.max(ratios)>1. or max(np.diff(ts))>40_000_000 or
            len(ts)>1501):raise ValueError('final derivative or duration envelope not proved')
    if ts[-1]*1e-9>remaining_s:raise _TimeBudgetExceeded('final derivative or duration envelope not proved')
    return dict(final_ratios=ratios.tolist(),final_ns=ts[-1],knots=len(ts))


def _short_tail_eligible(canonical):
    points=canonical.joint_trajectory.points
    if len(points)<3:
        return False
    a,b,c=map(time_ns,points[-3:])
    return b-a==20_000_000 and 0<c-b<SHORT_TAIL_LIMIT_NS


def short_tail_boundary(canonical,caps,remaining_s):
    if not _short_tail_eligible(canonical):
        raise ValueError('short-tail remesh requires one sub-millisecond terminal interval after a 20 ms interval')
    source,ts=trajectory_inputs(canonical,check_initial_velocity=False)
    entry=max(map(abs,source.points[0].velocities))
    if not ENTRY_LIMIT<entry<=2*ENTRY_LIMIT or len(ts)>1501 or max(np.diff(ts))>20_000_000:
        raise ValueError('short-tail remesh input exceeds original entry or grid contract')
    a,b,c=source.points[-3:]
    u,v,w=ts[-3:]
    mid=u+(w-u)//2
    origin=np.asarray(a.positions)
    p,vel,acc,_=controls(a,c,(w-u)*1e-9)
    s=(mid-u)/(w-u)
    knot=JointTrajectoryPoint(positions=(origin+_eval(p,s)).tolist(),
        velocities=_eval(vel,s).tolist(),accelerations=_eval(acc,s).tolist())
    set_time(knot,mid)
    remesh=deepcopy(canonical)
    remesh.joint_trajectory.points[-2]=knot
    checked,tt=trajectory_inputs(remesh,check_initial_velocity=False)
    if (tt[:-2]!=ts[:-2] or tt[-1]!=w or max(np.diff(tt))>20_000_000
            or checked.points[:-2]!=source.points[:-2] or checked.points[-1]!=c):
        raise ValueError('short-tail remesh changed the retained knots or grid')

    # Reconstruct both curves from the actual message knots on their union grid.
    def pieces(points,times):
        return [(x,y,np.asarray(l.positions)-origin+controls(l,r,(y-x)*1e-9)[0])
                for l,r,x,y in zip(points[:-1],points[1:],times[:-1],times[1:],strict=True)]
    old=pieces(source.points[-3:],ts[-3:])
    new=pieces(checked.points[-3:],tt[-3:])
    def hull(parts,left,right):
        x,y,p=next((x,y,p) for x,y,p in parts if x<=left<right<=y)
        return _restrict(p,(left-x)/(y-x),(right-x)/(y-x))
    grid=sorted({u,v,mid,w})
    change=max(float(np.max(np.linalg.norm(hull(old,l,r)-hull(new,l,r),axis=1)))
               for l,r in zip(grid[:-1],grid[1:],strict=True))
    if not np.isfinite(change) or change>SHORT_TAIL_GEOMETRY_RAD:
        raise ValueError('short-tail remesh geometry bound exceeds original allowance')
    caps=np.asarray(caps)
    motion,dilation=_dilate_checked(remesh,checked,tt,caps,remaining_s,entry_ratio=entry/ENTRY_LIMIT)
    geometric_bound=change+np.sqrt(7.)*dilation['control_position_bound_rad']
    if not np.isfinite(geometric_bound) or geometric_bound>SHORT_TAIL_GEOMETRY_RAD:
        raise ValueError('short-tail final curve geometry bound exceeds original allowance')
    return motion,dict(policy=SHORT_TAIL,limits=caps.tolist(),original_tail_ns=w-v,remeshed_knot_ns=mid,
                       original_entry_rad_s=entry,remesh_hull_rad=change,final_geometry_bound_rad=float(geometric_bound),
                       geometry_tolerance_rad=SHORT_TAIL_GEOMETRY_RAD,dilation=dilation,
                       **_verify_boundary_envelope(motion,caps,remaining_s))


def _budget_fit_boundary(canonical,caps,remaining_s):
    orig,ts=trajectory_inputs(canonical,check_initial_velocity=False)
    entry=max(map(abs,orig.points[0].velocities))
    if not ENTRY_LIMIT<entry<=2*ENTRY_LIMIT or len(ts)>1501:
        raise ValueError(HALF_RATE_REFUSAL)
    if max(np.diff(ts))>20_000_000:raise ValueError('half-rate schedule exceeds 40 ms grid')
    caps=np.asarray(caps)
    motion,dilation=_dilate_checked(canonical,orig,ts,caps,remaining_s,entry_ratio=entry/ENTRY_LIMIT)
    return motion,dict(policy=BUDGET_FIT,limits=caps.tolist(),original_entry_rad_s=entry,
                       final_entry_rad_s=max(map(abs,motion.joint_trajectory.points[0].velocities)),
                       dilation=dilation,**_verify_boundary_envelope(motion,caps,remaining_s))


def bounded_boundary(canonical,caps,remaining_s,*,allow_budget_fit=False,allow_short_tail=False):
    """Produce at most one final proposal; the intermediate half-rate path is never dispatched."""
    if allow_short_tail and _short_tail_eligible(canonical):
        return short_tail_boundary(canonical,caps,remaining_s)
    try:
        half,first=half_rate_boundary(canonical,remaining_s)
    except _HalfRateExceedsBudget:
        if not allow_budget_fit:raise
        # Change only the time scale; retain the entry band and original knot-grid gate.
        return _budget_fit_boundary(canonical,caps,remaining_s)
    original,times=trajectory_inputs(half);caps=np.asarray(caps)
    if caps.shape!=(7,3) or not np.isfinite(caps).all() or caps.min()<=0.:raise ValueError('invalid transfer caps')
    bounds,_=_derivative_envelope(original,times,caps)
    if not np.isfinite(bounds).all():raise ValueError('nonfinite transfer derivative envelope')
    motion,extra=(dilate(half,caps,remaining_s) if np.max(bounds)>1. else (half,None))
    return motion,dict(policy='bounded_boundary_envelope_v1',dyadic=first,subdivision=extra,
                       limits=caps.tolist(),half_ratios=bounds.tolist(),
                       **_verify_boundary_envelope(motion,caps,remaining_s))


def reserved_boundary(canonical,caps,prior_durations):
    """Keep a soft equal time share for each uncommanded carry segment."""
    stages_left=CARRY_SEGMENTS-len(prior_durations)
    if not 1<=stages_left<=CARRY_SEGMENTS or any(
            type(s) not in (float,int) or not np.isfinite(s) or s<=0. for s in prior_durations):
        raise ValueError('invalid preceding carry durations')
    remaining=CARRY_BUDGET_S-sum(prior_durations)
    if not 0.<remaining<=CARRY_BUDGET_S:
        raise ValueError('no remaining carry time')
    share=remaining/stages_left
    limit=share
    try:
        motion,proof=bounded_boundary(canonical,caps,share,allow_budget_fit=True,allow_short_tail=True)
    except _TimeBudgetExceeded:
        if stages_left==1:raise
        limit=remaining
        # A long segment may borrow time, but only its verified minimum.
        verify=short_tail_boundary if _short_tail_eligible(canonical) else _budget_fit_boundary
        motion,proof=verify(canonical,caps,remaining)
    proof['reservation']=dict(policy=TRANSFER_RESERVATION,prior_durations_s=list(prior_durations),
                              remaining_s=remaining,stages_left=stages_left,share_s=share,effective_s=limit)
    return motion,proof


def checked_carry_slowdown(trajectory,caps,remaining_s):
    """One declared comparison: 10% longer, same continuous joint geometry."""
    return dilate(trajectory,caps,remaining_s,fixed_scale=1.1)


def dilate(trajectory,caps,remaining_s,*,fixed_scale=None):
    original,times=trajectory_inputs(trajectory)
    return _dilate_checked(trajectory,original,times,np.asarray(caps),remaining_s,fixed_scale=fixed_scale)


def _dilate_checked(trajectory,original,times,caps,remaining_s,*,fixed_scale=None,entry_ratio=1.):
    if caps.shape!=(7,3) or not np.isfinite(caps).all() or caps.min()<=0. or not 0.<remaining_s<=30.:
        raise ValueError('invalid outside time-law limits or allowance')
    bounds,parts=_derivative_envelope(original,times,caps)
    if not np.isfinite(bounds).all():raise ValueError('nonfinite transfer derivative envelope')
    needed=max(entry_ratio,bounds[0],np.sqrt(bounds[1]),np.cbrt(bounds[2]))
    if fixed_scale is not None and (fixed_scale!=1.1 or needed>fixed_scale):
        raise ValueError('declared carry rate cannot bound the original derivatives')
    scale=1.001*needed if fixed_scale is None else fixed_scale
    if not np.isfinite(scale):raise ValueError('nonfinite canonical dilation scale')
    if scale*times[-1]*1e-9>remaining_s:
        raise _TimeBudgetExceeded(f'outside canonical dilation needs {scale*times[-1]*1e-9:.3f}s; remaining {remaining_s:.3f}s')
    out=deepcopy(trajectory);path=out.joint_trajectory;path.points=[]
    first=deepcopy(original.points[0]);first.velocities=(np.asarray(first.velocities)/scale).tolist()
    first.accelerations=(np.asarray(first.accelerations)/scale**2).tolist();path.points.append(first)
    max_error=0.
    for i,(p,v,a,_) in enumerate(parts):
        begin,end=round(times[i]*scale),round(times[i+1]*scale);n=ceil((end-begin)/40_000_000)
        if n<1 or len(path.points)+n>1501:raise ValueError('outside dilation exceeds bounded time grid')
        origin=np.asarray(original.points[i].positions)
        for k in range(1,n+1):
            t=begin+(end-begin)*k//n;u=(t-begin)/(end-begin)
            pt=JointTrajectoryPoint(positions=(origin+_eval(p,u)).tolist(),velocities=(_eval(v,u)/scale).tolist(),
                accelerations=(_eval(a,u)/scale**2).tolist())
            if k==n:
                last=original.points[i+1];pt.positions=list(last.positions)
                pt.velocities=(np.asarray(last.velocities)/scale).tolist()
                pt.accelerations=(np.asarray(last.accelerations)/scale**2).tolist()
            set_time(pt,t);prior=path.points[-1];t0=time_ns(prior);lo=(t0-begin)/(end-begin)
            cp=controls(prior,pt,(t-t0)*1e-9)[0]
            # Restrict the original Bezier interval to [lo,u] and compare control points.
            sub=_restrict(p,lo,u)
            max_error=max(max_error,float(np.max(np.abs((np.asarray(prior.positions)-origin)+cp-sub))))
            path.points.append(pt)
    if max_error>1e-9:raise ValueError('dilation failed geometry or duration verification')
    if time_ns(path.points[-1])*1e-9>remaining_s:raise _TimeBudgetExceeded('dilation failed geometry or duration verification')
    return out,dict(scale=float(scale),canonical_ns=times[-1],final_ns=time_ns(path.points[-1]),
        derivative_ratios=bounds.tolist(),control_position_bound_rad=max_error,remaining_s=remaining_s)
