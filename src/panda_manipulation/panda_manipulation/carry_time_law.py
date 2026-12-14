"""Read-only matched time laws for one already validated Panda path."""
from copy import deepcopy
from hashlib import sha256
import json
from math import isclose,isfinite

POLICY='carry_time_stretch_preview_v1'
NUMERATOR=6
DENOMINATOR=5
FLAT_STRETCH_RATIO=(21,20)
NS_PER_SECOND=10**9
MAX_PREVIEW_INITIAL_VELOCITY_RAD_S=1e-4
ARM=[f'panda_joint{i}' for i in range(1,8)]


def time_ns(point):
    time=point.time_from_start
    if time.sec<0 or not 0<=time.nanosec<NS_PER_SECOND:
        raise ValueError('invalid nonnegative trajectory time')
    return time.sec*NS_PER_SECOND+time.nanosec


def set_time(point,ns):
    point.time_from_start.sec,point.time_from_start.nanosec=divmod(ns,NS_PER_SECOND)


def trajectory_inputs(trajectory, *, check_initial_velocity=True):
    value=trajectory.joint_trajectory
    if list(value.joint_names)!=ARM or not 2<=len(value.points)<=4096:
        raise ValueError('preview requires one bounded seven-joint arm path')
    if trajectory.multi_dof_joint_trajectory.points or trajectory.multi_dof_joint_trajectory.joint_names:
        raise ValueError('multi-DOF preview is unsupported')
    for point in value.points:
        if point.effort or any(len(values)!=7 or any(not isfinite(v) for v in values)
                for values in (point.positions,point.velocities,point.accelerations)):
            raise ValueError('preview requires finite position, velocity and acceleration without effort')
    times=[time_ns(point) for point in value.points]
    if times[0]!=0 or any(a>=b for a,b in zip(times,times[1:])):
        raise ValueError('preview requires strictly increasing time from a zero origin')
    if check_initial_velocity and any(abs(v)>MAX_PREVIEW_INITIAL_VELOCITY_RAD_S for v in value.points[0].velocities):
        raise ValueError('preview initial derivative exceeds the small read-only bound')
    if any(abs(v)>1e-8 for v in value.points[-1].velocities):
        raise ValueError('preview requires terminal rest')
    return value,times


def geometry_digest(trajectory):
    value=trajectory.joint_trajectory
    data=dict(joint_names=list(value.joint_names),positions=[list(point.positions) for point in value.points])
    return sha256(json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def verify_pair(reference,slower,*,ratio=(NUMERATOR,DENOMINATOR)):
    if ratio not in ((NUMERATOR,DENOMINATOR),FLAT_STRETCH_RATIO):
        raise ValueError('undeclared uniform time stretch ratio')
    numerator,denominator=ratio
    first,first_times=trajectory_inputs(reference)
    second,second_times=trajectory_inputs(slower)
    if first.header!=second.header or len(first.points)!=len(second.points):
        raise ValueError('preview pair headers or point counts differ')
    if second_times[-1]>60*NS_PER_SECOND:
        raise ValueError('slow preview duration exceeds original numeric 60-second bound')
    speed=denominator/numerator
    for a,b,x,y in zip(first.points,second.points,first_times,second_times):
        if (a.positions!=b.positions or y*denominator!=x*numerator
                or list(b.velocities)!=[v*speed for v in a.velocities]
                or list(b.accelerations)!=[v*speed**2 for v in a.accelerations]):
            raise ValueError('preview pair is not an exact uniform time stretch')
    # Normalized spline endpoint derivatives must agree, not just the waypoints.
    for index in range(1,len(first.points)):
        dt=(first_times[index]-first_times[index-1])/NS_PER_SECOND
        dt_slow=(second_times[index]-second_times[index-1])/NS_PER_SECOND
        for a,b in zip(first.points[index-1:index+1],second.points[index-1:index+1]):
            if (any(not isclose(v*dt,w*dt_slow,rel_tol=1e-12,abs_tol=1e-13) for v,w in zip(a.velocities,b.velocities))
                    or any(not isclose(v*dt**2,w*dt_slow**2,rel_tol=1e-12,abs_tol=1e-13)
                           for v,w in zip(a.accelerations,b.accelerations))):
                raise ValueError('preview pair normalized spline geometry differs')


def build_pair(trajectory,*,ratio=(NUMERATOR,DENOMINATOR)):
    if ratio not in ((NUMERATOR,DENOMINATOR),FLAT_STRETCH_RATIO):
        raise ValueError('undeclared uniform time stretch ratio')
    numerator,denominator=ratio
    _,times=trajectory_inputs(trajectory)
    reference=deepcopy(trajectory);slower=deepcopy(trajectory)
    speed=denominator/numerator
    # A denominator-sized lattice makes both schedules exactly representable.
    grid=[((value+denominator//2)//denominator)*denominator for value in times]
    for a,b,ns in zip(reference.joint_trajectory.points,slower.joint_trajectory.points,grid):
        set_time(a,ns);set_time(b,ns//denominator*numerator)
        b.velocities=[v*speed for v in a.velocities]
        b.accelerations=[v*speed**2 for v in a.accelerations]
    verify_pair(reference,slower,ratio=ratio)
    return reference,slower,dict(policy=POLICY,ratio=list(ratio),
        source_duration_ns=times[-1],reference_duration_ns=grid[-1],slower_duration_ns=grid[-1]//denominator*numerator,
        maximum_reference_time_adjustment_ns=max(abs(a-b) for a,b in zip(times,grid)),
        waypoints=len(times),geometry_sha256=geometry_digest(reference),controller_requested=False,
        original_initial_velocity_rad_s=list(trajectory.joint_trajectory.points[0].velocities),
        measured_stationary_start_verified=False,wall_clock_deadline_verified=False)
