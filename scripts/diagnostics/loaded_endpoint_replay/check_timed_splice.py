"""Verify an archived loaded connection and descent with a common rest state."""
import argparse
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly, CubicSpline
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_bounded_connection import bounded_knots, exact_boundary, parse, stamp
from check_corrected_contact import checker
from check_standoff import arm
from panda_manipulation.resumable_experiment import atomic
from run import serialize


RATE_RAMPS_S = (.5,1.,1.5,2.,3.)
DESCENT_DURATIONS_S = (18,24,30)
DESCENT_STRIDES = (1,6,12,24)


def clock(t, duration, ramp, original):
    """Map physical to path time with zero rate and rate derivative at both ends."""
    if not 0.<ramp<duration/2 or not 0.<=t<=duration or original<=0.:
        raise ValueError('invalid rest-to-rest clock domain')
    rate = original/(duration-ramp)
    if t>duration-ramp:
        at,velocity,acceleration = clock(duration-t,duration,ramp,original)
        return original-at,velocity,-acceleration
    if t>=ramp:
        return rate*(t-ramp/2),rate,0.
    x = t/ramp
    return (rate*ramp*x**4*(2.5-3*x+x*x),
            rate*x**3*(10-15*x+6*x*x),rate*30*x*x*(1-x)**2/ramp)


def sample_path(curve, duration, ramp, original, names, start, goal, step_ns=40_000_000):
    stop = round(duration*1e9)
    points = []
    for n in [*range(0,stop,step_ns),stop]:
        t,v,a = clock(n/1_000_000_000,duration,ramp,original)
        sec,nsec = divmod(n,1_000_000_000)
        positions = curve(t)
        velocities = curve(t,nu=1)*v
        accelerations = curve(t,nu=2)*v*v+curve(t,nu=1)*a
        points.append(dict(time_from_start=dict(sec=sec,nanosec=nsec),positions=positions.tolist(),
                           velocities=velocities.tolist(),accelerations=accelerations.tolist()))
    for point,expected in ((points[0],start),(points[-1],goal)):
        if max(abs(a-b) for a,b in zip(point['positions'],expected,strict=True))>1e-9:
            raise ValueError('clock changed the geometric boundary')
        point.update(positions=list(expected),velocities=[0.]*7,accelerations=[0.]*7)
    if len(points)>1024:
        raise ValueError('timed splice segment exceeds point cap')
    return dict(joint_names=list(names),points=points)


def write_case(out,index,req,path):
    (out/f'{index}.cdr').write_bytes(req)
    _,value = serialize(JointTrajectory,path)
    file = out/f'{index}-spline.cdr'
    file.write_bytes(value)
    return dict(submitted_points=len(path['points']),spline_sha256=digest(file),
                duration_ns=stamp(path['points'][-1]))


def run(args):
    bound = read(args.bound)
    proof = bound['attempts']['8-9']
    src = args.connection/'connection_result.json'
    row = next(row for row in read(src)['attempts'] if row['branch']['index']=='8')
    preflight = read(args.placement)
    if (not proof['passed'] or proof['terminal_joint_error_rad']!=0. or bound['commands']
            or not any(row['branch']==b for b in preflight['ranked'])
            or preflight['source_result_sha256']!=digest(args.reverse/'result.json')
            or digest(args.parameters)!=bound['parameters_sha256']):
        raise ValueError('expected the audited connection and descent branch')
    req_file,rep_file = (args.connection/f'connect_8_{k}.json' for k in ('request','reply'))
    if (digest(req_file)!=row['request_sha256'] or digest(rep_file)!=row['reply_sha256']
            or digest(args.reverse/'branch-8'/'120.cdr')!=row['branch']['upper_request_sha256']):
        raise ValueError('archived planning trajectory or its endpoint changed')
    contents = read(req_file)
    _,req = serialize(Query.Request,contents)
    raw = read(rep_file)['trajectory']['joint_trajectory']
    duration = stamp(raw['points'][-1])
    knots,_ = bounded_knots(raw,duration,stationary=True)
    goal = row['branch']['upper_joints_rad']
    exact_boundary(knots,goal,settle_acceleration=False)
    poly = BPoly.from_derivatives([stamp(p)*1e-9 for p in knots['points']],
        [[p[k] for k in ('positions','velocities','accelerations')] for p in knots['points']])
    folder = args.reverse/'branch-8'
    reverse_row = next(r for r in read(args.reverse/'result.json')['rows'] if r['index']=='8')
    names = raw['joint_names']
    if names!=[f'panda_joint{i}' for i in range(1,8)]:
        raise ValueError('expected canonical Panda joint order')
    qs = []
    for i in range(120,-1,-1):
        path = folder/f'{i}.cdr'
        if digest(path)!=reverse_row['reverse']['request_hashes'][i]:
            raise ValueError('reverse waypoint changed')
        qs.append(arm(deserialize_message(path.read_bytes(),Query.Request)).tolist())
    if qs[0]!=goal:
        raise ValueError('exact descent seam differs')
    descend = deserialize_message((folder/'120.cdr').read_bytes(),Query.Request)
    lower = deserialize_message((folder/'0.cdr').read_bytes(),Query.Request)
    descend.waypoints = list(lower.waypoints)
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a local diagnostic output')
    out.mkdir()
    scene = (folder/'scene-1.cdr').read_bytes()
    (out/'scene-1.cdr').write_bytes(scene)
    connect_rows = {}
    for i,ramp in enumerate(RATE_RAMPS_S):
        path = sample_path(poly,30,ramp,duration*1e-9,names,raw['points'][0]['positions'],goal)
        connect_rows[str(i)] = dict(ramp_s=ramp,**write_case(out,str(i),req,path))
    descent_rows = {}
    for offset,stride in enumerate(DESCENT_STRIDES):
        points = sorted({*range(0,len(qs),stride),len(qs)-1})
        curve = CubicSpline(np.asarray(points)/120.,[qs[i] for i in points])
        for i,seconds in enumerate(DESCENT_DURATIONS_S,10+offset*len(DESCENT_DURATIONS_S)):
            path = sample_path(curve,seconds,seconds/3,1.,names,goal,qs[-1])
            descent_rows[str(i)] = dict(geometric_knot_stride=stride,
                **write_case(out,str(i),bytes(serialize_message(descend)),path))
    for tag,mode,rows in (('transfer','--transfer-spline',connect_rows),('descent','--descent-spline',descent_rows)):
        log = checker(args.checker.resolve(),args.parameters.resolve(),out,[f'{i} 1' for i in rows],
                      mode,tag,timeout=90)
        parse(log,rows)
        for line in log.splitlines():
            if line.startswith('DESCENT_FK '):
                _,i,m,rad = line.split()
                rows[i]['maximum_sampled_line_error_m'] = float(m)
                rows[i]['maximum_sampled_attitude_error_rad'] = float(rad)
        for row in descent_rows.values() if tag=='descent' else ():
            row['passed'] = (row['passed'] and 0.<=row['maximum_sampled_line_error_m']<=.001
                and 0.<=row['maximum_sampled_attitude_error_rad']<=.01)
    atomic(out/'result.json',dict(policy='private_loaded_c2_splice_v2',connection=connect_rows,
        descent=descent_rows,splice_position=goal,splice_velocity=[0.]*7,splice_acceleration=[0.]*7,
        scene_sha256=digest(out/'scene-1.cdr'),parameters_sha256=digest(args.parameters),
        source_bound_sha256=digest(args.bound),source_placement_sha256=digest(args.placement),
        source_connection_sha256=digest(src),checker_sha256=digest(args.checker),
        transfer_log_sha256=digest(out/'transfer.log'),descent_log_sha256=digest(out/'descent.log'),
        temporal_collision_proof=False,commands=False,dispatch_authorized=False,qualification=False))
    print('connections', [(i,r['passed'],r.get('reason')) for i,r in connect_rows.items()])
    print('descents', [(i,r['passed'],r.get('reason')) for i,r in descent_rows.items()])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('bound','placement','connection','reverse','checker','parameters','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
