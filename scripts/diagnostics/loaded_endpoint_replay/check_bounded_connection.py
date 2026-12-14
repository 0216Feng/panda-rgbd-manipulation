"""Recheck bounded connection splines in the archived private loaded scene."""
import argparse
from copy import deepcopy
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_corrected_contact import checker
from panda_manipulation.resumable_experiment import atomic
from run import serialize


POINT_CAP = 1024
DURATION_CAP_NS = 30_000_000_000


def variants(duration):
    return (('original',duration,False,None,False),
            ('30s',DURATION_CAP_NS,False,None,False),
            ('original_rest',duration,True,None,False),
            ('30s_rest',DURATION_CAP_NS,True,None,False),
            *((f'30s_exact_{seconds:g}s',DURATION_CAP_NS,True,seconds,True)
              for seconds in (.5,1.,2.,4.,8.)),
            ('30s_exact_position',DURATION_CAP_NS,True,1.,False))


def stamp(point):
    period = point['time_from_start']
    return period['sec']*1_000_000_000+period['nanosec']


def bounded_knots(path, target_ns, *, stationary=False):
    points = path['points']
    times = [stamp(p) for p in points]
    if not 2<=len(points)<=2*POINT_CAP-1 or times[0]!=0 or any(
            a>=b for a,b in zip(times,times[1:])) or not times[-1]<=target_ns<=DURATION_CAP_NS:
        raise ValueError('trajectory cannot fit the fixed diagnostic envelope')
    indices = sorted({*range(0,len(points),2),len(points)-1})
    ratio = target_ns/times[-1]
    sparse = deepcopy(path)
    sparse['points'] = []
    for i in indices:
        point = deepcopy(points[i])
        # A single time dilation preserves derivative units and the boundary positions.
        scaled = (times[i]*target_ns+times[-1]//2)//times[-1]
        sec,nsec = divmod(scaled,1_000_000_000)
        point['time_from_start'] = dict(sec=sec,nanosec=nsec)
        point['velocities'] = [v/ratio for v in point['velocities']]
        point['accelerations'] = [a/(ratio*ratio) for a in point['accelerations']]
        sparse['points'].append(point)
    if stationary:
        for point in (sparse['points'][0],sparse['points'][-1]):
            point['velocities'] = [0.]*len(point['velocities'])
    return sparse,indices


def exact_boundary(path, goal, window_s=1., *, settle_acceleration=True):
    points = path['points']
    end = points[-1]
    times = [(stamp(point)-stamp(end))*1e-9 for point in points]
    delta = np.asarray(goal)-end['positions']
    target_derivatives = [delta,-np.asarray(end['velocities']),
        -np.asarray(end['accelerations']) if settle_acceleration else np.zeros(7)]
    correction = BPoly.from_derivatives([-window_s,0.],
        [[np.zeros(7)]*3,target_derivatives])
    for point,t in zip(points,times,strict=True):
        if t>=-window_s:
            for order,key in enumerate(('positions','velocities','accelerations')):
                point[key] = (np.asarray(point[key])+correction(t,nu=order)).tolist()
    end['positions'] = list(goal)
    end['velocities'] = [0.]*7
    if settle_acceleration:
        end['accelerations'] = [0.]*7


def parse(text, rows):
    seen = set()
    for line in text.splitlines():
        if not line.startswith('SPLINE '):
            continue
        _,index,status,tail = line.split(maxsplit=3)
        if index in seen or index not in rows:
            raise ValueError('unexpected spline witness')
        seen.add(index)
        row = rows[index]
        if status=='REFUSED':
            row.update(dynamics_verified=False,reason=tail,samples=0,collision_samples=None,
                sampled_clearance_m=None,passed=False)
        elif status=='SAMPLED':
            count,hits,gap,link,obj = tail.split()
            count,hits = int(count),int(hits)
            gap = None if gap=='NA' else float(gap)
            if (count!=row['submitted_points']*2-1 or not 0<=hits<=count
                    or (gap is None)!=(hits==count) or (gap is not None and not 0.<=gap<float('inf'))):
                raise ValueError('invalid sampled spline witness')
            row.update(dynamics_verified=True,samples=count,collision_samples=hits,
                       sampled_clearance_m=gap,nearest_pair=[link,obj],passed=hits==0)
        else:
            raise ValueError('unknown spline witness')
    if seen!=set(rows):
        raise ValueError('missing spline witness')


def run(args):
    source = read(args.audit)
    original = args.connection/'connection_result.json'
    plan = read(original)
    if (source['result_sha256']!=digest(original) or source['commands'] or source['qualification']
            or plan['commands'] or plan['qualification'] or not read(args.connection/'result.json')['strict_shutdown']
            or digest(args.parameters)!=read(args.transfer/'live_closure_result.json')['parameters_sha256']):
        raise ValueError('connection, shutdown or parameter source differs')
    source_scene = read(args.connection/'route_replay_scene.json')
    if source_scene['robot_state']['attached_collision_objects']:
        raise ValueError('expected a detached authoritative archive scene')
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local experiment output')
    out.mkdir()
    _,scene = serialize(PlanningScene,source_scene)
    (out/'scene-1.cdr').write_bytes(scene)
    rows = {}
    for branch in source['dense_planning_witnesses']:
        key = branch['branch']
        if not branch['joint_connection_verified'] or branch['meets_existing_point_cap']:
            raise ValueError('expected dense connected planning witnesses')
        proven = next(row for row in plan['attempts'] if row['branch']['index']==key)
        request,reply = (args.connection/f'connect_{key}_{kind}.json' for kind in ('request','reply'))
        if digest(request)!=proven['request_sha256'] or digest(reply)!=proven['reply_sha256']:
            raise ValueError('archived connection request or reply changed')
        raw = read(reply)['trajectory']['joint_trajectory']
        if len(raw['points'])!=branch['points'] or stamp(raw['points'][-1])!=branch['duration_ns']:
            raise ValueError('archived connection point count or time differs')
        _,data = serialize(Query.Request,read(request))
        for variant,(name,duration,stationary,window,settle) in enumerate(variants(branch['duration_ns'])):
            index = f'{key}-{variant}'
            sparse,ids = bounded_knots(raw,duration,stationary=stationary)
            if len(ids)>POINT_CAP or ids[0]!=0 or ids[-1]!=len(raw['points'])-1:
                raise ValueError('point cap or boundary coverage differs')
            goal = proven['branch']['upper_joints_rad']
            if window is not None:
                exact_boundary(sparse,goal,window,settle_acceleration=settle)
            (out/f'{index}.cdr').write_bytes(data)
            _,path = serialize(JointTrajectory,sparse)
            file = out/f'{index}-spline.cdr'
            file.write_bytes(path)
            rows[index] = dict(branch=key,time_variant=name,stationary_boundary_edit=stationary,
                exact_boundary_blend_s=window,
                terminal_acceleration_edit=settle,
                terminal_joint_error_rad=max(abs(a-b) for a,b in zip(goal,sparse['points'][-1]['positions'],strict=True)),
                terminal_max_acceleration_rad_s2=max(abs(a) for a in sparse['points'][-1]['accelerations']),
                submitted_points=len(ids),duration_ns=duration,spline_sha256=digest(file),
                maximum_knot_interval_ns=max(stamp(b)-stamp(a) for a,b in
                    zip(sparse['points'],sparse['points'][1:])))
    log = checker(args.checker.resolve(),args.parameters.resolve(),out,
        [f'{index} 1' for index in rows],'--transfer-spline','spline',timeout=90)
    parse(log,rows)
    atomic(out/'result.json',dict(policy='bounded_measured_connection_spline_v4',attempts=rows,
        source_audit_sha256=digest(args.audit),checker_sha256=digest(args.checker),
        parameters_sha256=digest(args.parameters),sample_log_sha256=digest(out/'spline.log'),
        scene_sha256=digest(out/'scene-1.cdr'),point_cap=POINT_CAP,duration_cap_ns=DURATION_CAP_NS,
        continuous_collision_proof=False,descent_splice_verified=False,dispatch_authorized=False,commands=False))
    print({key:(row['passed'],row.get('reason'),row['sampled_clearance_m']) for key,row in rows.items()},flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('audit','connection','transfer','checker','parameters','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
