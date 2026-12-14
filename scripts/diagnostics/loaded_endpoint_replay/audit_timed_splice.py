"""Verify bounded timed segments, exact rest seam, and archived checker witnesses."""
import argparse
from math import isfinite
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_bounded_connection import parse
from check_standoff import arm
from check_timed_splice import DESCENT_DURATIONS_S, DESCENT_STRIDES, RATE_RAMPS_S
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from run import serialize


def boundary(point):
    return tuple(list(value) for value in (point.positions,point.velocities,point.accelerations))


def audit(run,bound,placement,connection,reverse):
    report = read(run/'result.json')
    folder = reverse/'branch-8'
    manifest = read(placement)
    branch = next(r for r in manifest['ranked'] if r['index']=='8')
    src = connection/'connection_result.json'
    original = next(r for r in read(src)['attempts'] if r['branch']==branch)
    request = connection/'connect_8_request.json'
    if (report['policy']!='private_loaded_c2_splice_v2'
            or report['source_bound_sha256']!=digest(bound)
            or report['source_placement_sha256']!=digest(placement)
            or manifest['source_result_sha256']!=digest(reverse/'result.json')
            or report['source_connection_sha256']!=digest(src)
            or report['parameters_sha256']!=read(bound)['parameters_sha256']
            or digest(request)!=original['request_sha256']
            or digest(folder/'120.cdr')!=branch['upper_request_sha256']
            or report['scene_sha256']!=digest(run/'scene-1.cdr')
            or digest(run/'scene-1.cdr')!=digest(folder/'scene-1.cdr')
            or any(report[k] for k in ('commands','dispatch_authorized','qualification','temporal_collision_proof'))):
        raise ValueError('timed splice inputs differ')
    transfer_req,_ = serialize(Query.Request,read(request))
    descent_req,lower = (deserialize_message((folder/f'{i}.cdr').read_bytes(),Query.Request) for i in (120,0))
    descent_req.waypoints = list(lower.waypoints)
    seam = (report['splice_position'],report['splice_velocity'],report['splice_acceleration'])
    if seam!=(arm(descent_req).tolist(),[0.]*7,[0.]*7):
        raise ValueError('reported splice differs from the archived descent entry')
    cases = (('transfer','connection',transfer_req,0,[(30,r) for r in RATE_RAMPS_S]),
             ('descent','descent',descent_req,10,[(t,s) for s in DESCENT_STRIDES for t in DESCENT_DURATIONS_S]))
    for tag,key,req,offset,settings in cases:
        log = run/f'{tag}.log'
        if digest(log)!=report[f'{tag}_log_sha256']:
            raise ValueError('checker log differs')
        metadata = {}
        for i,(duration,value) in enumerate(settings,offset):
            index = str(i)
            file = run/f'{index}-spline.cdr'
            path = deserialize_message(file.read_bytes(),JointTrajectory)
            last = path.points[-1].time_from_start
            actual_duration = last.sec*1_000_000_000+last.nanosec
            if (list(path.joint_names)!=list(ARM) or not 2<=len(path.points)<=1024
                    or actual_duration!=duration*1_000_000_000
                    or deserialize_message((run/f'{index}.cdr').read_bytes(),Query.Request)!=req
                    or boundary(path.points[0 if tag=='descent' else -1])!=seam):
                raise ValueError('invalid timed segment or discontinuous seam')
            start = arm(req).tolist()
            if list(path.points[0].positions)!=start:
                raise ValueError('timed segment starts at different joints')
            if tag=='descent' and boundary(path.points[-1])!=(arm(lower).tolist(),[0.]*7,[0.]*7):
                raise ValueError('descent does not stop at its audited endpoint')
            metadata[index] = dict(submitted_points=len(path.points),duration_ns=actual_duration,
                spline_sha256=digest(file),**{('ramp_s' if tag=='transfer' else 'geometric_knot_stride'):value})
        text = log.read_text()
        parse(text,metadata)
        for line in text.splitlines():
            if line.startswith('DESCENT_FK '):
                _,index,distance,angle = line.split()
                row = metadata[index]
                if tag!='descent' or 'maximum_sampled_line_error_m' in row:
                    raise ValueError('unexpected or duplicate FK witness')
                m,rad = float(distance),float(angle)
                if not all(isfinite(x) and x>=0. for x in (m,rad)):
                    raise ValueError('invalid FK witness')
                row.update(maximum_sampled_line_error_m=m,maximum_sampled_attitude_error_rad=rad)
        if tag=='descent':
            for row in metadata.values():
                row['passed'] = (row['passed'] and row['maximum_sampled_line_error_m']<=.001
                    and row['maximum_sampled_attitude_error_rad']<=.01)
        if metadata!=report[key]:
            raise ValueError('timed checker verdict differs')
    return dict(report,exact_c2_boundary_verified=True,
        connection_passes=sum(row['passed'] for row in report['connection'].values()),
        descent_passes=sum(row['passed'] for row in report['descent'].values()),
        source_result_sha256=digest(run/'result.json'))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','bound','placement','connection','reverse','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.bound,args.placement,args.connection,args.reverse)
    atomic(args.output,report)
    print(report['connection_passes'],report['descent_passes'])
