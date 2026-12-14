"""Replay the knot construction and checker verdicts without authorizing motion."""
import argparse
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_bounded_connection import (
    DURATION_CAP_NS, POINT_CAP, bounded_knots, exact_boundary, parse, stamp, variants)
from panda_manipulation.resumable_experiment import atomic
from run import serialize


def audit(run,source,connection):
    original,prior,report = (read(file) for file in (
        connection/'connection_result.json',source,run/'result.json'))
    scene_file,log = run/'scene-1.cdr',run/'spline.log'
    expected,_ = serialize(PlanningScene,read(connection/'route_replay_scene.json'))
    if (report['policy']!='bounded_measured_connection_spline_v4'
            or prior['result_sha256']!=digest(connection/'connection_result.json')
            or report['source_audit_sha256']!=digest(source)
            or report['sample_log_sha256']!=digest(log) or report['scene_sha256']!=digest(scene_file)
            or deserialize_message(scene_file.read_bytes(),PlanningScene)!=expected
            or report['point_cap']!=POINT_CAP or report['duration_cap_ns']!=DURATION_CAP_NS
            or any(report[k] for k in ('commands','dispatch_authorized','descent_splice_verified',
                                       'continuous_collision_proof'))):
        raise ValueError('bounded spline scope differs')
    rows = {}
    for branch in prior['dense_planning_witnesses']:
        key = branch['branch']
        proven = next(row for row in original['attempts'] if row['branch']['index']==key)
        request,reply = (connection/f'connect_{key}_{kind}.json' for kind in ('request','reply'))
        if digest(request)!=proven['request_sha256'] or digest(reply)!=proven['reply_sha256']:
            raise ValueError('original planning input differs')
        req,_ = serialize(Query.Request,read(request))
        goal = proven['branch']['upper_joints_rad']
        raw = read(reply)['trajectory']['joint_trajectory']
        for i,(name,duration,stationary,window,settle) in enumerate(variants(branch['duration_ns'])):
            index = f'{key}-{i}'
            spline = run/f'{index}-spline.cdr'
            path,ids = bounded_knots(raw,duration,stationary=stationary)
            if window is not None:
                exact_boundary(path,goal,window,settle_acceleration=settle)
            jt,_ = serialize(JointTrajectory,path)
            if (len(ids)>POINT_CAP or stamp(path['points'][-1])!=duration
                    or deserialize_message(spline.read_bytes(),JointTrajectory)!=jt
                    or deserialize_message((run/f'{index}.cdr').read_bytes(),Query.Request)!=req):
                raise ValueError('spline differs from bounded source reconstruction')
            rows[index] = dict(branch=key,time_variant=name,stationary_boundary_edit=stationary,
                exact_boundary_blend_s=window,terminal_acceleration_edit=settle,
                terminal_joint_error_rad=max(abs(a-b) for a,b in zip(goal,path['points'][-1]['positions'],strict=True)),
                terminal_max_acceleration_rad_s2=max(abs(a) for a in path['points'][-1]['accelerations']),
                submitted_points=len(ids),duration_ns=duration,spline_sha256=digest(spline),
                maximum_knot_interval_ns=max(stamp(b)-stamp(a) for a,b in zip(path['points'],path['points'][1:])))
    parse(log.read_text(),rows)
    if rows!=report['attempts']:
        raise ValueError('bounded spline verdicts differ')
    return dict(report,passed=sum(r['passed'] for r in rows.values()),
        exact_position_passes=sum(r['passed'] and r['terminal_joint_error_rad']==0. for r in rows.values()),
        exact_rest_passes=sum(r['passed'] and r['terminal_joint_error_rad']==0.
            and r['terminal_max_acceleration_rad_s2']==0. for r in rows.values()),
        source_result_sha256=digest(run/'result.json'))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','connection','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run,args.source,args.connection)
    atomic(args.output,result)
    print({key:result[key] for key in ('passed','exact_position_passes','exact_rest_passes')})
