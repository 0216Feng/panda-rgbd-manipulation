"""Bind each private suffix verdict to the fresh high-state capture."""
import argparse
from copy import deepcopy
from math import dist
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from check_bounded_connection import parse
from check_fresh_suffix import capture_verified, positions, rebase_start
from check_standoff import arm
from gazebo_loaded_transfer import set_payload_center
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M, PLACE, support_extent
from run import serialize


def audit(run,capture,timed,timed_audit):
    cap,q = capture_verified(capture)
    prior,report = read(timed_audit),read(run/'result.json')
    full,_ = serialize(PlanningScene,read(capture/'loaded_suffix_scene.json'))
    file = run/'scene-1.cdr'
    if (report['policy']!='fresh_loaded_suffix_private_replay_v1'
            or report['capture_sha256']!=digest(capture/'loaded_suffix_capture.json')
            or report['timed_audit_sha256']!=digest(timed_audit)
            or report['scene_sha256']!=digest(file)
            or deserialize_message(file.read_bytes(),PlanningScene)!=full
            or any(report[key] for key in ('commands','dispatch_authorized','qualification'))):
        raise ValueError('suffix evidence does not bind to its fresh scene')
    physical = deepcopy(cap['object_after']['pose'])
    physical['position']['z'] -= BASE_Z_M
    for ident,stage,mode in (('0','connection','transfer'),('13','descent','descent')):
        source = prior[stage][ident]
        row = report['results'][mode]
        source_file = timed/f'{ident}-spline.cdr'
        file = run/f'{ident}-spline.cdr'
        log = run/f'{mode}.log'
        if (not source['passed'] or source['spline_sha256']!=digest(source_file)
                or row['spline_sha256']!=digest(file) or row['log_sha256']!=digest(log)):
            raise ValueError('suffix trajectory or log changed')
        req = deserialize_message((timed/f'{ident}.cdr').read_bytes(),Query.Request)
        set_payload_center(req.payload,cap['hand_pose'],physical)
        js = req.start_state.joint_state
        for i,name in enumerate(js.name):
            js.position[i] = q[name]
        trajectory = message_to_ordereddict(deserialize_message(source_file.read_bytes(),JointTrajectory))
        delta = rebase_start(trajectory,[q[j] for j in ARM],1.) if mode=='transfer' else None
        if mode=='descent':
            arm(req,prior['splice_position'])
        jt,_ = serialize(JointTrajectory,trajectory)
        if (deserialize_message(file.read_bytes(),JointTrajectory)!=jt
                or deserialize_message((run/f'{ident}.cdr').read_bytes(),Query.Request)!=req
                or delta!=row['rebased_joint_delta_rad']):
            raise ValueError('fresh joint trajectory or measured transform does not replay')
        verdict = dict(submitted_points=len(jt.points))
        parse(log.read_text(),{ident:verdict})
        if mode=='descent':
            goal = _pose(message_to_ordereddict(req.waypoints[0]))
            relative = _pose(message_to_ordereddict(req.payload.pose))
            projected = compose_pose(goal,relative,'panda_link0').as_dict()
            bottom = projected['position']['z']-support_extent(projected,[.05,.05,.08])
            offset = dist(positions(projected),PLACE)
            witness = next((s.split() for s in log.read_text().splitlines() if s.startswith('DESCENT_FK ')),None)
            m,rad = (float(x) for x in witness[2:]) if witness else (None,None)
            verdict.update(projected_object=projected,placement_center_error_m=offset,predicted_bottom_m=bottom,
                maximum_line_error_m=m,maximum_attitude_error_rad=rad,
                placement_projection_admitted=offset<=.002 and bottom>=0.)
            verdict['passed'] = verdict['passed'] and m is not None and 0.<=m<=.001 and 0.<=rad<=.01
        if any(row[k]!=value for k,value in verdict.items()):
            raise ValueError('fresh suffix verdict does not replay')
    return dict(report,source_result_sha256=digest(run/'result.json'),
        fresh_capture_verified=True,maximum_capture_joint_drift_rad=cap['max_joint_drift_rad'],
        object_drift_during_capture_m=cap['object_delta_m'],bilateral_stamps=cap['bilateral_stamps'],
        release_verified=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','capture','timed','timed-audit','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.capture,args.timed,args.timed_audit)
    atomic(args.output,report)
    print({phase:row['passed'] for phase,row in report['results'].items()})
