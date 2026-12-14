"""Reproduce the archived opening sweep, strict retreat, and timing verdicts."""
import argparse
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from trajectory_msgs.msg import JointTrajectory

from audit_overhead_reference import digest, read
from audit_placement_grid import check_reverse
from check_bounded_connection import parse, stamp
from check_measured_release import OPEN, STEPS, read_open, retreat_cases, templates
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from run import serialize


def audit(check,run,descent_audit):
    report = read(check/'result.json')
    prior = read(descent_audit)
    if (report['policy']!='measured_release_geometry_v2'
            or prior['status']!='descent_verified' or prior['release_verified']
            or report['descent_audit_sha256']!=digest(descent_audit)
            or report['descent_result_sha256']!=digest(run/'gazebo_descent_result.json')
            or prior['validation']['result_sha256']!=report['descent_result_sha256']
            or report['parameters_sha256']!=read(run/'live_closure_result.json')['parameters_sha256']
            or report['scene_sha256']!=digest(check/'scene-1.cdr')
            or report['scene_sha256']!=digest(run/'live_descent_check/scene-1.cdr')
            or report['opening_goal_m']!=OPEN or report['path_clearance_floor_m']!=MIN_SUFFIX_CLEARANCE
            or any(report[k] for k in ('commands','qualification','physical_release_verified','measured_fingers_at_release'))):
        raise ValueError('release scope or source differs')
    output = {}
    for i,(name,req,fingers,starts,model) in enumerate(templates(run)):
        row = report['models'][name]
        ids = [str(i*100+j) for j in range(STEPS+1)]
        log = check/f'open_{name}.log'
        observed = read_open(log.read_text(),ids)
        for step,index in enumerate(ids):
            for j,value in zip(fingers,starts,strict=True):
                req.start_state.joint_state.position[j] = value+(OPEN-value)*step/STEPS
            file = check/f'{index}.cdr'
            if (digest(file)!=row['opening_request_sha256'][index]
                    or deserialize_message(file.read_bytes(),Query.Request)!=req):
                raise ValueError('opening request differs')
        unexpected = sum(v['unexpected_collision'] for v in observed.values())
        final_clear = not observed[ids[-1]]['strict_collision']
        if (row['object_pose']!=model or row['opening_samples']!=len(ids) or row['unexpected_samples']!=unexpected
                or row['final_clear']!=final_clear or row['opening_log_sha256']!=digest(log)
                or row['strict_contact_samples']!=sum(v['strict_collision'] for v in observed.values())):
            raise ValueError('opening verdict differs')
        reverse = row['retreat']
        if not unexpected and final_clear:
            check_reverse(check,ids[-1],dict(reverse=reverse),req)
        elif reverse is not None:
            raise ValueError('retreat continued from a blocked opening')
        admitted = bool(reverse and reverse['passed'] and reverse['minimum_sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE)
        if row['retreat_admitted']!=admitted:
            raise ValueError('retreat geometrical verdict differs')
        timings = {}
        if admitted:
            branch = check/f'branch-{ids[-1]}'
            timed = check/f'timed-{name}'
            for index,traj in retreat_cases(branch).items():
                expected,_ = serialize(JointTrajectory,traj)
                file = timed/f'{index}-spline.cdr'
                if (expected!=deserialize_message(file.read_bytes(),JointTrajectory)
                        or deserialize_message((timed/f'{index}.cdr').read_bytes(),Query.Request)!=req
                        or digest(timed/'scene-1.cdr')!=report['scene_sha256']):
                    raise ValueError('retreat timing changed the sampled path or scene')
                timings[index] = dict(submitted_points=len(traj['points']),duration_ns=stamp(traj['points'][-1]),
                    spline_sha256=digest(file))
            timing_log = timed/'retreat.log'
            if digest(timing_log)!=row['timing_log_sha256']:
                raise ValueError('retreat timing log differs')
            parse(timing_log.read_text(),timings)
            for trial in timings.values():
                trial['retreat_clearance_passed'] = trial['passed'] and trial['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE
        if timings!=row['retreat_timing']:
            raise ValueError('timed retreat verdict differs')
        output[name] = {key:value for key,value in row.items() if key not in ('opening_request_sha256','retreat')}
        output[name]['retreat_min_sampled_clearance_m'] = reverse['minimum_sampled_clearance_m'] if reverse else None
    return dict(report,models=output,source_result_sha256=digest(check/'result.json'),
        release_or_retreat_executed=False,home_verified=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('check','run','descent-audit','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.check,args.run,args.descent_audit)
    atomic(args.output,report)
    print({name:sum(r['retreat_clearance_passed'] for r in row['retreat_timing'].values())
        for name,row in report['models'].items()})
