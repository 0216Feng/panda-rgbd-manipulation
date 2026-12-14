"""Verify the settled-object watch, retreat endpoint, and private Home preview."""
import argparse
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectory

from audit_live_release import audit as audit_release
from audit_gazebo_closure import has_home, has_home_hand
from audit_overhead_reference import digest, read
from check_bounded_connection import parse
from check_measured_release import object_models
from execute_loaded_release import observed_support, placement
from execute_loaded_reorientation import deviation
from execute_loaded_retreat import evidence_reason
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import HOME
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE


def check_home(run):
    directory = run/'live_home_preview'
    path = directory/'result.json'
    if not path.exists():
        return None
    report = read(path)
    req,reply = (read(directory/f'plan_{name}.json') for name in ('request','reply'))
    final = read(run/'gazebo_retreat_result.json')
    plan = req['motion_plan_request']
    goal, = plan['goal_constraints']
    entries = goal['joint_constraints']
    joints = req['start_state']['joint_state']
    settled = object_models(final['object']['pose'])['held']
    if (report['commands'] or report['qualification'] or not final['verified']
            or report['request_sha256']!=digest(directory/'plan_request.json')
            or report['reply_sha256']!=digest(directory/'plan_reply.json')
            or report['retreat_result_sha256']!=digest(run/'gazebo_retreat_result.json')
            or req['phase']!='RELEASED_CLEARANCE' or req['source_phase']!='READY_WORLD' or req['mode']!=2
            or req['start_state']['attached_collision_objects']
            or req['payload']['header']['frame_id']!='panda_link0'
            or deviation(req['payload']['pose'],settled)[0]>1e-10
            or deviation(req['payload']['pose'],settled)[1]>1e-7
            or dict(zip(joints['name'],joints['position'],strict=True))!=final['joints']
            or [r['joint_name'] for r in entries]!=list(ARM)
            or [r['position'] for r in entries]!=HOME[:7]
            or plan['planner_id']!='RRTConnectkConfigDefault' or plan['allowed_planning_time']!=3.
            or report['plan_valid']!=reply['valid'] or report['plan_fraction']!=reply['fraction']):
        raise ValueError('private Home planning differs')
    timed = report['timed_check']
    admitted = False
    if timed:
        spline = directory/'0-spline.cdr'
        log = directory/'home.log'
        jt = deserialize_message(spline.read_bytes(),JointTrajectory)
        row = dict(submitted_points=len(jt.points))
        parse(log.read_text(),{'0':row})
        error = max(abs(a-b) for a,b in zip(jt.points[-1].positions,HOME[:7],strict=True))
        tolerance = report.get('home_joint_tolerance_rad',.001)
        if tolerance not in (.0005,.001):
            raise ValueError('unexpected Home position tolerance')
        admitted = row['passed'] and row['sampled_clearance_m']>=MIN_SUFFIX_CLEARANCE and error<=tolerance
        if (timed['spline_sha256']!=digest(spline) or timed['log_sha256']!=digest(log)
                or timed['home_joint_error_rad']!=error or list(jt.joint_names)!=list(ARM)
                or any(timed[k]!=v for k,v in row.items())):
            raise ValueError('strict Home timing audit differs')
    if report['admitted']!=admitted:
        raise ValueError('private Home admission differs')
    return report


def audit(args):
    run = args.run
    release = audit_release(args)
    plan,result = (read(run/f'{n}.json') for n in ('plan','result'))
    if not plan.get('execute_loaded_retreat') or not result['strict_shutdown'] or result['qualification']:
        raise ValueError('expected isolated retreat experiment')
    route = run/'gazebo_retreat_goal.json'
    refusal = run/'live_closure_refusal.json'
    error = read(refusal)['reason'] if refusal.exists() else None
    if not route.exists():
        admission = run/'gazebo_descent_dispatch_admission.json'
        return dict(status='retreat_not_dispatched',release=release,last_refusal=error,
                    descent_dispatch_admission=read(admission) if admission.exists() else None,
                    home_commanded=False,qualification=False)
    log = (run/'launch.log').read_text()
    if (release['status']!='release_verified' or not release['retreat_preview']['admitted']
            or log.count('[panda_arm_controller]: Received new action goal') not in (7,)+(8,)*has_home(run,plan)
            or log.count('[panda_hand_controller]: Received new action goal') not in (2,)+(3,)*has_home_hand(run,plan)):
        raise ValueError('retreat did not follow verified release or exceeded action inventory')
    goal,trace,terminal = (read(run/f'gazebo_retreat_{name}.json') for name in ('goal','trace','terminal'))
    timing = run/'live_retreat_preview'
    path = timing/'0-spline.cdr'
    jt = deserialize_message(path.read_bytes(),JointTrajectory)
    released = read(run/'gazebo_release_result.json')
    reference = released['rows'][-1]['object']['pose']
    table,fingers = observed_support(goal['dispatch_contacts'])
    if (goal['source_sha256']!=digest(path) or goal['preview_sha256']!=digest(timing/'result.json')
            or not goal['simulation_only'] or goal['object_reference']!=reference
            or goal['goal']['controller_names']!=['panda_arm_controller']
            or goal['goal']['trajectory']['joint_trajectory']!=message_to_ordereddict(jt)
            or table<3 or evidence_reason(reference,goal['dispatch_observation']['pose'],fingers)
            or max(abs(goal['dispatch_joints'][j]-x) for j,x in zip(ARM,jt.points[0].positions,strict=True))>.001
            or trace['reason']!=terminal['reason'] or terminal['home_commanded']):
        raise ValueError('retreat dispatch scope or measured start differs')
    last_pose = goal['dispatch_observation']['received_monotonic_s']
    last_ns = 0
    for i,row in enumerate(trace['rows']):
        reason = evidence_reason(reference,row['pose'],row['fingers'])
        if (row['receipt']<=last_pose or row['elapsed_ns']<last_ns
                or deviation(reference,row['pose'])!=(row['translation_m'],row['rotation_rad'])
                or reason and (i!=len(trace['rows'])-1 or reason!=trace['reason'])):
            raise ValueError('retreat observation or guard does not replay')
        last_pose,last_ns = row['receipt'],row['elapsed_ns']
    file = run/'gazebo_retreat_result.json'
    final = read(file) if file.exists() else None
    if final:
        tab,fin = observed_support(final['contacts'])
        error_rad = max(abs(final['joints'][j]-x) for j,x in zip(ARM,jt.points[-1].positions,strict=True))
        pose = placement(final['object']['pose'])
        valid = (error_rad<=.001 and tab>=3 and not evidence_reason(reference,final['object']['pose'],fin)
                 and pose['settled_geometry_passed'])
        if (terminal['status']!=4 or terminal['error']!=1 or terminal['reason'] or not trace['rows']
                or final['endpoint_error_rad']!=error_rad or final['placement']!=pose or final['verified']!=valid
                or final['home_commanded']):
            raise ValueError('retreat stopped endpoint differs')
        final = {k:v for k,v in final.items() if k!='contacts'}
    return dict(status='retreat_verified' if final and final['verified'] else 'retreat_not_verified',
        release=release,last_refusal=error,samples=len(trace['rows']),terminal=terminal,final=final,
        peak_translation_m=max((row['translation_m'] for row in trace['rows']),default=None),
        trace_sha256=digest(run/'gazebo_retreat_trace.json'),home_preview=check_home(run),
        home_commanded=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('run','timed','timed-audit','fk-build','parameters','release-audit','archive','output'):
        parser.add_argument('--'+field,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print(report['status'])
