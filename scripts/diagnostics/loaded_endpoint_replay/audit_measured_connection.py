"""Regrade private timed connections without crediting descent or release."""
import argparse
from math import dist, isfinite
from pathlib import Path

from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.set_message import set_message_fields

from audit_measured_placement import audit as audit_placement
from audit_overhead_reference import digest, read
from gazebo_loaded_transfer import transfer_duration
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_measured_connection import JOINT_TOLERANCE, joint_error, shortlist


def audit(run,measured,descent,transfer,nominal):
    checked = audit_placement(measured,descent,transfer,nominal)
    report,result,plan = (read(run/f'{name}.json') for name in ('connection_result','result','plan'))
    if (report['policy']!='measured_minus135_joint_connection_v1'
            or report['measured_screen_sha256']!=checked['source_result_sha256']
            or not plan['replay_measured_connection'] or report['commands'] or report['qualification']
            or report['timed_descent_verified'] or result['commands'] or result['errors']
            or not result['strict_shutdown']
            or 'Received new action goal' in (run/'launch.log').read_text()):
        raise ValueError('connection replay scope differs')
    frozen,actual = (read(root/'route_replay_scene.json') for root in (descent,run))
    if actual['robot_state']['attached_collision_objects'] or any(
            actual[k]!=frozen[k] for k in ('robot_model_name','allowed_collision_matrix','world','link_padding','link_scale')):
        raise ValueError('connection altered world collision geometry')
    base = read(descent/'descent_upright_yaw_-90_request.json')
    joints = base['start_state']['joint_state']
    q0 = [joints['position'][joints['name'].index(j)] for j in ARM]
    candidates = shortlist(checked)
    dense_witnesses = []
    for row,branch in zip(report['attempts'],candidates,strict=True):
        files = [run/f"connect_{branch['index']}_{tag}.json" for tag in ('request','reply')]
        request,reply = (read(f) for f in files)
        constraints, = request['motion_plan_request']['goal_constraints']
        goal = constraints['joint_constraints']
        mp = request['motion_plan_request']
        if (row['branch']!=branch or row['request_sha256']!=digest(files[0])
                or row['reply_sha256']!=digest(files[1]) or request['mode']!=2
                or request['phase']!='ATTACHED_TRANSFER' or request['source_phase']!='READY_WORLD'
                or request['start_state']!=base['start_state'] or request['payload']!=base['payload']
                or request['velocity_scaling']!=.03 or request['acceleration_scaling']!=.03
                or mp['group_name']!='panda_arm' or mp['planner_id']!='RRTConnectkConfigDefault'
                or mp['allowed_planning_time']!=3. or mp['num_planning_attempts']!=1
                or [j['joint_name'] for j in goal]!=list(ARM)
                or [j['position'] for j in goal]!=branch['upper_joints_rad']
                or any(j[k]!=JOINT_TOLERANCE/2 for j in goal for k in ('tolerance_above','tolerance_below'))
                or reply['source_scope']['robot_state']['attached_collision_objects']
                or row['valid']!=reply['valid'] or row['fraction']!=reply['fraction']
                or row['stage']!=reply['failure_stage'] or row['reason']!=reply['reason']
                or row['error']!=reply['error_code']['val']):
            raise ValueError('connection request or reply differs')
        duration = entry = exit_ = length = None
        if reply['valid']:
            trajectory = RobotTrajectory()
            set_message_fields(trajectory,reply['trajectory'])
            jt = trajectory.joint_trajectory
            duration = transfer_duration(jt)
            clocks = [pt.time_from_start.sec*1_000_000_000+pt.time_from_start.nanosec for pt in jt.points]
            if 2<=len(clocks)<=4096 and clocks[0]>=0 and all(
                    b>a for a,b in zip(clocks,clocks[1:])):
                first = joint_error(jt.joint_names,jt.points[0].positions,q0)
                final = joint_error(jt.joint_names,jt.points[-1].positions,branch['upper_joints_rad'])
                steps = [dist(a.positions,b.positions) for a,b in zip(jt.points,jt.points[1:])]
                if (any(len(p.positions)!=7 or not all(map(isfinite,p.positions)) for p in jt.points)
                        or not steps or max(steps)>.06):
                    raise ValueError('invalid dense path witness')
                dense_witnesses.append(dict(branch=branch['index'],points=len(clocks),
                    duration_ns=clocks[-1],start_error_rad=first,connection_error_rad=final,
                    max_joint_step_rad=max(steps),path_length_rad=sum(steps),
                    joint_connection_verified=first<=JOINT_TOLERANCE and final<=JOINT_TOLERANCE,
                    meets_existing_point_cap=len(clocks)<=1024,dispatch_authorized=False))
            if duration is not None:
                entry = joint_error(jt.joint_names,jt.points[0].positions,q0)
                exit_ = joint_error(jt.joint_names,jt.points[-1].positions,branch['upper_joints_rad'])
                length = sum(dist(a.positions,b.positions) for a,b in zip(jt.points,jt.points[1:]))
        joined = (duration is not None and row['fraction']==1. and row['error']==1
                  and entry<=JOINT_TOLERANCE and exit_<=JOINT_TOLERANCE)
        if (duration,entry,exit_,length,joined)!=(row['duration_ns'],row['start_error_rad'],
                row['connection_error_rad'],row['path_length_rad'],row['joined']):
            raise ValueError('connection timing or joint continuity did not replay')
    return dict(report,joined_count=sum(row['joined'] for row in report['attempts']),
                dense_planning_witnesses=dense_witnesses,
                result_sha256=digest(run/'connection_result.json'),descent_executed=False,release_verified=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','measured','descent','transfer','nominal','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.measured,args.descent,args.transfer,args.nominal)
    atomic(args.output,report)
    print('joined',report['joined_count'])
