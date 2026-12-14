"""Bind the offline route screen to the archived lift and each planning reply."""
import argparse
from math import dist
from pathlib import Path

from audit_overhead_reference import digest, read
from gazebo_loaded_transfer import GENTLE_TRANSFER_ACCELERATION, TRANSFER_MAX_DURATION_NS, transfer_duration
from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.resumable_experiment import atomic


def audit(run,source):
    final = read(run/'result.json')
    report = read(run/'route_replay_result.json')
    nominal = read(run/'route_replay_scene.json')
    lift = read(source/'gazebo_lift_result.json')
    plan = read(run/'plan.json')
    if (final['commands'] or not final['strict_shutdown'] or final['errors']
            or 'Received new action goal' in (run/'launch.log').read_text()
            or not plan['replay_loaded_routes']
            or report['physical_transfer'] or report['qualification'] or report['commands']
            or nominal['robot_state']['attached_collision_objects']
            or not lift['verified'] or report['archived_result_sha256']!=digest(source/'gazebo_lift_result.json')
            or report['archived_goal_sha256']!=digest(source/'gazebo_lift_goal.json')):
        raise ValueError('loaded route replay scope differs')
    actual = [lift['object_after']['pose']['position'][k]-(.72 if k=='z' else 0.) for k in 'xyz']
    archived_path = read(source/'gazebo_lift_goal.json')['trajectory']['joint_trajectory']
    joints = dict(zip(archived_path['joint_names'],archived_path['points'][-1]['positions'],strict=True))
    from panda_manipulation.shared_hand_execution import JOINTS
    joints.update(zip(JOINTS,read(source/'gazebo_close_result.json')['finger_positions_m'],strict=True))
    seed_error = dist([report['start_pose']['position'][k] for k in 'xyz'],lift['hand_after_m'])
    if not report['archived_endpoint_approximation'] or seed_error>.001:
        raise ValueError('replayed seed differs from measured hand endpoint')
    checked = []
    acceleration = GENTLE_TRANSFER_ACCELERATION if plan.get('gentle_transfer') else .03
    for i,row in enumerate(report['attempts']):
        request,response = (read(run/f'gazebo_transfer_attempt_{i}_{k}.json') for k in ('request','reply'))
        primitive, = request['payload']['primitive_poses']
        in_hand = compose_pose(_pose(request['payload']['pose']),_pose(primitive),'panda_hand')
        reconstructed = compose_pose(_pose(report['start_pose']),in_hand,'panda_link0').as_dict()
        state = request['start_state']['joint_state']
        if (request['phase']!='ATTACHED_TRANSFER' or request['source_phase']!='READY_WORLD'
                or request['velocity_scaling']!=.03 or request['acceleration_scaling']!=acceleration
                or request['start_state']['attached_collision_objects']
                or dict(zip(state['name'],state['position'],strict=True))!=joints
                or response['source_scope']['robot_state']['attached_collision_objects']
                or dist(list(reconstructed['position'].values()),actual)>1e-8
                or rotation_distance(reconstructed,lift['object_after']['pose'])>1e-7
                or response['valid']!=row['valid'] or response['fraction']!=row['fraction']
                or row['collision']!=[response['first_collision_body_a'],response['first_collision_body_b']]):
            raise ValueError('archived payload or planner reply cannot be replayed')
        checked.append(dict(row,request_sha256=digest(run/f'gazebo_transfer_attempt_{i}_request.json'),
                            reply_sha256=digest(run/f'gazebo_transfer_attempt_{i}_reply.json')))
        if row['valid']:
            points = response['trajectory']['joint_trajectory']['points']
            if not points:
                raise ValueError('successful route lacks timed trajectory')
            stamp = points[-1]['time_from_start']
            duration = stamp['sec']*1_000_000_000+stamp['nanosec']
            if report['policy']=='archived_lift_route_screen_v2':
                trajectory = RobotTrajectory()
                set_message_fields(trajectory,response['trajectory'])
                eligible_duration = transfer_duration(trajectory.joint_trajectory)
                if (row.get('duration_ns')!=eligible_duration or row.get('dispatch_eligible')!=(
                        eligible_duration is not None and eligible_duration<=TRANSFER_MAX_DURATION_NS)):
                    raise ValueError('trajectory dispatch eligibility differs')
            checked[-1].update(trajectory_points=len(points),duration_ns=duration,
                               within_existing_duration_cap=0<duration<=TRANSFER_MAX_DURATION_NS)
    if bool(any(row['valid'] and row['fraction']==1. for row in checked))!=report['plan_found']:
        raise ValueError('route selection differs')
    if report['policy']=='archived_lift_route_screen_v2' and report['dispatch_eligible_found']!=any(
            row.get('dispatch_eligible',False) for row in checked):
        raise ValueError('qualified route selection differs')
    return dict(report,attempts=checked,seed_fk_error_m=seed_error,
                **({'acceleration_scaling':acceleration} if plan.get('gentle_transfer') else {}),
                route_result_sha256=digest(run/'route_replay_result.json'))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','source','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    value = audit(args.run,args.source)
    atomic(args.output,value)
    print(value['plan_found'],value['attempts'])
