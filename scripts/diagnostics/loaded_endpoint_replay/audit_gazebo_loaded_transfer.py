"""Regrade the isolated transfer without crediting placement or return-home."""
import argparse
from math import dist
from pathlib import Path

from audit_gazebo_probe_lift import audit as audit_lift
from audit_gazebo_closure import has_descent, has_home, has_reorientation, has_retreat
from audit_overhead_reference import digest, read
from gazebo_closure_probe import FINGERS, contact_fingers
from gazebo_loaded_transfer import TRANSFER_MAX_DURATION_NS, transfer_duration, transfer_matches
from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.resumable_experiment import atomic


def audit(run):
    lift = audit_lift(run)
    plan = read(run/'plan.json')
    if not plan.get('gazebo_transfer_probe'):
        raise ValueError('expected explicit transfer test')
    path = run/'gazebo_transfer_result.json'
    if not path.exists():
        refusal = run/'live_closure_refusal.json'
        reason = read(refusal)['reason'] if refusal.exists() else (
            'probe lift did not verify physical retention' if not lift.get('verified') else 'no transfer result')
        candidates = sorted(run.glob('gazebo_transfer_attempt_*_reply.json'))
        if not candidates and (run/'gazebo_transfer_reply.json').exists():
            candidates = [run/'gazebo_transfer_reply.json']
        attempts = []
        for entry in candidates:
            reply = read(entry)
            attempts.append(dict(fraction=reply['fraction'],stage=reply['failure_stage'],
                collision=[reply['first_collision_body_a'],reply['first_collision_body_b']],
                sha256=digest(entry)))
        return dict(status='transfer_not_verified',lift=lift,attempts=attempts,
                    reason=reason,transfer_goal_written=(run/'gazebo_transfer_goal.json').exists(),
                    qualification=False)
    row,request,reply,goal = (read(run/f'gazebo_transfer_{key}.json') for key in ('result','request','reply','goal'))
    if (not lift['verified'] or request['phase']!='ATTACHED_TRANSFER' or request['source_phase']!='READY_WORLD'
            or request['start_state']['attached_collision_objects'] or not reply['valid'] or reply['fraction']!=1.
            or goal['trajectory']!=reply['trajectory'] or goal['controller_names']!=['panda_arm_controller']
            or reply['source_scope']['robot_state']['attached_collision_objects']
            or row['global_scene_after']['robot_state']['attached_collision_objects']
            or row['released'] or row['qualification']):
        raise ValueError('transfer did not preserve private-only attachment')
    trajectory = RobotTrajectory()
    set_message_fields(trajectory,reply['trajectory'])
    duration = transfer_duration(trajectory.joint_trajectory)
    if duration is None or duration>TRANSFER_MAX_DURATION_NS:
        raise ValueError('executed transfer exceeded trajectory admission')
    a,b = row['object_before'],row['object_after']
    primitive, = request['payload']['primitive_poses']
    payload = compose_pose(_pose(request['payload']['pose']),_pose(primitive),'panda_hand')
    object_start = compose_pose(_pose(row['hand_start_pose']),payload,'panda_link0').as_dict()
    expected = [a['pose']['position'][key]-(.72 if key=='z' else 0.) for key in 'xyz']
    if (dist(list(object_start['position'].values()),expected)>1e-8
            or rotation_distance(object_start,a['pose'])>1e-7):
        raise ValueError('private payload does not reproduce measured object')
    obj = [b['pose']['position'][k]-a['pose']['position'][k] for k in 'xyz']
    hand = [b-a for a,b in zip(row['hand_start_m'],row['hand_end_m'],strict=True)]
    goal_xyz = [request['waypoints'][-1]['position'][k] for k in 'xyz']
    stamps = {r['stamp_ns'] for r in row['contacts'] if contact_fingers(r['contacts'])==FINGERS}
    angles = rotation_distance(a['pose'],b['pose'])
    error = dist(goal_xyz,row['hand_end_m'])
    goals = (4,)+(5,)*has_reorientation(run,plan)+(6,)*has_descent(run,plan)+(7,)*has_retreat(run,plan)+(8,)*has_home(run,plan)
    if (obj!=row['object_delta_m'] or hand!=row['hand_delta_m'] or angles!=row['object_rotation_rad']
            or error!=row['endpoint_error_m'] or len(stamps)!=row['bilateral_samples']
            or not a['received_monotonic_s']<b['received_monotonic_s']
            or any(not row['dispatch_ros_ns']<t<=row['observed_ros_ns'] or
                   row['observed_ros_ns']-t>200_000_000 for t in stamps)
            or (run/'launch.log').read_text().count('[panda_arm_controller]: Received new action goal')
               not in goals):
        raise ValueError('transfer feedback and command inventory differ')
    verified = (row['controller_status']==4 and row['moveit_error']==1
                and transfer_matches(hand,obj,error,angles,len(stamps)))
    if verified!=row['verified']:
        raise ValueError('transfer verdict does not replay')
    return dict(status='physical_loaded_transfer' if verified else 'transfer_not_verified',
                hand_delta_m=hand,object_delta_m=obj,object_rotation_rad=angles,bilateral_samples=len(stamps),
                hand_object_disagreement_m=dist(hand,obj),result_sha256=digest(path),lift=lift,
                planned_duration_ns=duration,
                placement_verified=False,return_home_verified=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    value = audit(args.run)
    atomic(args.output,value)
    print({k:v for k,v in value.items() if k!='lift'})
