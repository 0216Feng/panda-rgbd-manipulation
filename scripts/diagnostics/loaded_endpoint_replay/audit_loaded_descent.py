"""Recompute placement support and replay private descent predictions."""
import argparse
from math import dist
from pathlib import Path

from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.set_message import set_message_fields

from audit_overhead_reference import digest, read
from gazebo_loaded_transfer import transfer_duration
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import BASE_Z_M, POLICY, YAWS_DEG, descent_options, support_extent


def xyz(pose):
    return [pose['position'][axis] for axis in 'xyz']


def audit(run,source):
    report = read(run/'descent_replay_result.json')
    result = read(run/'result.json')
    plan = read(run/'plan.json')
    original = source/'gazebo_transfer_result.json'
    transfer = read(original)
    physical = report['measured_object_base_pose']
    expected = xyz(transfer['object_after']['pose'])
    expected[2] -= BASE_Z_M
    if (not plan['replay_loaded_descent'] or result['commands'] or result['errors']
            or not result['strict_shutdown'] or report['commands'] or report['qualification']
            or 'Received new action goal' in (run/'launch.log').read_text()
            or not transfer['verified'] or report['transfer_result_sha256']!=digest(original)
            or dist(xyz(physical),expected)>1e-10 or rotation_distance(physical,transfer['object_after']['pose'])>1e-7):
        raise ValueError('descent replay scope or source differs')
    start = report['hand_start']
    if dist(xyz(start),transfer['hand_end_m'])!=report['seed_fk_error_m'] or report['seed_fk_error_m']>.001:
        raise ValueError('archived descent seed does not reproduce measured hand position')
    yaws = {POLICY:YAWS_DEG,'measured_transfer_descent_plan_only_v2':YAWS_DEG[:5]}.get(report['policy'])
    if yaws is None:
        raise ValueError('unknown descent replay policy')
    options = list(descent_options(start,physical,support_extent(physical,[.05,.05,.08]),yaws))
    if len(report['rows'])!=len(options):
        raise ValueError('expect all preregistered descent variants')
    for row,(label,goal_center,support,waypoints) in zip(report['rows'],options,strict=True):
        paths = [run/f'descent_{label}_{kind}.json' for kind in ('request','reply')]
        request,reply = (read(path) for path in paths)
        payload = request['payload']
        primitive, = payload['primitive_poses']
        shape, = payload['primitives']
        size = shape['dimensions']
        transform = compose_pose(_pose(payload['pose']),_pose(primitive),'panda_hand')
        reconstructed = compose_pose(_pose(start),transform,'panda_link0').as_dict()
        goal = request['waypoints'][-1]
        center = compose_pose(_pose(goal),transform,'panda_link0').as_dict()
        clearance = reply['palm_goal_clearance_m'] if reply['palm_goal_clearance_available'] else None
        if (size!=[.05,.05,.08] or row['label']!=label or row['object_goal_center_m']!=goal_center
                or abs(row['predicted_lowest_box_z_m']-support)>1e-10
                or request['mode']!=1 or request['source_phase']!='READY_WORLD'
                or request['phase']!='ATTACHED_DESCENT' or request['max_step']!=.001
                or request['velocity_scaling']!=.01 or request['acceleration_scaling']!=.01
                or request['start_state']['attached_collision_objects']
                or reply['source_scope']['robot_state']['attached_collision_objects']
                or not request['measure_palm_goal_clearance']
                or dist(xyz(reconstructed),expected)>1e-8 or dist(xyz(center),row['object_goal_center_m'])>1e-8
                or rotation_distance(reconstructed,physical)>1e-7
                or any(dist(xyz(actual),xyz(wanted))>1e-9 or rotation_distance(actual,wanted)>1e-7
                       for actual,wanted in zip(request['waypoints'],waypoints,strict=True))
                or row['request_sha256']!=digest(paths[0]) or row['reply_sha256']!=digest(paths[1])
                or row['valid']!=reply['valid'] or row['fraction']!=reply['fraction']
                or row['stage']!=reply['failure_stage'] or row['reason']!=reply['reason']
                or row['goal_clearance_m']!=clearance or row['error']!=reply['error_code']['val']
                or row['collision']!=[reply['first_collision_body_a'],reply['first_collision_body_b']]):
            raise ValueError('descent geometry or outcome does not replay')
        duration = None
        if reply['valid']:
            trajectory = RobotTrajectory()
            set_message_fields(trajectory,reply['trajectory'])
            duration = transfer_duration(trajectory.joint_trajectory)
        if row['duration_ns']!=duration:
            raise ValueError('descent timing does not replay')
    return dict(report,replayed=True,descent_executed=False,released=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    atomic(args.output,report)
    print(report['rows'])
