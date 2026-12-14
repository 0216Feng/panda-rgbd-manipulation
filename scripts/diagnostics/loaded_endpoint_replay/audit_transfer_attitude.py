"""Audit the observed rotation trigger without claiming a physical cause."""
import argparse
from math import dist, isfinite
from pathlib import Path

from audit_gazebo_loaded_transfer import audit as audit_transfer
from audit_overhead_reference import digest, read
from gazebo_loaded_transfer import GENTLE_TRANSFER_ACCELERATION, attitude_sample
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic


def check_trace(trace):
    rows = trace['samples']
    receipts = [row['received_monotonic_s'] for row in rows]
    clocks = [row['elapsed_ros_ns'] for row in rows]
    if receipts!=sorted(set(receipts)) or any(t<=trace['dispatch_wall_s'] for t in receipts) or (
            clocks!=sorted(clocks) or any(t<0 for t in clocks)):
        raise ValueError('invalid transfer sensor timeline')
    first = None
    for i,row in enumerate(rows):
        model = attitude_sample(trace['pose_reference'],row['pose'],
                                row['received_monotonic_s'],row['elapsed_ros_ns'])
        if any(row[k]!=value for k,value in model.items()) or (
                'recent_bilateral_stamps' in row and
                (type(row['recent_bilateral_stamps']) is not int or row['recent_bilateral_stamps']<0)):
            raise ValueError('attitude sample does not replay')
        if row['limit_exceeded'] and first is None:
            first = i
    cancellation = trace['cancel']
    if first is not None:
        if (not cancellation or cancellation['reason']!='object_rotation'
                or cancellation['sample_index']!=first or first!=len(rows)-1):
            raise ValueError('rotation was not acted on at the first observed violation')
    elif cancellation and cancellation['reason']=='object_rotation':
        raise ValueError('rotation cancel has no violating feedback')
    return first


def startup_acceleration(points):
    rows = [p['accelerations'] for p in points
            if p['time_from_start']['sec']==0 and p['time_from_start']['nanosec']<=300_000_000]
    if not rows or any(len(row)!=7 or not all(isfinite(v) for v in row) for row in rows):
        raise ValueError('missing finite planned transfer startup accelerations')
    return max(abs(v) for row in rows for v in row)


def audit(run):
    transfer = audit_transfer(run)
    file = run/'gazebo_transfer_attitude_trace.json'
    if not file.exists():
        log = (run/'launch.log').read_text()
        return dict(status='attitude_trace_unavailable',transfer=transfer,
                    cancel_in_controller_log='owned_execute_trajectory_v1 terminal: cancel=1' in log,
                    qualification=False)
    trace = read(file)
    first = check_trace(trace)
    goal = read(run/'gazebo_transfer_goal.json')
    gentle = read(run/'plan.json').get('gentle_transfer')
    if gentle:
        request = read(run/'gazebo_transfer_request.json')
        if request['velocity_scaling']!=.03 or request['acceleration_scaling']!=GENTLE_TRANSFER_ACCELERATION:
            raise ValueError('gentle experiment timing scales differ')
    path = goal['trajectory']['joint_trajectory']
    terminal = None
    if trace['cancel']:
        terminal = read(run/'gazebo_transfer_stop.json')
        log = (run/'launch.log').read_text()
        if (terminal['release_commanded'] or (run/'gazebo_transfer_result.json').exists()
                or log.count('[panda_arm_controller]: Received new action goal')!=4
                or log.count('[panda_hand_controller]: Received new action goal')!=1):
            raise ValueError('canceled transfer was credited or released')
    trigger = None
    if first is not None:
        trigger = dict(trace['samples'][first])
        joint = trace['trigger_joint']
        if joint:
            positions = dict(zip(joint['name'],joint['position'],strict=True))
            if not set(ARM)<=set(positions) or set(path['joint_names'])!=set(ARM):
                raise ValueError('no valid joint witness at rotation trigger')
            q = [positions[j] for j in path['joint_names']]
            i = min(range(len(path['points'])),key=lambda i:dist(q,path['points'][i]['positions']))
            closest = path['points'][i]
            trigger.update(nearest_plan_point=i,planned_points=len(path['points']),
                           nearest_joint_distance_rad=dist(q,closest['positions']),
                           nearest_planned_time=closest['time_from_start'])
    verified_cancel = (first is not None and terminal['cancel_acknowledged']
                       and terminal['controller_status']==5 and terminal['moveit_error']==-7)
    return dict(status='transfer_rotation_canceled' if verified_cancel else 'attitude_trace_recorded',
                samples=len(trace['samples']),first_rotation_violation=trigger,
                **({'max_observed_rotation_rad':max(row['rotation_rad'] for row in trace['samples'])}
                   if trace['samples'] else {}),
                cancellation=trace['cancel'],terminal=terminal,trace_sha256=digest(file),
                goal_sha256=digest(run/'gazebo_transfer_goal.json'),
                launch_sha256=digest(run/'launch.log'),
                **({'acceleration_scaling':GENTLE_TRANSFER_ACCELERATION} if gentle else {}),
                planned_startup_peak_joint_acceleration_rad_s2=startup_acceleration(path['points']),
                transfer=transfer,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    value = audit(args.run)
    atomic(args.output,value)
    print({k:v for k,v in value.items() if k!='transfer'})
