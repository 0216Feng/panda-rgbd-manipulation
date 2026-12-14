"""Verify the stationary hold timeline against independently audited lift evidence."""
import argparse
from math import dist
from pathlib import Path

from audit_gazebo_probe_lift import audit as audit_lift
from audit_overhead_reference import digest, read
from gazebo_lift_hold import grade
from gazebo_loaded_transfer import attitude_sample
from panda_manipulation.resumable_experiment import atomic


def audit(run):
    if not read(run/'plan.json').get('gazebo_lift_hold'):
        raise ValueError('expected explicit stationary hold experiment')
    lift = audit_lift(run)
    if not lift.get('verified'):
        if (run/'gazebo_lift_hold.json').exists():
            raise ValueError('hold exists despite a failed prerequisite')
        displacement_error = (dist(lift['hand_delta_m'],lift['object_delta_m'])
                              if 'hand_delta_m' in lift else None)
        return dict(status='hold_not_started',lift=lift,coupling_error_m=displacement_error,
                    transfer_commanded=False,qualification=False)
    path = run/'gazebo_lift_hold.json'
    hold = read(path)
    log = (run/'launch.log').read_text()
    before = read(run/'gazebo_lift_result.json')['object_after']
    if (hold['object_reference']!=before or log.count('[panda_arm_controller]: Received new action goal')!=3
            or log.count('[panda_hand_controller]: Received new action goal')!=1
            or hold['transfer_commanded'] or hold['qualification']):
        raise ValueError('stationary hold sent motion or used a different reference')
    rows = hold['samples']
    last = before['received_monotonic_s']
    joint_drifts = []
    for row in rows:
        stamp = row['received_monotonic_s']
        model = attitude_sample(before['pose'],row['pose'],stamp,row['elapsed_ros_ns'])
        now = hold['reference_ros_ns']+row['elapsed_ros_ns']
        if (stamp<=last or any(row[k]!=value for k,value in model.items())
                or any(not 0<=now-t<=200_000_000 for t in row['bilateral_stamps'])):
            raise ValueError('hold sensor witness does not replay')
        last = stamp
        if 'arm_positions_rad' in row:
            if 'joint_stamp_ns' in row and not 0<=now-row['joint_stamp_ns']<=250_000_000:
                raise ValueError('hold joint feedback is not fresh')
            joint_drifts.append(dist(hold['start_arm_rad'],row['arm_positions_rad']))
    computed = grade(rows)
    drift = dist(hold['start_arm_rad'],hold['end_arm_rad'])
    if computed!=hold['summary'] or drift!=hold['end_joint_drift_rad'] or (
            (drift<=.001)!=hold['arm_stationary_at_endpoints']):
        raise ValueError('hold verdict differs')
    max_drift = max(joint_drifts,default=None)
    return dict(**computed,end_joint_drift_rad=drift,max_sampled_joint_drift_rad=max_drift,
                joint_witness_samples=len(joint_drifts),
                stationary_sampled=(len(joint_drifts)==len(rows)>0 and max_drift<=.001 and drift<=.001),
                bilateral_witness_samples=sum(bool(row['bilateral_stamps']) for row in rows),
                hold_sha256=digest(path),lift=lift,transfer_commanded=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    value = audit(args.run)
    atomic(args.output,value)
    print({k:v for k,v in value.items() if k!='lift'})
