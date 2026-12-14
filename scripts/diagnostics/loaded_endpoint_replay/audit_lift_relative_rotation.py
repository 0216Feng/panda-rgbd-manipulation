"""Bound object rotation relative to the hand from archived joint feedback."""
import argparse
from math import dist, isfinite, pi
from pathlib import Path
import sys

import yaml

from audit_lift_motion_trace import audit as audit_trace
from audit_overhead_reference import digest, read
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic


def rotation_bounds(object_angle, hand_angle):
    if not all(isfinite(x) and 0. <= x <= pi for x in (object_angle, hand_angle)):
        raise ValueError('invalid rotation magnitude')
    return [abs(object_angle-hand_angle), min(pi, object_angle+hand_angle)]


def audit_run(run, fk, parameters_sha):
    audited = audit_trace(run)
    closure = read(run/'live_closure_result.json')
    if closure['parameters_sha256'] != parameters_sha:
        raise ValueError('FK parameters do not match the measured closure checker')
    output = read(run/'gazebo_lift_result.json')
    path = run/'gazebo_lift_motion_trace.json'
    trace = read(path)
    if audited['trace_sha256'] != digest(path):
        raise ValueError('lift trace changed after the source audit')
    req = read(run/'gazebo_lift_prediction_request.json')
    joint_state = req['start_state']['joint_state']
    state = dict(zip(joint_state['name'], joint_state['position'], strict=True))
    orientation = req['waypoints'][0]['orientation']
    reference = [*output['hand_before_m'], *(orientation[key] for key in 'xyzw')]
    zero = [0., 0., 0.]
    start_residual = fk.residual([state[j] for j in ARM], reference)
    if not all(isfinite(x) for x in start_residual) or dist(start_residual[:3], zero) > 1.e-5 \
            or dist(start_residual[3:], zero) > 1.e-5:
        raise ValueError('archived FK at the measured start does not match planned lift reference')
    rows = []
    for sample in trace['samples']:
        if 'arm_positions_rad' not in sample:
            continue
        hand_angle = dist(fk.residual(sample['arm_positions_rad'], reference)[3:], zero)
        object_angle = rotation_distance(trace['object_reference']['pose'], sample['pose'])
        rows.append(dict(elapsed_ns=sample['elapsed_ns'], hand_rotation_rad=hand_angle,
                         object_rotation_rad=object_angle,
                         relative_rotation_bounds_rad=rotation_bounds(object_angle, hand_angle),
                         joint_age_ns=trace['dispatch_ns']+sample['elapsed_ns']-sample['joint_stamp_ns']))
    if not rows:
        raise ValueError('no joint-pose sample pairs available')
    crossing = audited['motion']['first_rotation_over_5deg_ns']
    return dict(trace_sha256=audited['trace_sha256'], samples=len(rows),
                unmatched_pose_samples=len(trace['samples'])-len(rows),
                maximum_observed_joint_age_ns=max(row['joint_age_ns'] for row in rows),
                max_sampled_hand_rotation_rad=max(row['hand_rotation_rad'] for row in rows),
                at_first_object_rotation_over_5deg=next((r for r in rows if r['elapsed_ns']==crossing),None),
                largest_sampled_relative_lower_bound=max(rows,key=lambda r:r['relative_rotation_bounds_rad'][0]),
                qualification=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, nargs='+', required=True)
    for key in ('parameters', 'fk-build', 'output'):
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    parameters_sha = digest(args.parameters)
    results = dict(policy='sampled_relative_rotation_metric_bounds_v1', parameters_sha256=parameters_sha,
                   fk_binary_sha256=digest(Path(endpoint_fk.__file__)), causal_claim=False, qualification=False,
                   runs={run.name: audit_run(run, fk, parameters_sha) for run in args.runs})
    atomic(args.output, results)
    print(results['runs'])


if __name__ == '__main__':
    main()
