"""Compare existing lifts without treating correlation as a slip diagnosis."""
import argparse
from math import dist
from pathlib import Path

from audit_gazebo_probe_lift import audit
from audit_overhead_reference import digest, read
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic


def compare(runs):
    rows = {}
    for path in runs:
        audited = audit(path)
        lift,close = (read(path/f'gazebo_{stage}_result.json') for stage in ('lift','close'))
        if 'verified' not in audited:
            raise ValueError('expected an independently audited lift')
        obj,hand = (lift[k] for k in ('object_delta_m','hand_delta_m'))
        q = close['finger_positions_m']
        rows[path.name] = dict(verified=audited['verified'],coupling_error_m=dist(hand,obj),
            horizontal_shift_m=dist(obj[:2],[0.,0.]),vertical_shift_m=obj[2],
            orientation_change_rad=rotation_distance(lift['object_before']['pose'],lift['object_after']['pose']),
            left_minus_right_m=q[0]-q[1],bilateral_samples_after_lift=lift['bilateral_samples'],
            lift_result_sha256=digest(path/'gazebo_lift_result.json'))
    return dict(policy='archived_lift_slip_comparison_v1',rows=rows,
                causal_claim=False,new_trials=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    value = compare(args.runs)
    atomic(args.output,value)
    print(value['rows'])
