"""Distinguish missing depth deliveries from losses in the pairing logic."""
import argparse
from pathlib import Path
from statistics import median

from audit_overhead_reference import digest, read
from fuse_side_depth import MAX_SKEW_NS, match
from panda_manipulation.resumable_experiment import atomic
from reference_lease import AGE_NS


def stream(rows,floor):
    previous = 0
    stamps, delays = [], []
    for row in rows:
        ns,ros,wall = (row[k] for k in ('stamp_ns','ros_receipt_ns','monotonic_receipt_ns'))
        if not all(type(t) is int for t in (ns,ros,wall)) or wall<=previous:
            raise ValueError('non-increasing monotonic callback receipts')
        previous = wall
        if row['eligible']:
            if not ((stamps[-1] if stamps else floor)<ns and 0<=ros-ns<=AGE_NS):
                raise ValueError('eligible frame is stale or repeated')
            stamps.append(ns)
            delays.append(ros-ns)
    gaps = [b-a for a,b in zip(stamps,stamps[1:])]
    return dict(total_callbacks=len(rows),eligible_stamps_ns=stamps,
                median_acquisition_gap_ns=median(gaps) if gaps else None,
                max_acquisition_gap_ns=max(gaps,default=None),
                max_acquisition_to_callback_ns=max(delays,default=None))


def audit(run):
    result = read(run/'result.json')
    if not result['strict_shutdown'] or result['physical_grasp'] or result['qualification']:
        raise ValueError('expected a clean observation-only run')
    output = {}
    for phase in ('pre_approach','endpoint'):
        transport = run/f'{phase}_depth_transport.json'
        raw = read(transport)
        receipt = read(run/f'{phase}_pairing.json')
        floor = raw['floor_ns']
        if (raw['used_for_control'] or floor!=receipt['floor_ns']
                or len(raw['arrivals'])!=2 or receipt['max_skew_ns']!=MAX_SKEW_NS):
            raise ValueError('transport trace has the wrong policy or window')
        feeds = [stream(rows,floor) for rows in raw['arrivals']]
        stamps = [r['eligible_stamps_ns'] for r in feeds]
        observed = [list(pair['stamps_ns']) for pair in read(run/f'{phase}_fused_depth.json')['pairs']]
        if ([len(s) for s in stamps]!=receipt['observed_frames'] or len(observed)!=receipt['selected_pairs']
                or any(a not in stamps[0] or b not in stamps[1] for a,b in observed)):
            raise ValueError('transport and selected depth pairs disagree')
        possible = [[a['stamp_ns'],b['stamp_ns']] for a,b in match(
            *[[dict(stamp_ns=t) for t in source] for source in stamps])]
        output[phase] = dict(transport_sha256=digest(transport),streams=feeds,
            selected_pairs=observed, maximum_ordered_pairs_from_eligible_receipts=possible,
            observed_used_all_possible_pairs=len(possible)==len(observed))
    return dict(policy='dual_depth_transport_readback_v1', phases=output, used_for_control=False,
                qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    for name,phase in report['phases'].items():
        print(name, [s['total_callbacks'] for s in phase['streams']],
              len(phase['selected_pairs']),len(phase['maximum_ordered_pairs_from_eligible_receipts']))
