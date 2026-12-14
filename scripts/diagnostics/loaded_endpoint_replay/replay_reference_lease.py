"""Replay bounded reference eligibility on archived acquisition clocks."""
import argparse
from pathlib import Path

from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic
from reference_lease import ACQUIRE_NS, AGE_NS, ReferenceLease, baseline_from_audit


def replay(report, *, enabled=True):
    endpoint = report['depth']['stages']['endpoint']
    floor = endpoint['pairing']['floor_ns']
    pairs = {tuple(row['stamps_ns']):row for row in endpoint['report']['pairs']}
    lease = ReferenceLease(enabled=enabled)
    lease.start(baseline_from_audit(report),floor)
    states = [dict(event='start', now_ns=floor, **lease.snapshot(floor))]
    now = floor
    for row in report['endpoint_pairs']:
        stamps = (row['rgb_stamp_ns'],*row['depth_stamps_ns'])
        pair = pairs[tuple(stamps[1:])]
        # Optimistic lower bound on delivery. This cannot prove runtime latency.
        now = max(now,*stamps)
        lease.observe(now,stamps,pair.get('center_m') if pair['valid'] else None,
                      overhead_refused=row['rgb_accepted'] is False)
        states.append(dict(event='triple',now_ns=now,stamps_ns=stamps,**lease.snapshot(now)))
    now += ACQUIRE_NS
    states.append(dict(event='no_more_frames',now_ns=now,**lease.snapshot(now)))
    return dict(used_for_control=False, closure_authorized=False,
                acquired=any(row['state']=='CANDIDATE' for row in states), timeline=states)


def archived_replays(paths):
    runs = {}
    for path in paths:
        envelope = read(path)
        report = envelope.get('comparison',envelope)
        if report['used_for_control'] or report['closure_authorized'] or report['qualification']:
            raise ValueError(f'expected observation-only evidence: {path}')
        if path.name in runs:
            raise ValueError('duplicate report filename')
        result = replay(report)
        first = next((row for row in result['timeline'] if row['event']=='triple'),None)
        start = result['timeline'][0]['now_ns']
        runs[path.name] = dict(source_sha256=digest(path), batch_comparison_passed=report['comparison_passed'],
                               first_triple_after_floor_ns=(first['now_ns']-start if first else None),
                               enabled=result, default_off=replay(report,enabled=False))
    return dict(policy='bounded_silhouette_reference_replay_v1', age_ns=AGE_NS,
                acquisition_deadline_ns=ACQUIRE_NS, delivery_clock='latest_acquisition_optimistic',
                runs=runs, used_for_control=False,closure_authorized=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reports',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = archived_replays(args.reports)
    atomic(args.output,result)
    for name,run in result['runs'].items():
        tail = run['enabled']['timeline'][-1]
        print(f"{name}: candidate={run['enabled']['acquired']}, terminal={tail['state']}, {tail['reason']}")
