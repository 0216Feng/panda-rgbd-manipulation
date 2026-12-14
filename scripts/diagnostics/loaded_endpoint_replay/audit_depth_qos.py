"""Compare two reliability policies against the same observed ROS publishes."""
import argparse
from pathlib import Path

from audit_bridge_publish import audit as audit_boundary, publish_stamps
from audit_overhead_reference import digest, read
from audit_three_depth_probes import TOPICS, probe, window
from reference_lease import ACQUIRE_NS, AGE_NS, REQUIRED
from panda_manipulation.resumable_experiment import atomic


def delivery(publishes, observed, floor, ceiling):
    if not publishes:
        raise ValueError('empty publish denominator')
    matched = publishes & observed
    stamps = [floor,*sorted(matched),ceiling]
    gaps = [(b-a)/1e9 for a,b in zip(stamps,stamps[1:])]
    return dict(observed_count=len(observed),matched_count=len(matched),
                delivery_fraction=len(matched)/len(publishes),max_gap_s=max(gaps),
                extra_observed_ns=sorted(observed-publishes))


def exact_depth_timing(left, right, floor):
    """Screen exact-stamp depth pairs only; RGB, delivery latency and fit are untested."""
    pairs = sorted(left & right)
    starts = len(pairs)>=REQUIRED and pairs[REQUIRED-1]-floor<ACQUIRE_NS and all(
        b-a<AGE_NS for a,b in zip(pairs[:REQUIRED-1],pairs[1:REQUIRED]))
    return dict(pair_count=len(pairs), first_after_floor_ns=pairs[0]-floor if pairs else None,
                exact_pairs_meet_acquisition_timing=starts)


def audit(run):
    if read(run/'plan.json').get('compare_depth_qos') is not True:
        raise ValueError('not a declared QoS experiment')
    boundary = audit_boundary(run)
    regular,reliable = (run/name for name in ('ros_depth.csv','ros_depth.csv.reliable'))
    be,sizes = probe(regular)
    rel,rel_sizes = probe(reliable)
    log = run/'launch.log'
    published,_ = publish_stamps(log)
    phases = {}
    for name,item in boundary['independent_subscribers']['phases'].items():
        floor,ceiling = item['floor_ns'],item['ceiling_ns']
        topics, paired = {}, {'best_effort':[], 'reliable':[]}
        for topic in TOPICS:
            p,b,r = (window(data[topic],floor,ceiling) for data in (published,be,rel))
            topics[topic] = dict(published_count=len(p),best_effort=delivery(p,b,floor,ceiling),
                reliable=delivery(p,r,floor,ceiling),reliable_seen_before_window=any(0<t<=floor for t in rel[topic]))
            paired['best_effort'].append(p & b)
            paired['reliable'].append(p & r)
        phases[name] = dict(topics=topics, exact_depth_timing={
            profile:exact_depth_timing(*feeds,floor) for profile,feeds in paired.items()})
    return dict(policy='simultaneous_ros_depth_reliability_v1',history_depth=5,
                trace_sha256=dict(best_effort=digest(regular),reliable=digest(reliable),launch=digest(log)),
                payload_sizes=dict(best_effort=sizes,reliable=rel_sizes),phases=phases,
                runtime_handover_verified=False,used_for_control=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    for phase,topics in report['phases'].items():
        for topic,row in topics['topics'].items():
            print(phase,topic,row)
        print(phase,'exact depth timing',topics['exact_depth_timing'])
