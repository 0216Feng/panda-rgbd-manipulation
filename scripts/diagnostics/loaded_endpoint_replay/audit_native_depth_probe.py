"""Compare original Transport and ROS arrivals by acquisition stamp in the same run."""
import argparse
import csv
from pathlib import Path
from statistics import median

from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic


TOPICS = ('/side_metric/points','/near_top_metric/points')


def summarize(native, ros, floor, ceiling):
    if not 0<floor<ceiling:
        raise ValueError('missing bounded acquisition window')
    native = sorted({t for t in native if floor<t<=ceiling})
    ros = sorted({t for t in ros if floor<t<=ceiling})
    matched = set(native)&set(ros)
    def gaps(values):
        delta = [(b-a)/1e9 for a,b in zip(values,values[1:])]
        return dict(median_s=median(delta) if delta else None,max_s=max(delta,default=None))
    return dict(native_unique=len(native),ros_unique=len(ros),matched=len(matched),
                observed_only_native_ns=sorted(set(native)-matched),
                observed_only_ros_ns=sorted(set(ros)-matched),
                native_gaps=gaps(native),ros_gaps=gaps(ros))


def conclusion(topics):
    side,top = (topics[key] for key in TOPICS)
    if not side['native_unique'] or not top['native_unique'] or not top['ros_unique']:
        return 'insufficient_positive_controls'
    if side['native_unique']*2 < side['ros_unique']:
        return 'native_probe_incomplete'
    return 'inspect_matched_and_unmatched_stamps'


def audit(run):
    log = run/'native_probe.log'
    result = read(run/'result.json')
    if (log.read_text().strip()!='SUBSCRIBED' or not result['strict_shutdown']
            or result['physical_grasp'] or result['qualification']):
        raise ValueError('native probe or movement isolation did not pass')
    file = run/'native_depth.csv'
    samples = {topic:[] for topic in TOPICS}
    sizes = {topic:set() for topic in TOPICS}
    with file.open(newline='') as stream:
        for topic, stamp, size in csv.reader(stream):
            if topic not in samples or int(stamp)<=0 or int(size)<=0:
                raise ValueError('invalid native probe row')
            samples[topic].append(int(stamp))
            sizes[topic].add(int(size))
    phases = {}
    for phase in ('pre_approach','endpoint'):
        trace = run/f'{phase}_depth_transport.json'
        record = read(trace)
        if record['used_for_control'] is not False:
            raise ValueError('expected observation-only callback trace')
        phase_topics = {}
        for topic, rows in zip(TOPICS,record['arrivals'],strict=True):
            phase_topics[topic] = summarize(samples[topic],[r['stamp_ns'] for r in rows],
                                            record['floor_ns'],record['ceiling_ns'])
        phases[phase] = dict(trace_sha256=digest(trace),topics=phase_topics,
                             evidence_check=conclusion(phase_topics))
    return dict(policy='native_vs_ros_depth_timestamps_v1',native_sha256=digest(file),
                plan_sha256=digest(run/'plan.json'), result_sha256=digest(run/'result.json'),
                probe_log_sha256=digest(log),
                payload_sizes_bytes={topic:sorted(value) for topic,value in sizes.items()},
                phases=phases, native_probe_is_an_additional_subscriber=True,
                sender_publications_not_instrumented=True, used_for_control=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    for phase,data in report['phases'].items():
        for topic,row in data['topics'].items():
            print(phase,topic,row['native_unique'],row['ros_unique'],row['matched'],row['native_gaps'])
