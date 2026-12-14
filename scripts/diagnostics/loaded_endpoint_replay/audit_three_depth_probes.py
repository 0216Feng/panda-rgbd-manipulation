"""Read back Gazebo Transport, dedicated C++ ROS, and Python ROS stamp sets."""
import argparse
import csv
from pathlib import Path
from statistics import median

from audit_native_depth_probe import TOPICS
from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic


def window(stamps,floor,ceiling):
    return {stamp for stamp in stamps if floor<stamp<=ceiling}


def compare(native, independent, python):
    def gaps(stamps):
        ordered = sorted(stamps)
        intervals = [(b-a)/1e9 for a,b in zip(ordered,ordered[1:])]
        return dict(median_s=median(intervals) if intervals else None,max_s=max(intervals,default=None))

    return dict(native_count=len(native), independent_ros_count=len(independent), python_ros_count=len(python),
                native_only_ns=sorted(native-independent-python),
                native_and_ros_only_ns=sorted((native&independent)-python),
                native_and_python_only_ns=sorted((native&python)-independent),
                ros_outside_native_ns=sorted((independent|python)-native),
                all_three_count=len(native&independent&python),
                gaps={name:gaps(stamps) for name,stamps in (
                    ('native',native),('independent_ros',independent),('python_ros',python))})


def probe(path):
    stamps = {topic:[] for topic in TOPICS}
    payload = {topic:set() for topic in TOPICS}
    with path.open(newline='') as stream:
        for topic,stamp,size in csv.reader(stream):
            stamp,size = int(stamp),int(size)
            if topic not in stamps or stamp<0 or size<=0:
                raise ValueError('invalid subscription trace')
            stamps[topic].append(stamp)
            payload[topic].add(size)
    return stamps,{topic:sorted(sizes) for topic,sizes in payload.items()}


def audit(run):
    result,plan = (read(run/f'{name}.json') for name in ('result','plan'))
    if (not result['strict_shutdown'] or not result['execution']['approach']['reached']
            or result['physical_grasp'] or result['qualification']
            or result['errors']!=['ValueError: target observation changed after the open approach']):
        raise ValueError('expected clean open approach with original observation refusal')
    launch = (run/'launch.log').read_text()
    if launch.count('[panda_arm_controller]: Received new action goal')!=2 or (
            '[panda_hand_controller]: Received new action goal' in launch):
        raise ValueError('unexpected controller action')
    records,binding,payloads = {},{},{}
    for name in ('native','ros'):
        log,file = run/f'{name}_probe.log',run/f'{name}_depth.csv'
        if 'SUBSCRIBED' not in log.read_text().splitlines():
            raise ValueError(f'{name} probe did not subscribe')
        records[name],payloads[name] = probe(file)
        binding[name] = dict(binary_sha256=plan[f'{name}_depth_probe_sha256'],
                             trace_sha256=digest(file), log_sha256=digest(log))
    phases = {}
    for name in ('pre_approach','endpoint'):
        trace = run/f'{name}_depth_transport.json'
        raw = read(trace)
        floor,ceiling = raw['floor_ns'],raw['ceiling_ns']
        if not 0<floor<ceiling or raw['used_for_control']:
            raise ValueError('invalid observation window')
        topics = {}
        for topic,rows in zip(TOPICS,raw['arrivals'],strict=True):
            native,independent = (window(records[key][topic],floor,ceiling) for key in ('native','ros'))
            python = window((row['stamp_ns'] for row in rows),floor,ceiling)
            topics[topic] = compare(native,independent,python)
            topics[topic]['probes_observed_before_window'] = {
                key:any(0<stamp<=floor for stamp in records[key][topic]) for key in ('native','ros')}
        phases[name] = dict(floor_ns=floor,ceiling_ns=ceiling,python_trace_sha256=digest(trace),topics=topics)
    return dict(policy='native_cpp_python_depth_transport_v1',phases=phases,probes=binding,payload_sizes=payloads,
                result_sha256=digest(run/'result.json'),plan_sha256=digest(run/'plan.json'),
                bridge_publisher_not_instrumented=True,used_for_control=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    for name,phase in report['phases'].items():
        for topic,row in phase['topics'].items():
            print(name,topic,{k:v for k,v in row.items() if k.endswith('_count')})
