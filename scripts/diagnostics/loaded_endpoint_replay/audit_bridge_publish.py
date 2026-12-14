"""Attribute stamp gaps across native, bridge publish and ROS observations."""
import argparse
import re
from pathlib import Path

from audit_overhead_reference import digest
from audit_three_depth_probes import TOPICS, audit as audit_probes, probe, window
from panda_manipulation.resumable_experiment import atomic


PATTERN = re.compile(r'\[(?:parameter_bridge|env)-\d+\] DEPTH_PUBLISH (/\S+) (\d+) (\d+)')


def partition(native, published, cpp, python):
    return dict(native_count=len(native), published_count=len(published),
                cpp_count=len(cpp), python_count=len(python),
                native_not_published_ns=sorted(native-published),
                published_not_native_ns=sorted(published-native),
                published_neither_ros_ns=sorted(published-cpp-python),
                cpp_without_publish_ns=sorted(cpp-published),
                python_without_publish_ns=sorted(python-published))


def publish_stamps(log):
    stamps = {topic:[] for topic in TOPICS}
    failures = {topic:[] for topic in TOPICS}
    publishers = {}
    for line in log.read_text().splitlines():
        for topic in TOPICS:
            if f'Creating GZ->ROS Bridge: [{topic} ' in line:
                owner = line.split(']',1)[0]
                if topic in publishers:
                    raise ValueError(f'duplicate diagnostic publisher: {topic}')
                publishers[topic] = owner
        if 'DEPTH_PUBLISH' not in line:
            continue
        match = PATTERN.fullmatch(line.strip())
        if not match or match[1] not in stamps:
            raise ValueError(f'malformed publish record: {line}')
        topic,ns,code = match[1],int(match[2]),int(match[3])
        if line.split(']',1)[0] != publishers.get(topic):
            raise ValueError('publish record did not come from the declared diagnostic bridge')
        if code:
            failures[topic].append([ns,code])
        else:
            stamps[topic].append(ns)
    return stamps,failures


def audit(run):
    from audit_overhead_reference import read

    result = audit_probes(run)
    plan = read(run/'plan.json')
    log = run/'launch.log'
    stamps,failures = publish_stamps(log)
    native,_ = probe(run/'native_depth.csv')
    cpp,_ = probe(run/'ros_depth.csv')
    output = {}
    for phase,info in result['phases'].items():
        floor,ceiling = info['floor_ns'],info['ceiling_ns']
        raw = read(run/f'{phase}_depth_transport.json')
        topics = {}
        for topic,rows in zip(TOPICS,raw['arrivals'],strict=True):
            row = partition(*(window(values,floor,ceiling) for values in (
                native[topic],stamps[topic],cpp[topic],[r['stamp_ns'] for r in rows])))
            if not row['published_count']:
                raise ValueError(f'publish probe has no coverage: {phase}/{topic}')
            row['publish_errors'] = [item for item in failures[topic] if floor<item[0]<=ceiling]
            topics[topic] = row
        output[phase] = topics
    return dict(policy='depth_publish_boundary_v1', bridge_publish_probe_sha256=plan['bridge_publish_probe_sha256'],
                launch_log_sha256=digest(log), phases=output, independent_subscribers=result,
                publish_success_is_not_delivery=True, used_for_control=False, qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    result = audit(args.run)
    atomic(args.output,result)
    for name,topics in result['phases'].items():
        for topic,row in topics.items():
            print(name,topic,{k:len(v) if isinstance(v,list) else v for k,v in row.items()})
