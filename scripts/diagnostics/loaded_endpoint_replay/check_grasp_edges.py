"""Check fixed approach and probe edges, without planning or execution."""
import argparse
from math import ceil, isfinite
from pathlib import Path
import subprocess

from audit_grasp_motion import audit
from audit_vertical import digest, read, request
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic


def positions(value):
    state = value['start_state']['joint_state']
    joints = dict(zip(state['name'], state['position']))
    return [joints[k] for k in ARM]


def schedule_rows(motion, evidence, result):
    rows, expected = [], {}
    for branch, modes in evidence['eligible'].items():
        scene = branch.split('-')[0]
        for mode, keys in modes.items():
            for key in keys:
                for phase, end in (('0', 80), ('1', 30)):
                    path = result['paths'][key]['sections'][phase]
                    if len(path) != end+1 or any(not p['admitted'] or p['collision'] for p in path):
                        raise ValueError('audited clear grasp section is incomplete')
                    first = positions(request(motion / f'{key}-{phase}-0.cdr'))
                    for i in range(end):
                        a, b = f'{key}-{phase}-{i}', f'{key}-{phase}-{i+1}'
                        last = positions(request(motion / (b+'.cdr')))
                        n = max(4, ceil(max(abs(x-y) for x,y in zip(first,last))/.001))+1
                        rows.append(f'{a} {scene} {b}')
                        expected[a] = (key, branch, mode, phase, n)
                        first = last
    return rows, expected


def classify(log, expected):
    checked = []
    summary = {}
    for line in log.splitlines():
        if not line.startswith('EDGE '):
            continue
        _, ident, states, collision, pos, rot, distance, body, obj = line.split()
        key, branch, mode, phase, n = expected[ident]
        pos, rot = float(pos), float(rot)
        count, hits = int(states), int(collision)
        gap = None if distance == 'NA' else float(distance)
        if (count != n or not 0 <= hits <= n or not all(isfinite(v) and v >= 0. for v in (pos,rot))
                or (gap is None) != (hits == n) or gap is not None and not isfinite(gap)):
            raise ValueError('invalid edge evidence')
        checked.append(ident)
        row = summary.setdefault(key, dict(branch=branch, mode=mode, phases={} ))
        item = row['phases'].setdefault(phase, dict(states=0, edges=0, collisions=0, max_position_m=0.,
                                                    max_orientation_rad=0., minimum_world_gap_m=None, pair=None))
        item['states'] += n
        item['edges'] += 1
        item['collisions'] += hits
        item['max_position_m'] = max(item['max_position_m'],pos)
        item['max_orientation_rad'] = max(item['max_orientation_rad'],rot)
        if gap is not None and (item['minimum_world_gap_m'] is None or gap < item['minimum_world_gap_m']):
            item.update(minimum_world_gap_m=gap, pair=[body,obj])
    if checked != list(expected):
        raise ValueError('checker did not reproduce the exact schedule')
    for row in summary.values():
        a, b = (row['phases'][p] for p in ('0','1'))
        if (a['edges'], b['edges']) != (80,30):
            raise ValueError('incomplete two-stage coverage')
        for item in (a,b):
            item['admitted'] = (item['collisions'] == 0 and item['minimum_world_gap_m'] is not None
                and max(item['max_position_m'],item['max_orientation_rad']) <= 1e-5)
        row['admitted'] = a['admitted'] and b['admitted']
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('contact','motion','parameters','checker','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args = parser.parse_args()
    out = args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('expected new local run')
    evidence = audit(args.contact,args.motion)
    if digest(args.parameters) != evidence['plan']['parameters_sha256']:
        raise ValueError('robot model parameters differ')
    rows, expected = schedule_rows(args.motion,evidence,read(args.motion/'result.json'))
    if not 1 <= len(rows) <= 1450:
        raise ValueError('bounded checker capacity exceeded')
    out.mkdir()
    schedule, log = out/'schedule.txt', out/'checker.log'
    schedule.write_text('\n'.join(rows)+'\n')
    atomic(out/'plan.json',dict(policy='fixed_grasp_and_probe_edges_v1',
        motion_result_sha256=evidence['result_sha256'], checker_sha256=digest(args.checker),
        parameters_sha256=digest(args.parameters), schedule_sha256=digest(schedule),
        script_sha256=digest(Path(__file__)), cartesian_tolerance_m=1e-5, angular_tolerance_rad=1e-5,
        commands=False, qualification=False))
    with log.open('x') as stream:
        subprocess.run([str(args.checker.resolve()),str(args.motion.resolve()),str(schedule),'--grasp-edges',
            '--ros-args','--params-file',str(args.parameters.resolve())], check=True, timeout=150,
            stdout=stream,stderr=subprocess.STDOUT)
    summary = classify(log.read_text(),expected)
    result = dict(checker_log_sha256=digest(log),summary=summary,edges=len(expected),
        sampled_states=sum(n for *_,n in expected.values()), continuous_proof=False,
        commands=False, qualification=False)
    atomic(out/'result.json',result)
    print({k: v['admitted'] for k,v in summary.items()}, 'sampled states:',result['sampled_states'],flush=True)


if __name__ == '__main__':
    main()
