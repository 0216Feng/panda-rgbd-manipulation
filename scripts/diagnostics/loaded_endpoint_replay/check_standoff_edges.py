"""Audit interpolation on the least-shifted successful path of each original branch."""
import argparse
from math import ceil, isfinite
from pathlib import Path
import subprocess

from audit_vertical import digest, joints, read, request
from panda_manipulation.resumable_experiment import atomic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run', 'audit', 'parameters', 'checker', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    base, out = args.run, args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('expected fresh local output')
    audit = read(args.audit)
    if (digest(base / 'result.json') != audit['result_sha256']
            or digest(args.parameters) != audit['plan']['parameters_sha256']
            or digest(args.checker) != audit['plan']['checker_sha256']):
        raise ValueError('standoff input evidence changed')
    result = read(base / 'result.json')
    chosen = {}
    for key in audit['sampled_descents']:
        old, _, offset = key.rpartition('-')
        if old not in chosen or int(offset) < int(chosen[old].rpartition('-')[2]):
            chosen[old] = key
    if not 1 <= len(chosen) <= 12:
        raise ValueError('unexpected standoff branch count')
    schedule, sizes = [], {}
    for name in chosen.values():
        path = result['paths'][name]
        if len(path) != 121 or any(not p['admitted'] for p in path):
            raise ValueError('candidate lacks full fixed descent')
        previous = None
        for i, row in enumerate(path):
            key = f'{name}-{i}'
            file = base / f'{key}.cdr'
            if row['i'] != i or digest(file) != row['request_sha256']:
                raise ValueError('standoff sample evidence changed')
            current = joints(request(file))
            if previous is not None:
                first = f'{name}-{i-1}'
                sizes[first] = 1 + max(4, ceil(max(abs(a-b) for a,b in zip(previous, current))/.001))
                schedule.append(f"{first} {name.split('-')[0]} {key}")
            previous = current
    out.mkdir()
    manifest = out / 'schedule.txt'
    manifest.write_text('\n'.join(schedule) + '\n')
    atomic(out / 'plan.json', dict(chosen=chosen, standoff_audit_sha256=digest(args.audit),
        checker_sha256=digest(args.checker), schedule_sha256=digest(manifest), commands=False))
    with (out / 'checker.log').open('x') as stream:
        subprocess.run([str(args.checker.resolve()), str(base.resolve()), str(manifest), '--edges',
                       '--ros-args', '--params-file', str(args.parameters.resolve())], stdout=stream,
                       stderr=subprocess.STDOUT, check=True, timeout=150)
    checked = {}
    log = out / 'checker.log'
    for line in log.read_text().splitlines():
        if not line.startswith('EDGE '):
            continue
        _, key, states, collision, pos, rot, gap, body, obstacle = line.split()
        n, hits = int(states), int(collision)
        pos, rot = float(pos), float(rot)
        distance = None if gap == 'NA' else float(gap)
        if (key in checked or n != sizes[key] or not 0 <= hits <= n
                or not all(isfinite(v) and v >= 0. for v in (pos, rot))
                or (distance is None) != (hits == n)
                or distance is not None and not isfinite(distance)):
            raise ValueError('invalid interpolation verdict')
        checked[key] = (n, hits, pos, rot, distance, [body, obstacle])
    if list(checked) != list(sizes):
        raise ValueError('unexpected edge coverage')
    summary = {}
    for name in chosen.values():
        data = [checked[f'{name}-{i}'] for i in range(120)]
        known = [row for row in data if row[4] is not None]
        close = min(known, key=lambda row: row[4]) if known else None
        summary[name] = dict(states=sum(row[0] for row in data), collisions=sum(row[1] for row in data),
            position_error_m=max(row[2] for row in data), rotation_error_rad=max(row[3] for row in data),
            minimum_world_clearance_m=close[4] if close else None, pair=close[5] if close else None)
    accepted = [name for name, row in summary.items() if row['collisions'] == 0
                and max(row['position_error_m'], row['rotation_error_rad']) <= 1e-5]
    atomic(out / 'result.json', dict(summary=summary, accepted=accepted, edges=len(checked),
        checker_log_sha256=digest(log), commands=False, physical_success=False,
        continuous_proof=False, qualification=False))
    print(f'{len(accepted)}/{len(chosen)} pass interpolation at original pose tolerance; no commands')


if __name__ == '__main__':
    main()
