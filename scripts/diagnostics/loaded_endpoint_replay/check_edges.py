"""Replay fixed, audited vertical joint edges; never build a controller command."""
import argparse
from math import ceil, isfinite
from pathlib import Path
import subprocess

from audit_vertical import audit, digest, joints, read, request
from panda_manipulation.resumable_experiment import atomic


def check(args):
    out = args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('select a new local runs directory')
    prior = audit(args.vertical, args.endpoints)
    endpoint = read(args.endpoints / 'independent_audit.json')
    if prior['sample_spacing_m'] != .001 or prior['height_m'] not in (.05, .12) or (
            digest(args.parameters) != endpoint['plan']['parameters_sha256']):
        raise ValueError('expected audited 1 mm samples and exact model parameters')
    steps = round(prior['height_m'] / .001)
    paths = read(args.vertical / 'result.json')['paths']
    selected = prior['sampled_clear']
    if not 1 <= len(selected) <= 20:
        raise ValueError('unexpected original branch count')
    schedule, expected, sources = [], {}, {}
    for ident in selected:
        scene = ident.split('-')[0]
        filename = f'scene-{scene}.cdr'
        sources[filename] = digest(args.vertical / filename)
        if len(paths[ident]) != steps + 1:
            raise ValueError('branch missing fixed sampled states')
        current = joints(request(args.vertical / f'{ident}-0.cdr'))
        for i in range(steps):
            first, last = f'{ident}-{i}', f'{ident}-{i+1}'
            name = f'{last}.cdr'
            following = joints(request(args.vertical / name))
            dense_count = max(4, ceil(max(abs(a-b) for a, b in zip(current, following))/.001)) + 1
            expected[first] = dense_count
            schedule.append(f'{first} {scene} {last}')
            current = following
    out.mkdir()
    atomic(out / 'plan.json', dict(policy='fixed_vertical_joint_edge_recheck_v1',
        exact_input_audit=prior, model_parameters_sha256=digest(args.parameters),
        checker_sha256=digest(args.checker), script_sha256=digest(Path(__file__)), scene_sha256=sources,
        min_divisions=4, max_joint_axis_step_rad=.001, cartesian_tolerance_m=1e-5,
        orientation_tolerance_rad=1e-5, commands=False, qualification=False))
    manifest = out / 'schedule.txt'
    manifest.write_text('\n'.join(schedule) + '\n')
    with (out / 'checker.log').open('x') as log:
        subprocess.run([str(args.checker.resolve()), str(args.vertical.resolve()), str(manifest),
                        '--edges', '--ros-args', '--params-file', str(args.parameters.resolve())],
                       stdout=log, stderr=subprocess.STDOUT, timeout=150, check=True)
    checked = {}
    for line in (out / 'checker.log').read_text().splitlines():
        if not line.startswith('EDGE '):
            continue
        _, key, n, collisions, pos, rot, gap, body, obstacle = line.split()
        n, collisions = int(n), int(collisions)
        pos, rot = float(pos), float(rot)
        gap = None if gap == 'NA' else float(gap)
        if (key in checked or n != expected[key] or not 0 <= collisions <= n
                or not all(isfinite(v) and v >= 0. for v in (pos, rot))
                or (gap is None) != (collisions == n) or gap is not None and not isfinite(gap)):
            raise ValueError('malformed or inconsistent edge evidence')
        checked[key] = dict(states=n, collisions=collisions, position_error_m=pos,
                            rotation_error_rad=rot, world_clearance_m=gap, pair=[body, obstacle])
    if list(checked) != list(expected):
        raise ValueError('edge coverage differs')
    summary = {}
    for ident in selected:
        edges = [checked[f'{ident}-{i}'] for i in range(steps)]
        clear = [row for row in edges if row['world_clearance_m'] is not None]
        closest = min(clear, key=lambda row: row['world_clearance_m']) if clear else None
        summary[ident] = dict(samples=sum(row['states'] for row in edges),
            collisions=sum(row['collisions'] for row in edges),
            max_position_error_m=max(row['position_error_m'] for row in edges),
            max_rotation_error_rad=max(row['rotation_error_rad'] for row in edges),
            minimum_world_clearance_m=closest['world_clearance_m'] if closest else None,
            closest_pair=closest['pair'] if closest else None)
    atomic(out / 'result.json', dict(branches=summary, edges=len(checked),
        sampled_states=sum(r['states'] for r in checked.values()),
        commands=False, continuous_proof=False, qualification=False,
        checker_log_sha256=digest(out / 'checker.log'), schedule_sha256=digest(manifest)))
    print(summary)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('vertical', 'endpoints', 'parameters', 'checker', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    check(parser.parse_args())
