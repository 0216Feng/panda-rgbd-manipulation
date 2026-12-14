"""Screen audited descent endpoints under the nominal detached/open scene."""
import argparse
from hashlib import sha256
from math import dist, isfinite
from pathlib import Path
import subprocess

from audit_vertical import digest, read
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE


def run(args):
    prior = read(args.endpoints / 'independent_audit.json')
    audit = read(args.edge_audit)['nominal_120mm']
    plan = prior['plan']
    if (plan['policy'] != 'loaded_endpoint_upright_intermediate_v1'
            or audit['vertical']['height_m'] != .12 or digest(args.parameters) != plan['parameters_sha256']
            or not audit['accepted']):
        raise ValueError('expected audited nominal-height descent and exact parameters')
    out = args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('select new local runs directory')
    hashes = read(args.endpoints / 'solver_rows.json')['collision_inputs_sha256']
    ids = audit['accepted']
    if len(ids) != len(set(ids)) or not 1 <= len(ids) <= 20:
        raise ValueError('invalid endpoint inventory')
    schedule = []
    for ident in ids:
        if ident not in prior['eligible'] or audit['result']['branches'][ident]['collisions'] != 0:
            raise ValueError('endpoint was not admitted by descent audit')
        index = ident.split('-')[0]
        for name in (f'{ident}.cdr', f'scene-{index}.cdr'):
            if digest(args.endpoints / name) != hashes[name]:
                raise ValueError(f'audited input changed: {name}')
        schedule.append(f'{ident} {index}')
    out.mkdir()
    layout = out / 'schedule.txt'
    layout.write_text('\n'.join(schedule) + '\n')
    atomic(out / 'plan.json', dict(policy='nominal_detached_open_start_v1', finger_position_m=.035,
        source_phase='READY_WORLD', private_phase='RELEASED_CLEARANCE',
        nominal_pose_from_exact_loaded_fk=True, fresh_physical_release_measured=False,
        minimum_clearance_m=MIN_SUFFIX_CLEARANCE, endpoints_sha256=digest(args.endpoints / 'independent_audit.json'),
        edge_audit_sha256=digest(args.edge_audit), checker_sha256=digest(args.checker),
        parameters_sha256=digest(args.parameters), commands=False, qualification=False))
    with (out / 'checker.log').open('x') as log:
        subprocess.run([str(args.checker.resolve()), str(args.endpoints.resolve()), str(layout),
                        '--released-start', '--ros-args', '--params-file', str(args.parameters.resolve())],
                       check=True, timeout=30, stdout=log, stderr=subprocess.STDOUT)
    rows = {}
    center = [plan['center']['position'][axis] for axis in 'xyz']
    for line in (out / 'checker.log').read_text().splitlines():
        if not line.startswith('RELEASE '):
            continue
        _, key, x, y, z, status, gap, body, obj = line.split()
        actual = [float(c) for c in (x, y, z)]
        if (key not in ids or key in rows or not all(isfinite(v) for v in actual)
                or dist(actual, center) > 2e-5 or status not in ('CLEAR', 'COLLISION')):
            raise ValueError('invalid release state witness')
        distance = None if gap == 'NA' else float(gap)
        if (status == 'COLLISION') != (distance is None) or distance is not None and (
                not isfinite(distance) or distance < 0. or 'NA' in (body, obj)):
            raise ValueError('invalid released-world clearance')
        rows[key] = dict(center_xyz_m=actual, yaw_deg=prior['eligible'][key]['yaw_deg'],
            candidate=prior['eligible'][key]['candidate'], collision=status=='COLLISION',
            minimum_world_clearance_m=distance, closest_pair=[body, obj] if distance is not None else None,
            accepted=distance is not None and distance >= MIN_SUFFIX_CLEARANCE)
    if list(rows) != ids:
        raise ValueError('release endpoint coverage differs')
    atomic(out / 'result.json', dict(rows=rows, checker_log_sha256=digest(out / 'checker.log'),
        schedule_sha256=digest(layout), checked=len(rows), accepted=sum(r['accepted'] for r in rows.values()),
        physical_release_verified=False, retreat_verified=False, home_verified=False, qualification=False))
    print(rows, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('endpoints', 'edge-audit', 'parameters', 'checker', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    run(parser.parse_args())
