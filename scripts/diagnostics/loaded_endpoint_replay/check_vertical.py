"""Continue each exact, clear endpoint upward through fixed Cartesian samples."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from run import read, solve


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('endpoints', 'parameters', 'build', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--step-mm', type=int, choices=(1, 5), default=5)
    parser.add_argument('--extend-from', type=Path,
                        help='replay clear 50 mm branches at 1 mm up to the nominal pre-place height')
    args = parser.parse_args()
    step_m = args.step_mm / 1000.
    joint_step_limit = .15 * args.step_mm / 5.
    base, out = args.endpoints, args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('select a new local runs directory')
    prior = read(base / 'independent_audit.json')
    plan = prior['plan']
    if (plan['policy'] != 'loaded_endpoint_upright_intermediate_v1'
            or digest(base / 'result.json') != prior['result_sha256']
            or digest(base / 'solver_rows.json') != prior['solver_rows_sha256']
            or digest(args.parameters) != plan['parameters_sha256']):
        raise ValueError('expected audited intermediate endpoint experiment')
    files = read(base / 'solver_rows.json')['collision_inputs_sha256']
    binary = args.build.resolve() / 'check_loaded_endpoint'
    if digest(binary) != plan['binary_sha256']:
        raise ValueError('exact checker binary changed')
    sys.path.insert(0, str(args.build.resolve()))
    import endpoint_fk

    params = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    fk = endpoint_fk.EndpointFk(params['robot_description'])
    lim = plan['domains']
    low, high = np.array(lim['lower_bounds']), np.array(lim['upper_bounds'])
    selected = list(prior['eligible'])
    extension = None
    height_mm = 50
    if args.extend_from:
        from audit_vertical import audit
        from panda_manipulation.shared_nominal_geometry import SPEC
        extension = audit(args.extend_from, base)
        if args.step_mm != 1 or extension['sample_spacing_m'] != .001 or extension['height_m'] != .05:
            raise ValueError('only an audited 50 mm continuation can seed the 1 mm extension')
        selected = extension['sampled_clear']
        height_mm = round(SPEC['pre_place_height_m'] * 1000)
    steps = height_mm // args.step_mm
    if not 1 <= len(selected) <= 100 or len(selected)*(steps+1) > 1452:
        raise ValueError('unexpected endpoint inventory')
    out.mkdir()
    atomic(out / 'plan.json', dict(policy='exact_vertical_endpoint_continuation_v1',
        endpoint_audit_sha256=digest(base / 'independent_audit.json'), checker_sha256=digest(binary),
        script_sha256=digest(Path(__file__)), step_m=step_m, steps=steps, max_joint_l2_step_rad=joint_step_limit,
        tested_ids=selected, extension=extension, continuous_collision_proof=False, commands=False))
    schedule, all_paths = [], {}
    for ident in selected:
        evidence = prior['eligible'][ident]
        scene_idx = ident.split('-')[0]
        scene = f'scene-{scene_idx}.cdr'
        request = f'{ident}.cdr'
        if any(digest(base / key) != files[key] for key in (scene, request)):
            raise ValueError('audited collision input changed')
        if not (out / scene).exists():
            (out / scene).write_bytes((base / scene).read_bytes())
        req = deserialize_message((base / request).read_bytes(), Query.Request)
        joints = req.start_state.joint_state
        arm_indices = [joints.name.index(k) for k in ARM]
        seed = np.array([joints.position[k] for k in arm_indices])
        if seed.tolist() != evidence['joints']:
            raise ValueError('endpoint joints differ from audited solution')
        pose = req.waypoints[0]
        origin = pose.position.z
        goal = [pose.position.x, pose.position.y, origin, pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w]
        rows = []
        for i in range(steps + 1):
            goal[2] = origin + step_m*i
            if i:
                answer = solve(fk, goal, seed, low, high)
                change = float(np.linalg.norm(np.array(answer['joints']) - seed))
                if not answer['kinematic'] or change > joint_step_limit:
                    rows.append(dict(step=i, admitted=False, kinematic=answer['kinematic'], joint_step_rad=change))
                    break
                seed = np.array(answer['joints'])
            else:
                change = 0.
            case = f'{ident}-{i}'
            pose.position.z = goal[2]
            for k, q in zip(arm_indices, seed):
                joints.position[k] = q
            if extension and i <= 50:
                original = deserialize_message((args.extend_from / f'{case}.cdr').read_bytes(), Query.Request)
                if req != original:
                    raise ValueError('extension changed the already-audited prefix')
            data = bytes(serialize_message(req))
            (out / f'{case}.cdr').write_bytes(data)
            rows.append(dict(step=i, admitted=True, joint_step_rad=change, request_sha256=sha256(data).hexdigest()))
            schedule.append(f'{case} {scene_idx}')
        all_paths[ident] = rows
    (out / 'schedule.txt').write_text('\n'.join(schedule) + '\n')
    with (out / 'checker.log').open('x') as log:
        for offset in range(0, len(schedule), 1200):
            chunk = out / f'schedule-{offset}.txt'
            chunk.write_text('\n'.join(schedule[offset:offset+1200]) + '\n')
            subprocess.run([str(binary), str(out), str(chunk), '--ros-args',
                            '--params-file', str(args.parameters.resolve())], timeout=75, check=True,
                           stdout=log, stderr=subprocess.STDOUT)
    reports = {}
    for line in (out / 'checker.log').read_text().splitlines():
        if line.startswith('ENDPOINT '):
            _, key, pos, rot, bounded, collision, *contacts = line.split()
            if key in reports or bounded != '1' or collision not in ('0', '1') or not (
                    0. <= float(pos) <= 1e-5 and 0. <= float(rot) <= 1e-5):
                raise ValueError('invalid sampled state or independent FK')
            reports[key] = dict(collision=collision == '1', contacts=contacts)
    if list(reports) != [row.split()[0] for row in schedule]:
        raise ValueError('checked samples differ from schedule')
    passed = []
    for ident, rows in all_paths.items():
        for row in rows:
            if row['admitted']:
                row.update(reports[f"{ident}-{row['step']}"])
        if rows[0]['collision']:
            raise ValueError('original exact endpoint did not reproduce')
        if len(rows) == steps + 1 and all(r['admitted'] and not r['collision'] for r in rows):
            passed.append(ident)
    atomic(out / 'result.json', dict(paths=all_paths, samples=len(reports), sampled_clear=passed,
                                    continuous_collision_proof=False, commands=False, qualification=False))
    print(f'{len(passed)}/{len(all_paths)} branches clear at all {steps+1} fixed samples; no execution', flush=True)


if __name__ == '__main__':
    main()
