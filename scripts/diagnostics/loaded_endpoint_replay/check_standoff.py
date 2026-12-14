"""Bounded offline hand-depth perturbation without changing the object goal."""
import argparse
from copy import deepcopy
from hashlib import sha256
from math import dist, isfinite
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import Vector3, compose_pose, rotate_vector
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from audit_vertical import digest, read
from run import solve

OFFSETS_MM = (0, 4, 6, 8)


def spec(pose):
    return _pose(message_to_ordereddict(pose))


def object_pose(req):
    payload = req.payload
    local = compose_pose(spec(payload.pose), spec(payload.primitive_poses[0]), 'panda_hand')
    return compose_pose(spec(req.waypoints[0]), local, 'panda_link0')


def shifted_request(original, mm):
    if type(mm) is not int or mm not in OFFSETS_MM:
        raise ValueError('unregistered hand depth')
    req = deepcopy(original)
    if (req.mode != Query.Request.IK or req.header.frame_id != 'panda_link0'
            or req.phase != 'ATTACHED_DESCENT' or req.source_phase != 'READY_WORLD'
            or len(req.waypoints) != 1 or req.payload.header.frame_id != 'panda_hand'
            or req.payload.id != 'target_cube' or len(req.payload.primitive_poses) != 1
            or len(req.start_state.attached_collision_objects) != 1
            or req.start_state.attached_collision_objects[0].object != req.payload):
        raise ValueError('invalid source payload or loaded endpoint')
    if not mm:
        return req
    hand = req.waypoints[0]
    delta = rotate_vector(Vector3(0., 0., -mm/1000.), spec(hand).orientation)
    hand.position.x += delta.x
    hand.position.y += delta.y
    hand.position.z += delta.z
    req.payload.pose.position.z += mm/1000.
    req.start_state.attached_collision_objects[0].object = deepcopy(req.payload)
    before, after = object_pose(original), object_pose(req)
    if (dist(before.position.as_dict().values(), after.position.as_dict().values()) > 1e-10
            or rotation_distance(before.as_dict(), after.as_dict()) > 1e-7):
        raise ValueError('depth perturbation moved the object or changed its orientation')
    return req


def arm(req, values=None):
    js = req.start_state.joint_state
    indices = [js.name.index(k) for k in ARM]
    if values is None:
        return np.array([js.position[k] for k in indices])
    for index, value in zip(indices, values):
        js.position[index] = float(value)


def hand_goal(req):
    p = req.waypoints[0]
    return [*(getattr(p.position, k) for k in 'xyz'), *(getattr(p.orientation, k) for k in 'xyzw')]


def checked_rows(binary, parameters, out, schedule, stem, released=False, *, extra=()):
    result = {}
    for offset in range(0, len(schedule), 1200):
        path = out / f'{stem}-{offset}.txt'
        path.write_text('\n'.join(f'{key} {scene}' for key, scene in schedule[offset:offset+1200]) + '\n')
        command = [str(binary), str(out), str(path), *extra] + (['--released-start'] if released else [])
        log_path = path.with_suffix('.log')
        if hasattr(binary,'check'):
            if extra:raise ValueError('unsupported options for scoped classification session')
            binary.check(parameters,out,path,log_path,'--released-start' if released else None,90)
        else:
            with log_path.open('x') as log:
                subprocess.run(command + ['--ros-args', '--params-file', str(parameters.resolve())],
                               stdout=log, stderr=subprocess.STDOUT, timeout=90, check=True)
        prefix = 'RELEASE' if released else 'ENDPOINT'
        for line in log_path.read_text().splitlines():
            if not line.startswith(prefix + ' '):
                continue
            _, key, *fields = line.split()
            if key in result:
                raise ValueError('duplicate checker result')
            if released:
                x, y, z, status, gap, body, obstacle = fields
                center = list(map(float, (x, y, z)))
                gap = None if gap == 'NA' else float(gap)
                if (not all(isfinite(value) for value in center) or status not in ('CLEAR', 'COLLISION')
                        or (gap is None) != (status == 'COLLISION')
                        or gap is not None and (not isfinite(gap) or gap < 0.)):
                    raise ValueError('invalid detached state report')
                result[key] = dict(center_m=center, collision=status == 'COLLISION',
                    clearance_m=gap, pair=[body, obstacle] if gap is not None else None)
            else:
                pos, rot, bounds, collision, *contacts = fields
                if bounds != '1' or collision not in ('0', '1') or not all(
                        0. <= float(v) <= 1e-5 for v in (pos, rot)):
                    raise ValueError('independent FK or joint limits failed')
                result[key] = dict(pos_m=float(pos), rot_rad=float(rot), collision=collision == '1', contacts=contacts)
    if list(result) != [key for key, _ in schedule]:
        raise ValueError('checker coverage differs')
    return result


def save_request(out, name, req):
    raw = bytes(serialize_message(req))
    (out / f'{name}.cdr').write_bytes(raw)
    return sha256(raw).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('endpoints', 'release-audit', 'parameters', 'build', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    base, out = args.endpoints, args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('expected fresh local output')
    prior = read(base / 'independent_audit.json')
    release = read(args.release_audit)
    original = release['result']['rows']
    plan = prior['plan']
    if (release['plan']['endpoints_sha256'] != digest(base / 'independent_audit.json')
            or plan['parameters_sha256'] != digest(args.parameters) or len(original) != 12):
        raise ValueError('expected audited original release starts and bound model')
    sys.path.insert(0, str(args.build.resolve()))
    import endpoint_fk
    params = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    fk = endpoint_fk.EndpointFk(params['robot_description'])
    low, high = [np.array(plan['domains'][k]) for k in ('lower_bounds', 'upper_bounds')]
    binary = args.build.resolve() / 'check_loaded_endpoint'
    hashes = read(base / 'solver_rows.json')['collision_inputs_sha256']
    out.mkdir()
    atomic(out / 'plan.json', dict(policy='nominal_standoff_release_descent_v1', offsets_mm=list(OFFSETS_MM),
        original_ids=list(original), solver='fixed wrist TRF warm start from original branch',
        endpoint_audit_sha256=digest(base / 'independent_audit.json'), release_audit_sha256=digest(args.release_audit),
        parameters_sha256=digest(args.parameters), checker_sha256=digest(binary),
        clearance_floor_m=MIN_SUFFIX_CLEARANCE, step_m=.001, height_m=.12, commands=False, qualification=False))
    starts, rows, schedule, requests = {}, {}, [], {}
    for ident in original:
        scene = ident.split('-')[0]
        for name in (f'{ident}.cdr', f'scene-{scene}.cdr'):
            if digest(base / name) != hashes[name]:
                raise ValueError('original source message changed')
        scene_path = out / f'scene-{scene}.cdr'
        if not scene_path.exists():
            scene_path.write_bytes((base / scene_path.name).read_bytes())
        req = deserialize_message((base / (ident + '.cdr')).read_bytes(), Query.Request)
        seed = arm(req)
        for mm in OFFSETS_MM:
            name = f'{ident}-{mm}'
            moved = shifted_request(req, mm)
            solved = solve(fk, hand_goal(moved), seed, low, high, float(seed[-1])) if mm else None
            rows[name] = dict(original_id=ident, offset_mm=mm, solve=solved)
            if solved:
                if not solved['kinematic']:
                    continue
                arm(moved, solved['joints'])
            rows[name]['request_sha256'] = save_request(out, name, moved)
            schedule.append((name, scene))
            requests[name] = moved
    loaded = checked_rows(binary, args.parameters, out, schedule, 'loaded')
    clear = [(name, scene) for name, scene in schedule if not loaded[name]['collision']]
    detached = checked_rows(binary, args.parameters, out, clear, 'detached', True)
    for name, value in loaded.items():
        rows[name]['loaded'] = value
    for name, value in detached.items():
        row = rows[name]
        row['detached'] = value
        gap = value['clearance_m']
        if dist(value['center_m'], object_pose(requests[name]).position.as_dict().values()) > 2e-5:
            raise ValueError('detached FK moved the target center')
        if not row['offset_mm'] and (value['collision'] != original[row['original_id']]['collision']
                or gap != original[row['original_id']]['minimum_world_clearance_m']):
            raise ValueError('zero offset did not reproduce archived release start')
        if gap is not None and gap >= MIN_SUFFIX_CLEARANCE:
            starts[name] = requests[name]
    atomic(out / 'endpoint_results.json', dict(rows=rows, release_admitted=list(starts)))
    dense, paths = [], {}
    for name, req in starts.items():
        scene = name.split('-')[0]
        p = req.waypoints[0]
        z = p.position.z
        seed = arm(req)
        path = paths[name] = []
        for j in range(121):
            p.position.z = z + .001*j
            if j:
                answer = solve(fk, hand_goal(req), seed, low, high)
                delta = float(np.linalg.norm(np.array(answer['joints']) - seed))
                if not answer['kinematic'] or delta > .03:
                    path.append(dict(i=j, admitted=False, kinematic=answer['kinematic'], joint_step_rad=delta))
                    break
                seed = np.array(answer['joints'])
                arm(req, seed)
            key = f'{name}-{j}'
            path.append(dict(i=j, admitted=True, request_sha256=save_request(out, key, req)))
            dense.append((key, scene))
    sampled = checked_rows(binary, args.parameters, out, dense, 'descent')
    passed = [name for name, path in paths.items() if len(path) == 121 and all(
        p['admitted'] and not sampled[f"{name}-{p['i']}"]['collision'] for p in path)]
    atomic(out / 'result.json', dict(paths=paths, sampled=sampled, clear_descent=passed,
        release_admitted=list(starts), commands=False, physical_success=False, qualification=False))
    print(f'{len(starts)}/{len(rows)} release-admitted; {len(passed)} sampled descents clear')


if __name__ == '__main__':
    main()
