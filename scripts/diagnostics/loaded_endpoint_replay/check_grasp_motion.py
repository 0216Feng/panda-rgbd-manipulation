"""Bounded sampled grasp approach and probe lift from audited contact states."""
import argparse
from copy import deepcopy
from math import dist
from pathlib import Path
import sys

import numpy as np
import yaml
from panda_manipulation.geometry import Vector3, rotate_vector
from panda_manipulation.resumable_experiment import atomic

from audit_vertical import digest, read
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from check_standoff import arm, checked_rows, hand_goal, save_request, spec
from run import solve


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('contact', 'parameters', 'build', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    base, out = args.contact, args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('expected fresh local output')
    prior, raw = (read(base / name) for name in ('independent_audit.json', 'result.json'))
    if (prior['result_sha256'] != digest(base / 'result.json')
            or prior['plan']['parameters_sha256'] != digest(args.parameters)
            or prior['checker_log_sha256'] != digest(base / 'checker.log')):
        raise ValueError('contact evidence differs')
    sys.path.insert(0, str(args.build.resolve()))
    import endpoint_fk
    from panda_manipulation.ik_consistency import source_position_domains
    params = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    urdf = params['robot_description']
    limits = source_position_domains(urdf)
    low, high = [np.array(limits[k]) for k in ('lower_bounds', 'upper_bounds')]
    fk = endpoint_fk.EndpointFk(urdf)
    binary = args.build.resolve() / 'check_loaded_endpoint'
    out.mkdir()
    selected = []
    for branch, modes in prior['eligible'].items():
        for mode in ('control', 'shifted'):
            unique = []
            for key in modes[mode]:
                row = raw['records'][key]
                q = row['solve']['joints']
                if any(dist(a, q) <= 1e-3 for a in unique):
                    continue
                unique.append(q)
                selected.append((branch, mode, key))
    if not 1 <= len(selected) <= 100:
        raise ValueError('unexpected contact solution count')
    atomic(out / 'plan.json', dict(policy='sampled_grasp_motion_stock_mesh_v1',
        contact_sha256=digest(base / 'independent_audit.json'), checker_sha256=digest(binary),
        parameters_sha256=digest(args.parameters), selected=selected, step_m=.001,
        approach_m=.08, probe_lift_m=.03, maximum_joint_step_rad=.03,
        executed=False, continuous_proof=False, qualification=False))
    schedule, paths = [], {}
    for branch, mode, key in selected:
        original = base / f'{key}.cdr'
        if digest(original) != raw['records'][key]['request_sha256']:
            raise ValueError('contact solution CDR changed')
        source = deserialize_message(original.read_bytes(), Query.Request)
        scene_idx = branch.split('-')[0]
        scene_name = f'scene-{scene_idx}.cdr'
        if not (out / scene_name).exists():
            (out / scene_name).write_bytes((base / scene_name).read_bytes())
        direction = rotate_vector(Vector3(0., 0., -1.), spec(source.waypoints[0]).orientation)
        slot = paths[key] = dict(branch=branch, mode=mode, sections={})
        for prefix, count, vector in ((0, 80, (direction.x,direction.y,direction.z)), (1, 30, (0.,0.,1.))):
            req = deepcopy(source)
            if prefix == 0:
                req.phase = 'READY_WORLD'
                req.start_state.attached_collision_objects.clear()
                js = req.start_state.joint_state
                for finger in ('panda_finger_joint1', 'panda_finger_joint2'):
                    js.position[js.name.index(finger)] = .035
            else:
                req.phase = 'ATTACHED_LIFT'
            seed = arm(req)
            xyz = hand_goal(req)[:3]
            section = slot['sections'][str(prefix)] = []
            for i in range(count + 1):
                pose = req.waypoints[0].position
                for axis, start, delta in zip('xyz', xyz, vector):
                    setattr(pose, axis, start + delta*i*.001)
                if i:
                    answer = solve(fk, hand_goal(req), seed, low, high)
                    step = float(np.linalg.norm(np.array(answer['joints']) - seed))
                    if not answer['kinematic'] or step > .03:
                        section.append(dict(step=i, admitted=False, kinematic=answer['kinematic'], joint_step_rad=step))
                        break
                    seed = np.array(answer['joints'])
                    arm(req, seed)
                else:
                    step = 0.
                name = f'{key}-{prefix}-{i}'
                section.append(dict(step=i, admitted=True, joint_step_rad=step,
                                    request_sha256=save_request(out, name, req)))
                schedule.append((name, scene_idx))
    results = checked_rows(binary, args.parameters, out, schedule, 'motion', extra=('--grasp-path',))
    accepted, separated = {}, {}
    for key, row in paths.items():
        passed = []
        for phase, expected in (('0',81), ('1',31)):
            states = row['sections'][phase]
            for entry in states:
                if entry['admitted']:
                    entry.update(results[f"{key}-{phase}-{entry['step']}"])
            passed.append(len(states) == expected and all(s['admitted'] and not s['collision'] for s in states))
        separated[key] = passed
        if all(passed):
            accepted.setdefault(row['branch'], {}).setdefault(row['mode'], []).append(key)
    atomic(out / 'result.json', dict(paths=paths, tests_by_key=separated, eligible=accepted,
        checked=len(results), logs={p.name: digest(p) for p in sorted(out.glob('*.log'))},
        executed=False, physical_grasp=False, qualification=False))
    print({m: sum(m in a for a in accepted.values()) for m in ('control','shifted')},
          'paired approach/lift slots; checked', len(results), flush=True)


if __name__ == '__main__':
    main()
