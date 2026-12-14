"""Reconstruct the observed grasp before testing nominal finger contact."""
import argparse
from copy import deepcopy
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose, relative_pose
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from audit_vertical import digest, read
from check_standoff import arm, hand_goal, save_request, spec
from run import solve

CONTACTS = {frozenset((link, 'target_cube')) for link in ('panda_leftfinger', 'panda_rightfinger')}


def run(args):
    base, out = args.standoff, args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()):
        raise ValueError('expected new output')
    audit = read(base / 'independent_audit.json')
    plan = audit['plan']
    if (digest(args.parameters) != plan['parameters_sha256']
            or digest(base / 'endpoint_results.json') != audit['endpoint_result_sha256']):
        raise ValueError('standoff evidence or robot description differs')
    rows = read(base / 'endpoint_results.json')['rows']
    picked = read(args.edges)['accepted']
    if len(picked) != 12 or not all(k in audit['sampled_descents'] for k in picked):
        raise ValueError('expected the 12 audited clear branches')
    source = read(args.survey)['pipeline_result']
    baseline = read(args.endpoints / 'independent_audit.json')
    if (baseline['plan']['capture_sha256'] != digest(args.survey)
            or digest(args.endpoints / 'independent_audit.json') != plan['endpoint_audit_sha256']):
        raise ValueError('survey differs from audited input')
    limits = baseline['plan']['domains']
    low, high = [np.array(limits[k]) for k in ('lower_bounds', 'upper_bounds')]
    sys.path.insert(0, str(args.build.resolve()))
    import endpoint_fk
    params = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']
    fk = endpoint_fk.EndpointFk(params['robot_description'])
    binary = args.build.resolve() / 'check_loaded_endpoint'
    out.mkdir()
    atomic(out / 'plan.json', dict(policy='negative_y_observed_stock_mesh_grasp_contact_v1',
        picked=picked, standoff_audit_sha256=digest(base / 'independent_audit.json'),
        edge_result_sha256=digest(args.edges), source_survey_sha256=digest(args.survey),
        binary_sha256=digest(binary), parameters_sha256=digest(args.parameters),
        seed_slots=3, wrist_slots=10, openings_m=[.035,.024], commands=False, qualification=False))
    schedule, records = [], {}
    scene_hashes = read(args.endpoints / 'solver_rows.json')['collision_inputs_sha256']
    for slot, selected in enumerate(picked, 1):
        selected_row = rows[selected]
        old = selected_row['original_id']
        idx = int(old.split('-')[0])
        face = source['endpoint_survey_reports'][idx-1]
        events = [source['private_prediction_events'][a['private_prediction_sequence']-1] for a in face['attempts']]
        scene = f'scene-{idx}.cdr'
        if digest(base / scene) != scene_hashes[scene]:
            raise ValueError('observed world scene fingerprint differs')
        (out / scene).write_bytes((base / scene).read_bytes())
        obj, = [o for o in events[0]['source_expected']['world']['collision_objects'] if o['id'] == 'target_cube']
        if obj['header']['frame_id'] != 'world' or len(obj['primitive_poses']) != 1:
            raise ValueError('expected one observed world box')
        event_scene = source['start_scene_admission']['expected_geometry']
        world_box = compose_pose(_pose(obj['pose']), _pose(obj['primitive_poses'][0]), 'world')
        mount = dict(position=dict(zip('xyz', event_scene['base_translation_world'])),
                     orientation=dict(x=0.,y=0.,z=0.,w=1.))
        box = relative_pose(_pose(mount), world_box, 'panda_link0')
        for mode, (root, input_id, sha) in enumerate((
                (args.endpoints, old, scene_hashes[old+'.cdr']),
                (base, selected, selected_row['request_sha256']))):
            path = root / f'{input_id}.cdr'
            if digest(path) != sha:
                raise ValueError('grasp attachment input changed')
            req = deserialize_message(path.read_bytes(), Query.Request)
            local = compose_pose(spec(req.payload.pose), spec(req.payload.primitive_poses[0]), 'panda_hand')
            # The hand origin is identity in its own frame, not the world mounting.
            identity = dict(position=dict(x=0.,y=0.,z=0.), orientation=dict(x=0.,y=0.,z=0.,w=1.))
            hand_in_object = relative_pose(local, _pose(identity), 'target_cube')
            target = compose_pose(box, hand_in_object, 'panda_link0').as_dict()
            set_message_fields(req.waypoints[0], {k: target[k] for k in ('position','orientation')})
            for i, event in enumerate(events):
                js = event['request']['start_state']['joint_state']
                values = dict(zip(js['name'], js['position']))
                seed = np.array([values[f'panda_joint{k}'] for k in range(1,8)])
                for j, wrist in enumerate([None] + [low[-1]+(high[-1]-low[-1])*n/10. for n in range(1,10)]):
                    solved = solve(fk, hand_goal(req), seed, low, high, wrist)
                    key = f'{slot}-{mode}-{i}-{j}'
                    row = records[key] = dict(branch=selected, mode='shifted' if mode else 'control', solve=solved)
                    if solved['kinematic']:
                        arm(req, solved['joints'])
                        row['request_sha256'] = save_request(out, key, req)
                        schedule.append((key, idx))
    if len(records) != 720 or not schedule:
        raise ValueError('invalid grasp solve coverage')
    layout = out / 'schedule.txt'
    layout.write_text('\n'.join(f'{k} {idx}' for k, idx in schedule) + '\n')
    with (out / 'checker.log').open('x') as log:
        subprocess.run([str(binary), str(out), str(layout), '--grasp-contact',
                        '--ros-args', '--params-file', str(args.parameters.resolve())],
                       check=True, timeout=90, stdout=log, stderr=subprocess.STDOUT)
    observed = []
    for line in (out / 'checker.log').read_text().splitlines():
        if not line.startswith('GRASP '):
            continue
        _, name, opening, pos, rot, unintended, *pairs = line.split()
        opening, pos, rot = map(float, (opening,pos,rot))
        if opening not in (.035,.024) or max(pos,rot) > 1e-5 or unintended not in ('0','1'):
            raise ValueError('invalid grasp contact report')
        records[name].setdefault('hand_states', []).append(dict(opening=opening,
            unintended=unintended == '1', pairs=pairs, pos_m=pos, rot_rad=rot))
        observed.append((name,opening))
    if observed != [(key, q) for key, _ in schedule for q in (.035,.024)]:
        raise ValueError('incomplete grasp checker coverage')
    accepted = {}
    for key, row in records.items():
        if 'hand_states' not in row:
            continue
        opened, closed = row['hand_states']
        pairs = {frozenset(s.split('/')) for s in closed['pairs']}
        if not opened['pairs'] and not (opened['unintended'] or closed['unintended']) and pairs == CONTACTS:
            accepted.setdefault(row['branch'], {}).setdefault(row['mode'], []).append(key)
    atomic(out / 'result.json', dict(records=records, eligible=accepted,
        checked=len(schedule), checker_log_sha256=digest(out / 'checker.log'),
        commands=False, physical_grasp=False, qualification=False))
    print({mode: sum(mode in x for x in accepted.values()) for mode in ('control','shifted')},
          'eligible branches; checked', len(schedule), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('standoff', 'edges', 'endpoints', 'survey', 'build', 'parameters', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    run(parser.parse_args())
