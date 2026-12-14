"""Verify the archived sample schedule, CDR bytes and MoveIt sample verdicts."""
import argparse
from hashlib import sha256
import json
from math import dist, isclose
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation.ik_consistency import ARM


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def joints(req):
    data = req['start_state']['joint_state']
    values = dict(zip(data['name'], data['position']))
    assert values.pop('panda_finger_joint1') == values.pop('panda_finger_joint2') == .024
    return [values[k] for k in ARM]


def request(path):
    return message_to_ordereddict(deserialize_message(path.read_bytes(), Query.Request))


def audit(base, endpoints):
    plan, result = (read(base / name) for name in ('plan.json', 'result.json'))
    prior = endpoints / 'independent_audit.json'
    assert plan['endpoint_audit_sha256'] == digest(prior)
    assert plan['commands'] is result['commands'] is result['continuous_collision_proof'] is result['qualification'] is False
    ids = plan['tested_ids']
    extension = plan.get('extension')
    assert ids == (extension['sampled_clear'] if extension else list(read(prior)['eligible']))
    assert ids == list(result['paths']) and all(key in read(prior)['eligible'] for key in ids)
    reports = {}
    for line in (base / 'checker.log').read_text().splitlines():
        if line.startswith('ENDPOINT '):
            _, key, pos, rot, bounded, collision, *contacts = line.split()
            assert key not in reports and bounded == '1' and collision in ('0', '1')
            assert all(0. <= float(x) <= 1e-5 for x in (pos, rot))
            reports[key] = dict(collision=collision == '1', contacts=contacts)
    assert len(reports) == result['samples']
    passed = []
    checked = 0
    stopped = {}
    for ident, rows in result['paths'].items():
        original = request(endpoints / f'{ident}.cdr')
        scene = f"scene-{ident.split('-')[0]}.cdr"
        assert digest(base / scene) == digest(endpoints / scene)
        last = joints(original)
        for index, row in enumerate(rows):
            assert row['step'] == index
            if not row['admitted']:
                assert index == len(rows)-1
                stopped[ident] = dict(step=index, kinematic=row['kinematic'], joint_step_rad=row['joint_step_rad'])
                assert not row['kinematic'] or row['joint_step_rad'] > plan['max_joint_l2_step_rad']
                continue
            key = f'{ident}-{index}'
            path = base / (key + '.cdr')
            raw = request(path)
            assert digest(path) == row['request_sha256']
            assert reports[key] == {k: row[k] for k in ('collision', 'contacts')}
            current = joints(raw)
            assert isclose(dist(current, last), row['joint_step_rad'], abs_tol=1e-12)
            assert row['joint_step_rad'] <= plan['max_joint_l2_step_rad']
            raw['start_state']['joint_state']['position'] = original['start_state']['joint_state']['position']
            a, b = raw['waypoints'][0]['position'], original['waypoints'][0]['position']
            assert isclose(a['z']-b['z'], plan['step_m']*index, abs_tol=1e-12)
            a['z'] = b['z']
            assert raw == original
            checked += 1
            last = current
        if len(rows) == plan['steps']+1 and all(r['admitted'] and not r['collision'] for r in rows):
            passed.append(ident)
    assert checked == len(reports) and passed == result['sampled_clear']
    return dict(sample_spacing_m=plan['step_m'], height_m=plan['step_m']*plan['steps'],
                solved_paths=len(ids), checked_states=checked,
                sampled_clear=passed, numerical_stops=stopped, plan_sha256=digest(base / 'plan.json'),
                result_sha256=digest(base / 'result.json'), checker_log_sha256=digest(base / 'checker.log'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('endpoints', type=Path)
    parser.add_argument('paths', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps([audit(path, args.endpoints) for path in args.paths], indent=2, allow_nan=False))
