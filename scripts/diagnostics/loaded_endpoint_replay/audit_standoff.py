"""Replay the bounded standoff sweep from CDR and checker logs."""
import argparse
from collections import Counter
import json
from math import dist, isclose, isfinite
from pathlib import Path

from audit_vertical import digest, read
from check_standoff import OFFSETS_MM, arm, object_pose, shifted_request
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message


def request(path):
    return deserialize_message(path.read_bytes(), Query.Request)


def log_rows(base, stem, prefix):
    out = {}
    for file in sorted(base.glob(f'{stem}-*.log')):
        for line in file.read_text().splitlines():
            if line.startswith(prefix + ' '):
                _, key, *fields = line.split()
                assert key not in out
                out[key] = fields
    return out


def audit(base, endpoints, release_audit):
    plan, outcomes, result = (read(base / name) for name in ('plan.json', 'endpoint_results.json', 'result.json'))
    original = read(release_audit)['result']['rows']
    assert plan['endpoint_audit_sha256'] == digest(endpoints / 'independent_audit.json')
    assert plan['release_audit_sha256'] == digest(release_audit)
    assert plan['offsets_mm'] == list(OFFSETS_MM) and plan['clearance_floor_m'] == .005
    assert plan['original_ids'] == list(original) and len(outcomes['rows']) == len(original)*len(OFFSETS_MM)
    assert not (result['commands'] or result['physical_success'] or result['qualification'])
    loaded = log_rows(base, 'loaded', 'ENDPOINT')
    detached = log_rows(base, 'detached', 'RELEASE')
    descent = log_rows(base, 'descent', 'ENDPOINT')
    counts = {mm: Counter(attempted=0, loaded_clear=0, release=0, descent=0) for mm in OFFSETS_MM}
    starts, passed = [], []
    for key, row in outcomes['rows'].items():
        old, mm = row['original_id'], row['offset_mm']
        assert key == f'{old}-{mm}' and old in original and mm in counts
        counts[mm]['attempted'] += 1
        if 'request_sha256' not in row:
            assert mm and not row['solve']['kinematic'] and key not in loaded
            continue
        scene = f"scene-{old.split('-')[0]}.cdr"
        assert digest(base / scene) == digest(endpoints / scene)
        file = base / (key + '.cdr')
        assert digest(file) == row['request_sha256']
        req = request(file)
        source = request(endpoints / (old + '.cdr'))
        expected = shifted_request(source, mm)
        if mm:
            assert req.start_state.joint_state.position[-1] == source.start_state.joint_state.position[-1]
            assert arm(req).tolist() == row['solve']['joints']
            arm(expected, row['solve']['joints'])
        assert req == expected
        assert dist(object_pose(req).position.as_dict().values(),
                    object_pose(source).position.as_dict().values()) < 1e-10
        x, y, bounds, collision, *contacts = loaded.pop(key)
        assert bounds == '1' and collision in ('0','1')
        assert row['loaded'] == dict(pos_m=float(x), rot_rad=float(y), collision=collision == '1', contacts=contacts)
        if collision == '1':
            continue
        counts[mm]['loaded_clear'] += 1
        x, y, z, status, clearance, body, obstacle = detached.pop(key)
        gap = None if clearance == 'NA' else float(clearance)
        assert status in ('CLEAR', 'COLLISION') and (status == 'COLLISION') == (gap is None)
        assert row['detached'] == dict(center_m=list(map(float, (x,y,z))), collision=status == 'COLLISION',
            clearance_m=gap, pair=[body, obstacle] if gap is not None else None)
        if mm == 0:
            assert gap == original[old]['minimum_world_clearance_m']
        if gap is None or gap < .005:
            assert key not in result['paths']
            continue
        counts[mm]['release'] += 1
        starts.append(key)
        path = result['paths'][key]
        z0 = req.waypoints[0].position.z
        q = arm(req)
        clear_path = len(path) == 121
        for i, step in enumerate(path):
            assert step['i'] == i
            if not step['admitted']:
                assert i == len(path)-1
                clear_path = False
                continue
            case = f'{key}-{i}'
            file = base / (case + '.cdr')
            assert digest(file) == step['request_sha256']
            state = request(file)
            following = arm(state)
            assert dist(q, following) <= .03
            assert isclose(state.waypoints[0].position.z, z0 + .001*i, abs_tol=1e-12)
            arm(req, following)
            req.waypoints[0].position.z = state.waypoints[0].position.z
            assert state == req
            q = following
            pos, rot, bounds, flag, *contacts = descent.pop(case)
            assert bounds == '1' and flag in ('0','1')
            assert all(isfinite(float(v)) and 0. <= float(v) <= 1e-5 for v in (pos, rot))
            assert result['sampled'][case] == dict(pos_m=float(pos), rot_rad=float(rot),
                                                   collision=flag == '1', contacts=contacts)
            clear_path &= flag == '0'
        if clear_path:
            passed.append(key)
            counts[mm]['descent'] += 1
    assert starts == outcomes['release_admitted'] == result['release_admitted']
    assert passed == result['clear_descent'] and not (loaded or detached or descent)
    return dict(plan=plan, metrics=counts, loaded_and_release_admitted=starts,
        sampled_descents=passed, sampled_states=len(result['sampled']),
        endpoint_result_sha256=digest(base / 'endpoint_results.json'), result_sha256=digest(base / 'result.json'),
        raw_log_sha256={p.name: digest(p) for p in sorted(base.glob('*.log'))},
        grip_contact_verified=False, physical_success=False, commands=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run', 'endpoints', 'release-audit', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.endpoints, args.release_audit)
    with args.output.open('x') as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write('\n')
    print(report['metrics'], 'samples:', report['sampled_states'])
