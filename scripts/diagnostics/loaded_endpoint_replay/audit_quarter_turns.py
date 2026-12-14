from collections import Counter
import argparse
from hashlib import sha256
import json
from math import dist, isfinite, pi
from pathlib import Path

from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import PoseSpec, compose_pose, pose_from_dict, quaternion_from_euler
from panda_manipulation.ik_consistency import ARM, FINGERS
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

parser = argparse.ArgumentParser(description='Independently replay quarter-turn endpoint evidence')
parser.add_argument('output_directory', type=Path)
parser.add_argument('survey_result', type=Path)
args = parser.parse_args()
BASE = args.output_directory
SOURCE = args.survey_result


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def xyz(pose):
    return [pose.position.as_dict()[k] for k in 'xyz']


def normalize(value):
    if isinstance(value, dict):
        return {k: ord(v) if k == 'operation' and isinstance(v, str) else normalize(v)
                for k, v in value.items()}
    if isinstance(value, list):
        return [normalize(v) for v in value]
    return value


plan, solvers, result = [read(BASE / name) for name in ('plan.json', 'solver_rows.json', 'result.json')]
assert plan['capture_sha256'] == digest(SOURCE)
source = read(SOURCE)['pipeline_result']
center = pose_from_dict(source['shared_grasp_contract']['place_center'])
assert plan['center'] == center.as_dict()
intermediate = plan['policy'] == 'loaded_endpoint_upright_intermediate_v1'
assert plan['yaw_degrees'] == ([45, 135, 225, 315] if intermediate else [0, 90, 180, 270])
if intermediate:
    from yaw_footprint import admit_footprint
    scene = source['start_scene_admission']['expected_geometry']
    assert plan['footprint_admission'] == [admit_footprint(scene, xyz(center), yaw)
                                          for yaw in plan['yaw_degrees']]
assert len(solvers['rows']) == plan['total_solve_limit'] == result['solves'] == 1440
assert len(result['positive_controls']) == 2 and all(not row['collision'] for row in result['positive_controls'].values())
assert not result['commands'] and not result['qualification']
assert set(result['checks']) == {row['id'] for row in solvers['rows'] if row['kinematic']}
assert len(solvers['collision_inputs_sha256']) == result['kinematic'] + 12
for name, sha in solvers['collision_inputs_sha256'].items():
    assert digest(BASE / name) == sha
counts = {yaw: Counter() for yaw in plan['yaw_degrees']}
contacts = {yaw: Counter() for yaw in plan['yaw_degrees']}
ids, solutions = set(), {}
for row in solvers['rows']:
    ident = row['id']
    assert ident not in ids
    ids.add(ident)
    yaw = row['yaw_deg']
    counts[yaw]['attempts'] += 1
    if not row['kinematic']:
        continue
    face = source['endpoint_survey_reports'][int(ident.split('-')[0]) - 1]
    original = source['private_prediction_events'][face['attempts'][0]['private_prediction_sequence']-1]['request']
    assert row['candidate'] == face['candidate_id']
    request = deserialize_message((BASE / (ident + '.cdr')).read_bytes(), Query.Request)
    serialized = normalize(message_to_ordereddict(request))
    assert serialized['payload'] == original['payload'] and serialized['header'] == original['header']
    state = request.start_state
    joints = dict(zip(state.joint_state.name, state.joint_state.position))
    assert set(joints) == set(ARM + FINGERS) and all(joints[k] == .024 for k in FINGERS)
    assert [joints[k] for k in ARM] == row['joints']
    for key in list(original):
        if key not in ('start_state', 'waypoints'):
            assert serialized[key] == original[key]
    for key in original['start_state']:
        if key != 'joint_state':
            assert serialized['start_state'][key] == original['start_state'][key]
    local = compose_pose(_pose(original['payload']['pose']),
                         _pose(original['payload']['primitive_poses'][0]), 'panda_hand')
    object_pose = compose_pose(_pose(serialized['waypoints'][0]), local, center.frame_id)
    expected = PoseSpec(center.frame_id, center.position, quaternion_from_euler(0., 0., yaw*pi/180.))
    assert dist(xyz(object_pose), xyz(expected)) < 1e-8
    assert rotation_distance(object_pose.as_dict(), expected.as_dict()) < 1e-7
    if yaw == 0:
        assert serialized['waypoints'] == original['waypoints']
    check = result['checks'][ident]
    assert all(isfinite(check[k]) and 0. <= check[k] <= 1e-5 for k in ('pos_m', 'rot_rad'))
    counts[yaw]['kinematic'] += 1
    contacts[yaw].update(check['contacts'])
    if not check['collision']:
        counts[yaw]['clear'] += 1
        solutions[ident] = dict(candidate=row['candidate'], yaw_deg=yaw, joints=row['joints'])

assert len(solutions) == result['accepted']
assert sum(data['kinematic'] for data in counts.values()) == result['kinematic']
assert all(data['attempts'] == 360 for data in counts.values())
if not intermediate:
    assert counts[0]['kinematic'] == 107 and counts[0]['clear'] == 0
for data in counts.values():
    data.setdefault('clear', 0)
report = dict(plan=plan, metrics_by_yaw=counts, contact_pairs_by_yaw=contacts,
              eligible=solutions, positive_controls=result['positive_controls'],
              result_sha256=digest(BASE / 'result.json'), solver_rows_sha256=digest(BASE / 'solver_rows.json'),
              checker_log_sha256=digest(BASE / 'checker.log'), qualification=False, physical_success=False)
with (BASE / 'independent_audit.json').open('x') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps(counts, indent=2))
