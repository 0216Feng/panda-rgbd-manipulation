"""Generate bounded IK proposals and check those exact states in the loaded scene."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from math import pi
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import scipy
from scipy.optimize import least_squares
import yaml
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import serialize_message
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation.execution_scene_readback import _pose, snapshot_errors
from panda_manipulation.geometry import PoseSpec, compose_pose, pose_from_dict, quaternion_from_euler, relative_pose
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import replay_readback
from run_fixed_regression import verify_source
from yaw_footprint import INTERMEDIATE_YAWS, admit_footprint

TOLERANCE = 1e-5
EXPECTED_FACES = 12
SYMMETRIC_YAWS = (0, 90, 180, 270)
WIDE_PITCH = (-60, -40, 40, 60)


def pitch_cases(faces, extended):
    cases = [(face, 0) for face in faces]
    if extended:
        upright = [face for face in faces if face['candidate_id'].startswith('shared_palm_v1_pitch+0_')]
        expected = {f'shared_palm_v1_pitch+0_yaw{i:02d}' for i in (0,2,4,6)}
        if len(upright)!=4 or {face['candidate_id'] for face in upright}!=expected:
            raise ValueError('expected four orthogonal upright face grasps')
        cases.extend((face, pitch) for pitch in WIDE_PITCH for face in upright)
    return cases


def digest(data):
    return sha256(data).hexdigest()


def read(path):
    return json.loads(path.read_text())


def octets(value):
    if isinstance(value, dict):
        return {key: bytes([ord(v) if isinstance(v, str) else v]) if key == 'operation' else octets(v)
                for key, v in value.items()}
    if isinstance(value, list):
        return [octets(v) for v in value]
    return value


def serialize(kind, raw):
    value = kind()
    set_message_fields(value, octets(raw))
    return value, bytes(serialize_message(value))


def endpoint_scene(admission, expected):
    raw = yaml.safe_load(admission['raw_scene_yaml'])
    raw['world']['collision_objects'] = [
        obj for obj in raw['world']['collision_objects'] if obj['id'] != 'target_cube'
    ] + deepcopy(expected['world']['collision_objects'])
    raw['robot_state']['attached_collision_objects'] = deepcopy(expected['robot_state']['attached_collision_objects'])
    raw['allowed_collision_matrix'] = deepcopy(expected['allowed_collision_matrix'])
    scene, data = serialize(PlanningScene, raw)
    errors = snapshot_errors(expected, scene_snapshot(scene))
    if scene.is_diff or scene.robot_state.is_diff or errors:
        raise ValueError(f'original full-scene reconstruction differs: {errors}')
    return data


def upright_hand_waypoint(request, center, yaw):
    """Derive the hand goal by rotating the intact grasp about the box center."""
    if type(yaw) is not int or yaw not in SYMMETRIC_YAWS + INTERMEDIATE_YAWS:
        raise ValueError('yaw is outside the declared endpoint grids')
    payload = request['payload']
    frame = request['header']['frame_id']
    if (frame != 'panda_link0' or center['frame_id'] != frame or len(request['waypoints']) != 1
            or payload['id'] != 'target_cube' or payload['header']['frame_id'] != 'panda_hand'
            or len(payload['primitives']) != 1 or len(payload['primitive_poses']) != 1
            or payload['primitives'][0]['type'] != 1
            or payload['primitives'][0]['dimensions'] != [.05, .05, .08]):
        raise ValueError('symmetry replay needs the unchanged upright square-footprint box')
    _pose(center)
    object_goal = pose_from_dict(center)
    local = compose_pose(_pose(payload['pose']), _pose(payload['primitive_poses'][0]), 'panda_hand')
    original = _pose(request['waypoints'][0])
    actual = compose_pose(original, local, frame)
    if (np.linalg.norm(list((actual.position.x-object_goal.position.x, actual.position.y-object_goal.position.y,
                            actual.position.z-object_goal.position.z))) > 1e-8
            or rotation_distance(actual.as_dict(), center) > 1e-7
            or rotation_distance(center, PoseSpec(frame, object_goal.position,
                                                   quaternion_from_euler(0., 0., 0.)).as_dict()) > 1e-7):
        raise ValueError('original request does not place the payload at the frozen upright center')
    if yaw == 0:
        return deepcopy(request['waypoints'][0])
    relative = relative_pose(object_goal, original, 'target_cube')
    goal = PoseSpec(frame, object_goal.position, quaternion_from_euler(0., 0., yaw*pi/180.))
    derived = compose_pose(goal, relative, frame)
    reconstructed = compose_pose(derived, local, frame)
    if (np.linalg.norm(np.array(list(reconstructed.position.as_dict().values()))
                       - list(goal.position.as_dict().values())) > 1e-8
            or rotation_distance(reconstructed.as_dict(), goal.as_dict()) > 1e-7):
        raise ValueError('symmetry replay did not preserve payload center and transform')
    return {key: derived.as_dict()[key] for key in ('position', 'orientation')}


def solve(fk, goal, seed, low, high, fixed_wrist=None):
    free = 7 if fixed_wrist is None else 6
    def expand(values):
        parts = values.tolist()
        return parts if free == 7 else parts + [fixed_wrist]

    def residual(values):
        return fk.residual(expand(values), goal)

    start = time.monotonic()
    result = least_squares(residual, seed[:free], bounds=(low[:free], high[:free]),
                           method='trf', jac='2-point', max_nfev=100, ftol=1e-10, xtol=1e-10, gtol=1e-10)
    values = expand(result.x)
    delta = residual(result.x)
    pos, rot = (float(np.linalg.norm(p)) for p in (delta[:3], delta[3:]))
    ok = bool(np.isfinite(delta).all() and pos <= TOLERANCE and rot <= TOLERANCE
              and np.all(np.asarray(values) >= low) and np.all(np.asarray(values) <= high))
    return dict(joints=values, pos_m=pos, rot_rad=rot, kinematic=ok, nfev=result.nfev,
                wall_s=time.monotonic()-start, solver_status=result.status)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--survey', type=Path, required=True)
    parser.add_argument('--survey-audit', type=Path, required=True)
    parser.add_argument('--parameters', type=Path, required=True)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--positive-survey', type=Path, required=True)
    parser.add_argument('--positive-audit', type=Path, required=True)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--upright-quarter-turns', action='store_true',
                        help='separate offline symmetry experiment; never modifies frozen placement')
    modes.add_argument('--upright-intermediate-yaws', action='store_true')
    modes.add_argument('--wider-grasp-pitch', action='store_true',
                       help='keep object goal fixed; screen new face-grasp pitches using only the three original seeds')
    args = parser.parse_args()
    base, out = args.survey, args.output.resolve()
    if not out.is_relative_to((Path.cwd() / 'artifacts/runs').resolve()) or out.exists():
        raise ValueError('select a new local runs directory')
    sys.path.insert(0, str(args.build.resolve()))
    import endpoint_fk

    audited = read(args.survey_audit)
    result_bytes = (base / 'result.json').read_bytes()
    if not audited['observation_verified'] or audited['task_result_sha256'] != digest(result_bytes):
        raise ValueError('endpoint survey is not the independently audited original')
    from audit_ranked_pregrasp_pair import frozen_benchmark_files
    verify_source(read(base / 'source_manifest.json'), read(base / 'experiment_config.json'), audited['source_commit'],
                  required_files=frozen_benchmark_files(audited['source_commit']))
    terminal = json.loads(result_bytes)['pipeline_result']
    events = terminal['private_prediction_events']
    admission = terminal['start_scene_admission']
    replay_readback(admission)
    parameters = yaml.safe_load(args.parameters.read_text())
    values = parameters['payload_prediction_server']['ros__parameters']
    for key in ('robot_description', 'robot_description_semantic'):
        if digest(values[key].encode()) != admission[key + '_sha256']:
            raise ValueError('archived model differs from the actual admission')
    model = values['robot_description']
    bounds = source_position_domains(model)
    low, high = np.array(bounds['lower_bounds']), np.array(bounds['upper_bounds'])
    fk = endpoint_fk.EndpointFk(model)
    faces = terminal['endpoint_survey_reports']
    if len(faces) != EXPECTED_FACES or not all(len(face['attempts']) == 3 for face in faces):
        raise ValueError('unexpected failed survey coverage')
    center = terminal['shared_grasp_contract']['place_center']
    yaws = SYMMETRIC_YAWS if args.upright_quarter_turns else (0,)
    footprint = None
    if args.upright_intermediate_yaws:
        from panda_manipulation.planning_world import collision_world_scene
        world = base / 'world.sdf'
        mounting = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
        if digest(world.read_bytes()) != admission['world_sha256']:
            raise ValueError('replayed world differs from the admitted SDF')
        scene = collision_world_scene(world, mounting)
        if scene != admission['expected_geometry']:
            raise ValueError('rotated-footprint geometry differs from the captured admission')
        yaws = INTERMEDIATE_YAWS
        footprint = [admit_footprint(scene, [center['position'][axis] for axis in 'xyz'], yaw) for yaw in yaws]
    rotate_goals = args.upright_quarter_turns or args.upright_intermediate_yaws
    out.mkdir()
    binary = args.build.resolve() / 'check_loaded_endpoint'
    cases = pitch_cases(faces,args.wider_grasp_pitch)
    wrists = [None] if args.wider_grasp_pitch else [None, *(low[-1]+(high[-1]-low[-1])*j/10. for j in range(1,10))]
    total = len(cases)*3*len(wrists)*len(yaws)
    atomic(out / 'plan.json', dict(policy=('loaded_endpoint_upright_quarter_turns_v1' if args.upright_quarter_turns
        else 'loaded_endpoint_upright_intermediate_v1' if args.upright_intermediate_yaws
        else 'loaded_endpoint_fixed_goal_face_pitch_v1' if args.wider_grasp_pitch
        else 'loaded_endpoint_redundancy_trf_v1'), source_commit=audited['source_commit'],
        capture_sha256=digest(result_bytes), parameters_sha256=digest(args.parameters.read_bytes()),
        binary_sha256=digest(binary.read_bytes()), script_sha256=digest(Path(__file__).read_bytes()),
        diagnostics_files={p.name: digest(p.read_bytes()) for p in Path(__file__).parent.iterdir() if p.is_file()},
        scipy=scipy.__version__, tolerances=dict(position_m=TOLERANCE, rotation_rad=TOLERANCE),
        fixed_slots=len(wrists)-1, seeds_per_face=3, free_requests=len(cases)*3*len(yaws), total_solve_limit=total, max_nfev=100,
        added_hand_pitch_degrees=list(WIDE_PITCH) if args.wider_grasp_pitch else [],
        yaw_degrees=list(yaws), center=center, footprint_admission=footprint,
        domains=bounds, qualification=False, controller_commands=False))
    all_rows, schedule, input_hashes = [], [], {}
    for ix, (face, hand_pitch) in enumerate(cases, 1):
        inputs = [events[a['private_prediction_sequence'] - 1] for a in face['attempts']]
        request = inputs[0]['request']
        expected = inputs[0]['source_expected']
        if any(event['request']['waypoints'] != request['waypoints'] or event['request']['payload'] != request['payload']
               or event['source_expected'] != expected for event in inputs):
            raise ValueError('three seeds do not share an exact endpoint and scene')
        if request['header']['frame_id'] != 'panda_link0' or len(request['waypoints']) != 1:
            raise ValueError('expected one base-frame hand goal')
        if hand_pitch:
            from rosidl_runtime_py.convert import message_to_ordereddict
            from check_grasp_pitch import set_pitch
            typed, _ = serialize(Query.Request,request)
            set_pitch(typed, hand_pitch)
            request = message_to_ordereddict(typed)
        if args.wider_grasp_pitch:
            upright_hand_waypoint(request,center,0)  # Check the full composed object goal before solving.
        scene = endpoint_scene(admission, expected)
        path = out / f'scene-{ix}.cdr'
        path.write_bytes(scene)
        input_hashes[path.name] = digest(scene)
        for yaw in yaws:
            waypoint = upright_hand_waypoint(request, center, yaw) if rotate_goals else request['waypoints'][0]
            goal = [waypoint['position'][k] for k in 'xyz'] + [waypoint['orientation'][k] for k in 'xyzw']
            if not np.isfinite(goal).all() or abs(np.linalg.norm(goal[3:])-1.) > 1e-8:
                raise ValueError('nonfinite or nonunit endpoint goal')
            for seed_slot, event in enumerate(inputs):
                state = event['request']['start_state']['joint_state']
                positions = dict(zip(state['name'], state['position']))
                seed = np.array([positions[name] for name in ARM])
                for i, angle in enumerate(wrists):
                    row = solve(fk, goal, seed, low, high, angle)
                    ident = f'{ix}-{seed_slot}-{i}' + (f'-{yaw}' if rotate_goals else '')
                    row.update(id=ident, candidate=face['candidate_id'], seed_slot=seed_slot, fixed_wrist=angle, yaw_deg=yaw)
                    if args.wider_grasp_pitch:row['added_hand_pitch_deg']=hand_pitch
                    if row['kinematic']:
                        candidate = deepcopy(request)
                        candidate['waypoints'] = [waypoint]
                        joints = candidate['start_state']['joint_state']
                        for k, q in zip(ARM, row['joints']):
                            joints['position'][joints['name'].index(k)] = q
                        _, data = serialize(Query.Request, candidate)
                        (out / (ident + '.cdr')).write_bytes(data)
                        input_hashes[ident + '.cdr'] = digest(data)
                        schedule.append(f'{ident} {ix}')
                    all_rows.append(row)
    if len(all_rows) != total or not schedule or len(schedule) > total:
        raise ValueError('bounded solve or collision coverage differs')
    atomic(out / 'solver_rows.json', dict(rows=all_rows, collision_inputs_sha256=input_hashes))
    positive = read(args.positive_audit)
    positive_bytes = (args.positive_survey / 'result.json').read_bytes()
    positive_hash = digest(positive_bytes)
    if (not positive['observation_verified'] or positive['original_task_verdict']['evidence_files_sha256']['result.json']
            != positive_hash):
        raise ValueError('positive controls are not the audited task')
    control = json.loads(positive_bytes)['pipeline_result']
    control_admission = control['start_scene_admission']
    replay_readback(control_admission)
    for key in ('robot_description', 'robot_description_semantic'):
        if admission[key + '_sha256'] != control_admission[key + '_sha256']:
            raise ValueError('positive control uses another robot model')
    positive_ids = []
    for face in control['endpoint_survey_reports']:
        for row in face['attempts']:
            if row['endpoint_valid'] is not True:
                continue
            seq = row['private_prediction_sequence']
            event = control['private_prediction_events'][seq-1]
            request = deepcopy(event['request'])
            joints = request['start_state']['joint_state']
            solved = dict(zip(row['solution_joint_names'], row['solution_joint_positions']))
            if set(joints['name']) != set(solved) or any(solved[k] != .024 for k in solved if k not in ARM):
                raise ValueError('positive-control hand or joint inventory differs')
            joints['position'] = [solved[k] for k in joints['name']]
            ident = f'99-{seq}'
            files = {f'scene-{90+seq}.cdr': endpoint_scene(control_admission, event['source_expected']),
                     f'{ident}.cdr': serialize(Query.Request, request)[1]}
            for path, data in files.items():
                (out / path).write_bytes(data)
            positive_ids.append(ident)
            schedule.append(f'{ident} {90+seq}')
    if not positive_ids:
        raise ValueError('no positive controls')
    (out / 'schedule.txt').write_text('\n'.join(schedule) + '\n')
    with (out / 'checker.log').open('x') as log:
        subprocess.run([str(binary), str(out), str(out / 'schedule.txt'), '--ros-args',
                        '--params-file', str(args.parameters.resolve())],
                       check=True, timeout=75, stdout=log, stderr=subprocess.STDOUT)
    checked = {}
    for line in (out / 'checker.log').read_text().splitlines():
        if not line.startswith('ENDPOINT '):
            continue
        _, name, pos, rot, bounds, colliding, *contacts = line.split()
        if name in checked or bounds != '1' or colliding not in ('0', '1'):
            raise ValueError('malformed or out-of-bounds exact candidate')
        pos, rot = float(pos), float(rot)
        if not np.isfinite([pos, rot]).all() or max(pos, rot) > TOLERANCE:
            raise ValueError(f'MoveIt FK disagrees with numerical endpoint: {name}')
        checked[name] = dict(pos_m=pos, rot_rad=rot, collision=colliding == '1', contacts=contacts)
    if list(checked) != [item.split()[0] for item in schedule]:
        raise ValueError('FCL result inventory differs')
    positives = {name: checked.pop(name) for name in positive_ids}
    if any(row['collision'] for row in positives.values()):
        raise ValueError('checker rejected a surveyed positive control')
    eligible = [dict(row, moveit_check=checked[row['id']]) for row in all_rows
                if row['id'] in checked and not checked[row['id']]['collision']]
    atomic(out / 'result.json', dict(solves=len(all_rows), kinematic=len(checked),
        accepted=len(eligible), eligible=eligible, checks=checked, positive_control_results_sha256=positive_hash,
        positive_controls=positives, commands=False, qualification=False))
    print(f'{len(checked)}/{len(all_rows)} kinematic proposals; {len(eligible)} exact endpoints pass FCL')


if __name__ == '__main__':
    main()
