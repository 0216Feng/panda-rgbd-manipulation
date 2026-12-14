"""Read back original grasp CDR, FK targets and paired finger-contact evidence."""
import argparse
from collections import Counter, defaultdict
import json
from math import dist, isfinite
from pathlib import Path

from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.geometry import compose_pose
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict

from audit_vertical import digest, read
from check_grasp_contact import CONTACTS
from check_standoff import arm, object_pose


def inspect(args):
    base = args.run
    plan, result = [read(base / name) for name in ('plan.json', 'result.json')]
    assert digest(base / 'checker.log') == result['checker_log_sha256']
    assert plan['source_survey_sha256'] == digest(args.survey)
    assert plan['standoff_audit_sha256'] == digest(args.standoff / 'independent_audit.json')
    assert plan['edge_result_sha256'] == digest(args.edges)
    assert plan['picked'] == read(args.edges)['accepted']
    assert not any(result[k] for k in ('physical_grasp', 'qualification', 'commands'))
    rows = read(args.standoff / 'endpoint_results.json')['rows']
    source = read(args.survey)['pipeline_result']['start_scene_admission']['expected_geometry']
    origin = source['base_translation_world']
    evidence, schedule, observed = {}, [], []
    for line in (base / 'checker.log').read_text().splitlines():
        if not line.startswith('GRASP '):
            continue
        _, name, opening, pos, rot, unintended, *pairs = line.split()
        opening, pos, rot = map(float, (opening, pos, rot))
        assert unintended in ('0', '1') and all(isfinite(v) and 0. <= v <= 1e-5 for v in (pos,rot))
        evidence.setdefault(name, []).append(dict(opening=opening, pos_m=pos, rot_rad=rot,
                                                   unintended=unintended == '1', pairs=pairs))
        observed.append((name, opening))
    eligible, metrics = defaultdict(dict), defaultdict(Counter)
    distinct = defaultdict(list)
    assert len(result['records']) == 720 and len(evidence) == result['checked']
    for name, row in result['records'].items():
        key = row['branch']
        mode = row['mode']
        assert mode in ('control','shifted') and key in plan['picked']
        metrics[mode]['solves'] += 1
        if not row['solve']['kinematic']:
            assert name not in evidence and 'request_sha256' not in row
            continue
        metrics[mode]['checked'] += 1
        old = rows[key]['original_id']
        idx = old.split('-')[0]
        schedule.append(f'{name} {idx}')
        file = base / f'{name}.cdr'
        assert digest(file) == row['request_sha256']
        req = deserialize_message(file.read_bytes(), Query.Request)
        original = args.endpoints / f'{old}.cdr' if mode == 'control' else args.standoff / f'{key}.cdr'
        paired = deserialize_message(original.read_bytes(), Query.Request)
        assert req.payload == paired.payload
        assert req.start_state.attached_collision_objects == paired.start_state.attached_collision_objects
        assert arm(req).tolist() == row['solve']['joints']
        scene = base / f'scene-{idx}.cdr'
        assert digest(scene) == digest(args.standoff / scene.name)
        world = deserialize_message(scene.read_bytes(), PlanningScene)
        box, = [obj for obj in world.world.collision_objects if obj.id == 'target_cube']
        assert box.header.frame_id == 'world'
        a, b = [_pose(message_to_ordereddict(p)) for p in (box.pose, box.primitive_poses[0])]
        expected = compose_pose(a, b, 'world')
        at_grasp = object_pose(req)
        assert dist([a+b for a,b in zip(at_grasp.position.as_dict().values(),origin)],
                    expected.position.as_dict().values()) < 1e-8
        assert rotation_distance(at_grasp.as_dict(), expected.as_dict()) < 1e-7
        opened, closed = evidence[name]
        assert evidence[name] == row['hand_states'] and [opened['opening'],closed['opening']] == [.035,.024]
        if (not opened['pairs'] and not (opened['unintended'] or closed['unintended'])
                and {frozenset(pair.split('/')) for pair in closed['pairs']} == CONTACTS):
            eligible[key].setdefault(mode, []).append(name)
            metrics[mode]['eligible_solutions'] += 1
            unique = distinct[mode, key]
            q = row['solve']['joints']
            if all(dist(q, prev) > 1e-3 for prev in unique):
                unique.append(q)
                metrics[mode]['distinct_within_branch'] += 1
    assert observed == [(item.split()[0], q) for item in schedule for q in (.035,.024)]
    assert schedule == (base / 'schedule.txt').read_text().splitlines()
    assert eligible == result['eligible']
    for mode in metrics:
        metrics[mode]['eligible_branch_slots'] = sum(mode in v for v in eligible.values())
    return dict(plan=plan, metrics=metrics, eligible=eligible, result_sha256=digest(base / 'result.json'),
        checker_log_sha256=result['checker_log_sha256'], qualification=False, commands=False, physical_grasp=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run', 'standoff', 'edges', 'endpoints', 'survey', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    report = inspect(args)
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(report['metrics'])
