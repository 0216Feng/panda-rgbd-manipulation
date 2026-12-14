"""Independently verify grasp continuation CDR, phases and sample verdicts."""
import argparse
from collections import Counter, defaultdict
from copy import deepcopy
import json
from math import dist, isfinite
from pathlib import Path

from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.geometry import Vector3, rotate_vector

from audit_vertical import digest, read
from check_standoff import arm, spec


def load_request(path):
    return deserialize_message(path.read_bytes(), Query.Request)


def audit(contact, motion):
    original = read(contact / 'result.json')
    plan, result = (read(motion / name) for name in ('plan.json', 'result.json'))
    assert plan['contact_sha256'] == digest(contact / 'independent_audit.json')
    assert not any(result[k] for k in ('executed', 'qualification', 'physical_grasp'))
    reports = {}
    logs = sorted(motion.glob('motion-*.log'), key=lambda p: int(p.stem.rsplit('-',1)[1]))
    assert {p.name: digest(p) for p in logs} == result['logs']
    for log in logs:
        for line in log.read_text().splitlines():
            if line.startswith('ENDPOINT '):
                _, key, pos, rot, bounds, collision, *contacts = line.split()
                assert key not in reports and bounds == '1' and collision in ('0','1')
                pos, rot = float(pos), float(rot)
                assert all(isfinite(v) and 0 <= v <= 1e-5 for v in (pos,rot))
                reports[key] = dict(pos_m=pos, rot_rad=rot, collision=collision=='1', contacts=contacts)
    assert len(reports) == result['checked']
    counts, accepted = defaultdict(Counter), {}
    for branch, mode, key in plan['selected']:
        src = contact / f'{key}.cdr'
        assert digest(src) == original['records'][key]['request_sha256']
        root = load_request(src)
        scene = f"scene-{branch.split('-')[0]}.cdr"
        assert digest(contact / scene) == digest(motion / scene)
        motion_row = result['paths'][key]
        assert motion_row['branch'] == branch and motion_row['mode'] == mode
        direction = rotate_vector(Vector3(0.,0.,-1.), spec(root.waypoints[0]).orientation)
        wanted, totals = [], counts[mode]
        totals['starts'] += 1
        for phase, limit, delta in (('0',81,(direction.x,direction.y,direction.z)), ('1',31,(0.,0.,1.))):
            expected = deepcopy(root)
            if phase == '0':
                expected.phase = 'READY_WORLD'
                expected.start_state.attached_collision_objects.clear()
                js = expected.start_state.joint_state
                for finger in ('panda_finger_joint1','panda_finger_joint2'):
                    js.position[js.name.index(finger)] = .035
            else:
                expected.phase = 'ATTACHED_LIFT'
            goal = expected.waypoints[0].position
            center = [getattr(goal,k) for k in 'xyz']
            previous = arm(expected)
            states = motion_row['sections'][phase]
            passed = len(states) == limit
            for i, row in enumerate(states):
                assert row['step'] == i
                if not row['admitted']:
                    assert i == len(states)-1 and (not row['kinematic'] or row['joint_step_rad'] > .03)
                    passed = False
                    totals['numerical_stops'] += 1
                    continue
                name = f'{key}-{phase}-{i}'
                path = motion / (name + '.cdr')
                assert digest(path) == row['request_sha256']
                req = load_request(path)
                current = arm(req)
                assert dist(current,previous) <= .03 and abs(dist(current,previous)-row['joint_step_rad']) <= 1e-10
                arm(expected,current)
                for axis,start,rate in zip('xyz',center,delta):
                    setattr(goal,axis,start+rate*i*.001)
                assert req == expected
                previous = current
                report = reports.pop(name)
                assert all(row[k] == v for k,v in report.items())
                passed &= not report['collision']
                totals['states'] += 1
            wanted.append(passed)
            totals['approach_pass' if phase == '0' else 'lift_pass'] += passed
        assert wanted == result['tests_by_key'][key]
        if all(wanted):
            accepted.setdefault(branch,{}).setdefault(mode,[]).append(key)
            totals['both_pass'] += 1
    assert not reports and accepted == result['eligible']
    for mode in counts:
        counts[mode]['eligible_slots'] = sum(mode in row for row in accepted.values())
    return dict(plan=plan, metrics=counts, eligible=accepted, result_sha256=digest(motion / 'result.json'),
                checked=result['checked'], executed=False, physical_grasp=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('contact','motion','output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.contact,args.motion)
    with args.output.open('x') as file:
        json.dump(report,file,indent=2,allow_nan=False)
        file.write('\n')
    print(report['metrics'])
