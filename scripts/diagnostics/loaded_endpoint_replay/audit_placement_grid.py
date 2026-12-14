"""Bind the placement grid's endpoint verdicts to the measured descent replay."""
import argparse
from collections import Counter
from itertools import product
from math import ceil, dist
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message

from audit_loaded_descent import audit as audit_descent
from audit_overhead_reference import digest, read
from check_corrected_contact import lift_edges
from check_placement_grid import ELBOW_SEEDS, WRISTS, endpoints
from check_reverse_descent import STEPS, summarize
from check_standoff import arm, hand_goal
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import YAWS_DEG
from run import serialize


def check_reverse(run,key,row,endpoint):
    folder = run/f'branch-{key}'
    proof = row['reverse']
    hashes = proof['request_hashes']
    if not 1<=len(hashes)<=STEPS+1 or digest(folder/'scene-1.cdr')!=digest(run/'scene-1.cdr'):
        raise ValueError('reverse scene or state count differs')
    previous = arm(endpoint).tolist()
    origin = endpoint.waypoints[0].position.z
    edges = []
    for step,sha in enumerate(hashes):
        path = folder/f'{step}.cdr'
        req = deserialize_message(path.read_bytes(),Query.Request)
        if digest(path)!=sha or req.waypoints[0].position.z!=origin+step*.001:
            raise ValueError('reverse waypoint hash or position differs')
        q = arm(req).tolist()
        if not step and req!=endpoint:
            raise ValueError('reverse checkpoint does not start at the audited endpoint')
        if step:
            if dist(q,previous)>.03:
                raise ValueError('reverse joint jump exceeded')
            delta = max(abs(a-b) for a,b in zip(q,previous,strict=True))
            edges.append((str(step-1),max(4,ceil(delta/.001))+1))
        req.waypoints[0].position.z = origin
        arm(req,arm(endpoint))
        if req!=endpoint:
            raise ValueError('reverse path changed its payload or scope')
        previous = q
    log = folder/'edges.log'
    verdict = summarize(lift_edges(log.read_text(),edges) if edges else [])
    if (proof['edges_log_sha256']!=(digest(log) if edges else None)
            or proof['upper_joints_rad']!=previous or any(proof[k]!=v for k,v in verdict.items())):
        raise ValueError('reverse verdict differs')


def audit(run,descent,transfer):
    source = audit_descent(descent,transfer)
    report = read(run/'result.json')
    rows = report['rows']
    grid = list(product(YAWS_DEG,WRISTS,ELBOW_SEEDS))
    if (report['policy']!='fixed_center_yaw_redundancy_grid_v1'
            or report['commands'] or report['qualification']
            or report['descent_result_sha256']!=digest(descent/'descent_replay_result.json')
            or report['full_scene_sha256']!=digest(descent/'route_replay_scene.json')
            or report['parameters_sha256']!=read(transfer/'live_closure_result.json')['parameters_sha256']
            or len(rows)!=len(grid) or report['endpoint_log_sha256']!=digest(run/'endpoints.log')):
        raise ValueError('placement grid scope differs')
    ids = [row['index'] for row in rows if row['solved']]
    checks = endpoints((run/'endpoints.log').read_text(),ids)
    evidence = {row['label']:row for row in source['rows']}
    counts = Counter()
    for index,(row,(yaw,wrist,elbow)) in enumerate(zip(rows,grid,strict=True)):
        label = f'upright_yaw_{yaw}'
        prior = evidence[label]
        key = str(index)
        if (row['index']!=key or (row['yaw_deg'],row['endpoint_fixed_wrist_rad'],row['seed_joint3_rad'])
                !=(yaw,wrist,elbow) or row['source_request_sha256']!=prior['request_sha256']
                or row['source_reply_sha256']!=prior['reply_sha256']):
            raise ValueError('branch or source was substituted')
        if not row['solved']:
            if (run/f'{key}.cdr').exists() or 'endpoint' in row:
                raise ValueError('unsolved branch must not have an endpoint')
            continue
        file = run/f'{key}.cdr'
        raw = read(descent/f'descent_{label}_request.json')
        raw.update(mode=0,waypoints=[raw['waypoints'][-1]],measure_palm_goal_clearance=False)
        expected,_ = serialize(Query.Request,raw)
        req = deserialize_message(file.read_bytes(),Query.Request)
        if (row['endpoint']!=checks[key] or digest(file)!=row['endpoint_cdr_sha256']
                or arm(req).tolist()!=row['endpoint_joints_rad'] or arm(req)[-1]!=wrist
                or dist(hand_goal(req),hand_goal(expected))>1e-10):
            raise ValueError('endpoint request or verdict differs')
        joints = expected.start_state.joint_state
        for name in ARM:
            i = joints.name.index(name)
            joints.position[i] = req.start_state.joint_state.position[i]
        if req!=expected:
            raise ValueError('endpoint changed the measured payload or collision request')
        if checks[key]['collision']:
            if 'reverse' in row:
                raise ValueError('colliding endpoint was continued')
        else:
            check_reverse(run,key,row,req)
        counts.update(checks[key]['pairs'])
    return dict(report, attempts=len(grid),ik_solved=len(ids),
                collision_free_endpoints=sum(not v['collision'] for v in checks.values()),
                collision_pair_counts=dict(sorted(counts.items())),
                per_yaw_ik={str(yaw):sum(row['solved'] and row['yaw_deg']==yaw for row in rows) for yaw in YAWS_DEG},
                source_report_sha256=digest(run/'result.json'),kinematic_exhaustiveness_claim=False,
                descent_executed=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','descent','transfer','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    audited = audit(args.run,args.descent,args.transfer)
    atomic(args.output,audited)
    print({key:audited[key] for key in ('attempts','ik_solved','collision_free_endpoints')})
