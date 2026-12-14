"""Rebuild fixed placement goals and grade all archived candidate requests."""
import argparse
from collections import Counter
from itertools import product
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message

from audit_loaded_descent import audit as audit_descent
from audit_overhead_reference import digest, read
from audit_placement_grid import check_reverse
from check_grasp_pitch import assign_pose
from check_grasp_placement import ANGLES, candidate_requests, place_hand
from check_placement_grid import ELBOW_SEEDS, WRISTS, endpoints
from check_standoff import arm, object_pose, spec
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import PLACE
from run import serialize


def audit(args):
    prior = audit_descent(args.descent,args.transfer)
    files = candidate_requests(args)
    report = read(args.run/'result.json')
    scene = args.run/'scene-1.cdr'
    expected_scene,_ = serialize(PlanningScene,read(args.descent/'route_replay_scene.json'))
    if (report['policy'] not in ('preclosure_grasp_placement_endpoint_grid_v1',
                                'preclosure_grasp_placement_endpoint_grid_v2')
            or any(report[key] for key in ('commands','qualification','transfer_or_release_verified'))
            or report['measured_descent_sha256']!=prior['transfer_result_sha256']
            or report['scene_sha256']!=digest(scene)
            or deserialize_message(scene.read_bytes(),PlanningScene)!=expected_scene
            or report['place_center_m']!=PLACE
            or list(report['cases'])!=[name for name,_,_ in files]):
        raise ValueError('placement precheck scope differs')
    original = read(args.descent/'descent_upright_yaw_-90_request.json')
    original.update(mode=0,waypoints=[original['waypoints'][-1]],measure_palm_goal_clearance=False)
    grid = list(product(ANGLES,WRISTS,ELBOW_SEEDS))
    cases = {}
    for i,(name,path,screen) in enumerate(files):
        case = report['cases'][name]
        log = args.run/f'endpoints_{name}.log'
        if (case['grasp_sha256']!=digest(path) or case['screen_sha256']!=digest(screen/'result.json')
                or case['endpoint_log_sha256']!=digest(log) or case['attempts']!=len(grid)):
            raise ValueError('grasp or result binding differs')
        ids = [row['index'] for row in case['rows'] if row['solved']]
        observed = endpoints(log.read_text(),ids)
        if (case['solved']!=len(ids) or case['clear']!=sum(not v['collision'] for v in observed.values())
                or case['pairs']!=dict(Counter(pair for v in observed.values() for pair in v['pairs']))):
            raise ValueError('endpoint totals differ')
        grasp = deserialize_message(path.read_bytes(),Query.Request)
        box,hand = object_pose(grasp),spec(grasp.waypoints[0])
        validated = []
        for j,(row,(yaw,wrist,elbow)) in enumerate(zip(case['rows'],grid,strict=True)):
            index = str(i*1000+j)
            if (row['index'],row['yaw_deg'],row['wrist_rad'],row['seed_joint3_rad'])!=(index,yaw,wrist,elbow):
                raise ValueError('placement candidate inventory differs')
            file = args.run/f'{index}.cdr'
            if not row['solved']:
                if file.exists():
                    raise ValueError('unsolved branch contains a request')
                continue
            expected,_ = serialize(Query.Request,original)
            expected.payload = grasp.payload
            assign_pose(expected.waypoints[0],place_hand(box,hand,yaw))
            arm(expected,row['joints_rad'])
            actual = deserialize_message(file.read_bytes(),Query.Request)
            if (row['joints_rad'][-1]!=wrist or digest(file)!=row['request_sha256']
                    or actual!=expected
                    or row['endpoint']!=observed[index]):
                raise ValueError('waypoint, grasp, joint vector or FCL verdict differs')
            if not observed[index]['collision']:
                if report['policy'].endswith('_v2'):
                    check_reverse(args.run,index,row,actual)
                validated.append(dict(row,**({'reverse':{k:v for k,v in row['reverse'].items()
                    if k!='request_hashes'}} if 'reverse' in row else {})))
            elif 'reverse' in row:
                raise ValueError('colliding endpoint was continued')
        cases[name] = dict({k:v for k,v in case.items() if k!='rows'},
            clear_yaws=sorted({r['yaw_deg'] for r in validated}),clear_candidates=validated,
            reverse_passes=sum(r.get('reverse',{}).get('passed',False) for r in validated))
    return dict(report,cases=cases,source_report_sha256=digest(args.run/'result.json'),
                closure_authorized=False,physical_grasp_verified=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','descent','transfer','contact','pitch','depth','lateral','centered-plan','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args)
    atomic(args.output,report)
    print({name:case['clear_yaws'] for name,case in report['cases'].items()})
