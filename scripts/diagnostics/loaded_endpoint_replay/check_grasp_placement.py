"""Compare screened grasp transforms at identical upright placement endpoints."""
import argparse
from collections import Counter
from itertools import product
from math import radians
from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
import numpy as np
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
import yaml

from audit_corrected_plan import audit as audit_plan
from audit_grasp_depth import audit as audit_translation
from audit_grasp_pitch import audit as audit_pitch
from audit_loaded_descent import audit as audit_descent
from audit_overhead_reference import digest, read
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_placement_grid import ELBOW_SEEDS, WRISTS, endpoints, reverse_branch
from check_standoff import arm, hand_goal, object_pose, save_request, spec
from panda_manipulation.geometry import PoseSpec, Vector3, compose_pose, quaternion_from_euler, relative_pose
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import PLACE, YAWS_DEG
from run import serialize, solve


ANGLES = (*YAWS_DEG,-135,-45,45,135)


def place_hand(box,hand,yaw):
    goal = PoseSpec('panda_link0',Vector3(*PLACE),quaternion_from_euler(0.,0.,radians(yaw)))
    return compose_pose(goal,relative_pose(box,hand,'target_cube'),'panda_link0')


def candidate_requests(args):
    files = []
    checked = audit_pitch(args.pitch,args.contact)
    if 12.5 not in checked['sampled_geometry_candidates_deg']:
        raise ValueError('12.5 degree grasp failed the original screen')
    files.append(('pitch_12_5',args.pitch/'7.5'/'0.cdr',args.pitch))
    for name,root,offset in (('centered_y_minus6',args.lateral,-6.),
                             ('shallower_1_5',args.depth,-1.5),
                             ('shallower_3',args.depth,-3.)):
        if offset not in audit_translation(root,args.contact)['sampled_candidates_mm']:
            raise ValueError(f'{name} failed its original grasp screen')
        rows = read(root/'result.json')['rows']
        index = next(i for i,row in enumerate(rows) if row['offset_mm']==offset)
        files.append((name,root/str(index)/'0.cdr',root))
    bound = audit_plan(args.centered_plan)['pitch_candidate']
    if bound['world_y_offset_mm']!=-6. or bound['grasp_sha256']!=digest(files[1][1]):
        raise ValueError('centered pregrasp plan does not bind this grasp')
    return files


def run(args):
    audited = audit_descent(args.descent,args.transfer)
    files = candidate_requests(args)
    parameters = args.parameters.resolve()
    if digest(parameters)!=read(args.transfer/'live_closure_result.json')['parameters_sha256']:
        raise ValueError('robot parameters differ from measured source')
    full = read(args.descent/'route_replay_scene.json')
    if full['robot_state']['attached_collision_objects']:
        raise ValueError('source scene must have a detached target')
    _,scene = serialize(PlanningScene,full)
    req_path = args.descent/'descent_upright_yaw_-90_request.json'
    original = read(req_path)
    state = original['start_state']['joint_state']
    joint_map = dict(zip(state['name'],state['position'],strict=True))
    anchor = np.array([joint_map[name] for name in ARM])
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
    fk = endpoint_fk.EndpointFk(urdf)
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local experiment output')
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(scene)
    summaries = {}
    for name,path,screen in files:
        grasp = deserialize_message(path.read_bytes(),Query.Request)
        box,hand = object_pose(grasp),spec(grasp.waypoints[0])
        original.update(mode=0,waypoints=[original['waypoints'][-1]],measure_palm_goal_clearance=False)
        req,_ = serialize(Query.Request,original)
        req.payload = grasp.payload
        rows = []
        for index,(yaw,wrist,elbow) in enumerate(product(ANGLES,WRISTS,ELBOW_SEEDS)):
            label = str(len(summaries)*1000+index)
            assign_pose(req.waypoints[0],place_hand(box,hand,yaw))
            seed = anchor.copy()
            if elbow is not None:
                seed[2] = elbow
            solved = solve(fk,hand_goal(req),np.clip(seed,low,high),low,high,fixed_wrist=wrist)
            row = dict(index=label,yaw_deg=yaw,wrist_rad=wrist,seed_joint3_rad=elbow,solved=solved['kinematic'])
            if solved['kinematic']:
                arm(req,solved['joints'])
                row.update(joints_rad=solved['joints'],request_sha256=save_request(out,label,req))
            rows.append(row)
        ids = [row['index'] for row in rows if row['solved']]
        log = f'endpoints_{name}'
        outcomes = endpoints(checker(args.checker.resolve(),parameters,out,
            [f'{index} 1' for index in ids],'',log),ids)
        for row in rows:
            if row['solved']:
                row['endpoint'] = outcomes[row['index']]
                if not row['endpoint']['collision']:
                    row['reverse'] = reverse_branch(out,row['index'],scene,fk,low,high,
                        args.checker.resolve(),parameters)
        summaries[name] = dict(grasp_sha256=digest(path),screen_sha256=digest(screen/'result.json'),
            attempts=len(rows),solved=len(ids),clear=sum(not v['collision'] for v in outcomes.values()),
            endpoint_log_sha256=digest(out/f'{log}.log'),
            pairs=dict(Counter(pair for v in outcomes.values() for pair in v['pairs'])),rows=rows)
    atomic(out/'result.json',dict(policy='preclosure_grasp_placement_endpoint_grid_v2',
        measured_descent_sha256=audited['transfer_result_sha256'],scene_sha256=digest(out/'scene-1.cdr'),
        parameters_sha256=digest(parameters),checker_sha256=digest(args.checker),place_center_m=PLACE,
        cases=summaries,commands=False,qualification=False,transfer_or_release_verified=False))
    print({name:(case['attempts'],case['solved'],case['clear'],
          sum(row.get('reverse',{}).get('passed',False) for row in case['rows']))
          for name,case in summaries.items()},flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('descent','transfer','contact','pitch','depth','lateral','centered-plan',
                'parameters','checker','fk-build','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
