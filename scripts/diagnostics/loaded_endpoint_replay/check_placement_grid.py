"""Screen fixed-center upright placement branches before continuing upward."""
import argparse
from math import ceil, dist
from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
import numpy as np
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
import yaml

from audit_loaded_descent import audit
from audit_overhead_reference import digest, read
from check_corrected_contact import checker, lift_edges
from check_reverse_descent import STEPS, summarize
from check_standoff import arm, hand_goal, save_request
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from replay_loaded_descent import YAWS_DEG
from run import serialize, solve


WRISTS = (-1.,-.5,0.,.25,.5,.75,1.,1.5,2.)
ELBOW_SEEDS = (None,-.8,.8)


def endpoints(text, expected):
    results = {}
    for line in text.splitlines():
        if not line.startswith('ENDPOINT '):
            continue
        _,index,position,rotation,bounds,collision,*pairs = line.split()
        if (index in results or bounds!='1' or collision not in ('0','1')
                or not 0.<=float(position)<=1e-5 or not 0.<=float(rotation)<=1e-5
                or bool(pairs)!=(collision=='1')):
            raise ValueError('invalid exact endpoint witness')
        results[index] = dict(collision=collision=='1',pairs=pairs)
    if list(results)!=expected:
        raise ValueError('endpoint inventory differs from solved candidates')
    return results


def reverse_branch(out,index,scene,fk,low,high,binary,params,*,edge_mode='--edges'):
    folder = out/f'branch-{index}'
    folder.mkdir()
    (folder/'scene-1.cdr').write_bytes(scene)
    req = deserialize_message((out/f'{index}.cdr').read_bytes(),Query.Request)
    seed = arm(req)
    origin = req.waypoints[0].position.z
    hashes = [save_request(folder,'0',req)]
    edges,schedule = [],[]
    for step in range(1,STEPS+1):
        req.waypoints[0].position.z = origin+step*.001
        answer = solve(fk,hand_goal(req),seed,low,high)
        if not answer['kinematic'] or dist(seed,answer['joints'])>.03:
            break
        following = np.array(answer['joints'])
        edges.append((str(step-1),max(4,ceil(max(abs(following-seed))/.001))+1))
        schedule.append(f'{step-1} 1 {step}')
        seed = following
        arm(req,seed)
        hashes.append(save_request(folder,str(step),req))
    checks = lift_edges(checker(binary,params,folder,schedule,edge_mode,'edges'),edges) if edges else []
    return dict(summarize(checks),upper_joints_rad=seed.tolist(),
        request_hashes=hashes,edges_log_sha256=digest(folder/'edges.log') if edges else None)


def run(args):
    prior = audit(args.descent,args.transfer)
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local experiment output')
    binary,params = args.checker.resolve(),args.parameters.resolve()
    if digest(params)!=read(args.transfer/'live_closure_result.json')['parameters_sha256']:
        raise ValueError('robot parameters differ from physical closure')
    full_scene = read(args.descent/'route_replay_scene.json')
    if full_scene['robot_state']['attached_collision_objects']:
        raise ValueError('global scene contains an attachment')
    targets = [obj for obj in full_scene['world']['collision_objects'] if obj['id']=='target_cube']
    _,scene = serialize(PlanningScene,full_scene)
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(params.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(scene)
    rows = []
    for yaw in YAWS_DEG:
        label = f'upright_yaw_{yaw}'
        proof = next(r for r in prior['rows'] if r['label']==label)
        request,reply = (read(args.descent/f'descent_{label}_{kind}.json') for kind in ('request','reply'))
        scope = reply['source_scope']
        if (scope['robot_model_name']!=full_scene['robot_model_name']
                or scope['allowed_collision_matrix']!=full_scene['allowed_collision_matrix']
                or scope['world']['collision_objects']!=targets):
            raise ValueError('prediction ownership scope differs from full scene')
        state = request['start_state']['joint_state']
        fallback = dict(zip(state['name'],state['position'],strict=True))
        collision = dict(zip(reply['first_collision_joint_names'],reply['first_collision_joint_positions'],strict=True))
        seed_values = collision if all(name in collision for name in ARM) else fallback
        anchor = np.array([seed_values[name] for name in ARM])
        request.update(mode=0,waypoints=[request['waypoints'][-1]],measure_palm_goal_clearance=False)
        req,_ = serialize(Query.Request,request)
        for wrist in WRISTS:
            for elbow in ELBOW_SEEDS:
                seed = anchor.copy()
                if elbow is not None:
                    seed[2] = elbow
                solved = solve(fk,hand_goal(req),np.clip(seed,low,high),low,high,fixed_wrist=wrist)
                index = str(len(rows))
                row = dict(index=index,yaw_deg=yaw,endpoint_fixed_wrist_rad=wrist,seed_joint3_rad=elbow,
                    source_request_sha256=proof['request_sha256'],source_reply_sha256=proof['reply_sha256'],
                    solved=solved['kinematic'])
                if solved['kinematic']:
                    arm(req,solved['joints'])
                    row['endpoint_cdr_sha256'] = save_request(out,index,req)
                    row['endpoint_joints_rad'] = solved['joints']
                rows.append(row)
    ids = [row['index'] for row in rows if row['solved']]
    verdicts = endpoints(checker(binary,params,out,[f'{index} 1' for index in ids],'','endpoints'),ids)
    for row in rows:
        index = row['index']
        if index not in verdicts:
            continue
        row['endpoint'] = verdicts[index]
        if row['endpoint']['collision']:
            continue
        row['reverse'] = reverse_branch(out,index,scene,fk,low,high,binary,params)
    atomic(out/'result.json',dict(policy='fixed_center_yaw_redundancy_grid_v1',rows=rows,
        descent_result_sha256=digest(args.descent/'descent_replay_result.json'),
        checker_sha256=digest(binary),parameters_sha256=digest(params),
        full_scene_sha256=digest(args.descent/'route_replay_scene.json'),
        endpoint_log_sha256=digest(out/'endpoints.log'),commands=False,qualification=False))
    print(len(rows),len(ids),sum(not v['collision'] for v in verdicts.values()),
        sum(row.get('reverse',{}).get('passed',False) for row in rows),flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('descent','transfer','parameters','checker','fk-build','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
