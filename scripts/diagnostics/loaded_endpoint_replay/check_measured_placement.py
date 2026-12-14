"""Recheck the minus-135 degree placement family with measured payload geometry."""
import argparse
from itertools import product
from pathlib import Path
import sys

from moveit_msgs.msg import PlanningScene
import numpy as np
import yaml

from audit_loaded_descent import audit as audit_descent
from audit_overhead_reference import digest, read
from check_corrected_contact import checker
from check_grasp_pitch import assign_pose
from check_grasp_placement import place_hand
from check_placement_grid import endpoints, reverse_branch
from check_standoff import arm, hand_goal, save_request
from panda_manipulation.execution_scene_readback import _pose
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from run import serialize, solve


YAW = -135
WRIST_OFFSETS = (0.,-.03,.03,-.06,.06,-.12,.12)


def inputs(descent,transfer,nominal):
    source = audit_descent(descent,transfer)
    file = descent/'descent_upright_yaw_-90_request.json'
    original = read(file)
    original.update(mode=0,waypoints=[original['waypoints'][-1]],measure_palm_goal_clearance=False)
    req,_ = serialize(Query.Request,original)
    goal = place_hand(_pose(source['measured_object_base_pose']),_pose(source['hand_start']),YAW)
    assign_pose(req.waypoints[0],goal)
    prior = read(nominal)
    if (prior['measured_descent_sha256']!=source['transfer_result_sha256']
            or prior['policy']!='preclosure_grasp_placement_endpoint_grid_v2'):
        raise ValueError('nominal screen does not use this transfer source')
    case = prior['cases']['centered_y_minus6']
    seeds = [r for r in case['clear_candidates'] if r['yaw_deg']==YAW and r['reverse']['passed']]
    if len(seeds)!=3 or any(row['wrist_rad']!=.75 for row in seeds):
        raise ValueError('expected three screened nominal seed attempts')
    return req, seeds, digest(file)


def run(args):
    req,seeds,source_sha = inputs(args.descent,args.transfer,args.nominal)
    params,binary = args.parameters.resolve(),args.checker.resolve()
    if digest(params)!=read(args.transfer/'live_closure_result.json')['parameters_sha256']:
        raise ValueError('robot model differs from the measured transfer')
    _,scene = serialize(PlanningScene,read(args.descent/'route_replay_scene.json'))
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk

    urdf = yaml.safe_load(params.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    limits = source_position_domains(urdf)
    low,high = (np.asarray(limits[k]) for k in ('lower_bounds','upper_bounds'))
    fk = endpoint_fk.EndpointFk(urdf)
    out = args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected local experiment output')
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(scene)
    rows = []
    for i,(seed,offset) in enumerate(product(seeds,WRIST_OFFSETS)):
        wrist = seed['wrist_rad']+offset
        answer = solve(fk,hand_goal(req),np.array(seed['joints_rad']),low,high,fixed_wrist=wrist)
        index = str(i)
        row = dict(index=index,seed_id=seed['index'],wrist_rad=wrist,solved=answer['kinematic'])
        if answer['kinematic']:
            arm(req,answer['joints'])
            row.update(joints_rad=answer['joints'],request_sha256=save_request(out,index,req))
        rows.append(row)
    ids = [row['index'] for row in rows if row['solved']]
    verdicts = endpoints(checker(binary,params,out,[f'{i} 1' for i in ids],'','endpoints'),ids)
    for row in rows:
        index = row['index']
        if index in verdicts:
            row['endpoint'] = verdicts[index]
            if not row['endpoint']['collision']:
                row['reverse'] = reverse_branch(out,index,scene,fk,low,high,binary,params)
    atomic(out/'result.json',dict(policy='measured_minus135_placement_v1',yaw_deg=YAW,rows=rows,
        nominal_audit_sha256=digest(args.nominal),measured_request_sha256=source_sha,
        scene_sha256=digest(out/'scene-1.cdr'),checker_sha256=digest(binary),
        parameters_sha256=digest(params),endpoint_log_sha256=digest(out/'endpoints.log'),
        commands=False,qualification=False))
    print('solved',len(ids),'clear',sum(not x['collision'] for x in verdicts.values()),
          'sampled paths',sum(row.get('reverse',{}).get('passed',False) for row in rows),flush=True)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('descent','transfer','nominal','parameters','checker','fk-build','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
