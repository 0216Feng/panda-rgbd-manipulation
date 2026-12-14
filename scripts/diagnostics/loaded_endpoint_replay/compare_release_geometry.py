"""Compare the v1.0 negative-Y physical row with the unchanged v1.1 object goal."""
import argparse
from copy import deepcopy
import csv
import json
from math import dist
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_ranked_pregrasp_pair import frozen_benchmark_files
from run_fixed_regression import verify_source
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_standoff import arm, checked_rows, digest, hand_goal, object_pose, read, save_request
from run import solve
from posture_branch import trace as trace_branch


def geometry(path):
    world=ET.parse(path).getroot().find('world')
    result={}
    for name in ('target_cube','obstacle_block','dynamic_obstacle'):
        model,=world.findall(f"./model[@name='{name}']")
        collision,=model.findall('link/collision')
        result[name]=dict(model_pose=list(map(float,model.findtext('pose').split())),
                          link_pose=list(map(float,model.findtext('link/pose','0 0 0 0 0 0').split())),
                          collision_pose=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split())),
                          size=list(map(float,collision.findtext('geometry/box/size').split())))
    return result


def first_contact(rows, stage):
    return next(r for r in rows if r['stage']==stage and r['mode']=='executed' and r['bilateral_contact']=='True')


def rotated_goal(goal, center, yaw):
    rotation=Rotation.from_euler('z',yaw,degrees=True)
    return np.r_[center+rotation.apply(goal[:3]-center),(rotation*Rotation.from_quat(goal[3:])).as_quat()]


def set_goal(req, goal):
    for k,v in zip('xyz',goal[:3],strict=True):setattr(req.waypoints[0].position,k,float(v))
    for k,v in zip('xyzw',goal[3:],strict=True):setattr(req.waypoints[0].orientation,k,float(v))


def run(args):
    out=args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):raise ValueError('local runs directory required')
    stable=Path('artifacts/baselines/v1.0.0')
    release=args.release/'static_obstacles'
    prior=read(args.endpoint_audit)
    survey=read(args.survey/'result.json')['pipeline_result']
    if (digest(release/'results.csv')!=digest(stable/'static_obstacles/results.csv')
            or (args.release/'commit.txt').read_text().strip()!=(stable/'commit.txt').read_text().strip()
            or prior['plan']['capture_sha256']!=digest(args.survey/'result.json')
            or prior['plan']['parameters_sha256']!=digest(args.parameters)):
        raise ValueError('release or survey inputs differ')
    config=read(args.survey/'experiment_config.json')
    verify_source(read(args.survey/'source_manifest.json'),config,config['source_commit'],
                  required_files=frozen_benchmark_files(config['source_commit']))
    admission=survey['start_scene_admission']
    replay_readback(admission)
    old_world,=release.glob('logs/worlds/rgbd/*scenario_003.sdf')
    if geometry(old_world)!=geometry(args.survey/'world.sdf') or digest(args.survey/'world.sdf')!=admission['world_sha256']:
        raise ValueError('physical geometry or survey world differs')
    with (release/'results.csv').open(newline='') as stream:
        old,=[r for r in csv.DictReader(stream) if r['scenario_name']=='negative_y_barrier']
    if old['trial']!='3' or old['final_state']!='SUCCESS':raise ValueError('wrong historical verdict')
    trace,=release.glob('logs/trial_003_telemetry_*/samples.csv')
    with trace.open(newline='') as stream:rows=list(csv.DictReader(stream))
    frames=[first_contact(rows,stage) for stage in ('gripper_closed','cartesian_place_descent_stage_6_of_6')]
    prior_q=[np.array([float(r['arm_feedback_'+n]) for n in ARM]) for r in frames]
    hands=[np.array([float(r['hand_q'+k]) for k in 'xyzw']) for r in frames]
    rel=Rotation.from_quat(hands[1])*Rotation.from_quat(hands[0]).inv()
    contract=survey['shared_grasp_contract']
    pick,place=[np.array([contract[k]['position'][axis] for axis in 'xyz']) for k in ('target_center','place_center')]
    if any(contract[k]['orientation']!=dict(x=0.,y=0.,z=0.,w=1.) for k in ('target_center','place_center')):
        raise ValueError('expected original upright goal')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    urdf=yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk=endpoint_fk.EndpointFk(urdf)
    bounds=source_position_domains(urdf)
    low,high=(np.array(bounds[k]) for k in ('lower_bounds','upper_bounds'))
    src=read(args.exact/'solver_rows.json')
    seed=next(r for r in src['rows'] if r['candidate']=='shared_palm_v1_pitch-20_yaw00' and r['kinematic'])
    ident=seed['id']; scene='scene-'+ident.split('-')[0]+'.cdr'
    if any(digest(args.exact/f)!=src['collision_inputs_sha256'][f] for f in (ident+'.cdr',scene)):
        raise ValueError('loaded endpoint CDR differs')
    original=deserialize_message((args.exact/(ident+'.cdr')).read_bytes(),Query.Request)
    baseline=object_pose(original).as_dict()
    if dist(list(baseline['position'].values()),place)>1e-8 or rotation_distance(baseline,contract['place_center'])>1e-7:
        raise ValueError('source object goal differs')
    hand=np.array(hand_goal(original))
    out.mkdir()
    (out/'scene-1.cdr').write_bytes((args.exact/scene).read_bytes())
    pick_req=deepcopy(original)
    pick_goal=hand.copy(); pick_goal[:3]+=pick-place
    set_goal(pick_req,pick_goal)
    grasp=solve(fk,pick_goal,prior_q[0],low,high)
    if grasp['kinematic']:
        arm(pick_req,grasp['joints']);save_request(out,'0',pick_req)
        grasp['closure']=grade(checker(args.checker,args.parameters.resolve(),out,['0 1'],'--closure-sweep','pick'))
    schedule=[]; cases=[]
    for i,yaw in enumerate((-45,0),1):
        goal=rotated_goal(hand,place,yaw)
        req=deepcopy(original);set_goal(req,goal)
        obj=object_pose(req).as_dict()
        if dist([obj['position'][k] for k in 'xyz'],place)>1e-8 or (
                Rotation.from_quat([obj['orientation'][k] for k in 'xyzw']).inv()*Rotation.from_euler('z',yaw,degrees=True)
                ).magnitude()>1e-7:
            raise ValueError('grasp transform or object goal changed unexpectedly')
        proposal=solve(fk,goal,prior_q[1],low,high)
        case=dict(yaw_deg=yaw,proposal=proposal)
        if proposal['kinematic']:
            arm(req,proposal['joints']);case['request_sha256']=save_request(out,str(i),req);schedule.append((str(i),1))
        cases.append(case)
    loaded=checked_rows(args.checker,args.parameters,out,schedule,'loaded')
    released=checked_rows(args.checker,args.parameters,out,[(k,s) for k,s in schedule if not loaded[k]['collision']],'release',True)
    for i,case in enumerate(cases,1):
        k=str(i)
        case.update(loaded=loaded.get(k),released=released.get(k))
        if k in released and dist(released[k]['center_m'],place)>2e-5:raise ValueError('released FK center differs')
        case['release_admitted']=k in released and not released[k]['collision'] and released[k]['clearance_m']>=MIN_SUFFIX_CLEARANCE
    result=dict(policy='historical_seed_same_scene_yaw_contrast_v1', geometry=geometry(old_world),
        release_commit=(args.release/'commit.txt').read_text().strip(),survey_commit=config['source_commit'],
        csv_sha256=digest(release/'results.csv'),telemetry_sha256=digest(trace),historical_error_m=float(old['place_error_m']),
        source_world_sha256=digest(old_world),survey_world_sha256=admission['world_sha256'],
        observed_hand_delta_world_zyx_deg=rel.as_euler('ZYX',degrees=True).tolist(),
        measured_object_yaw_available=False,sample_elapsed_s=[float(r['elapsed_s']) for r in frames],
        historical_measured_seed_joints=[q.tolist() for q in prior_q],pick=grasp,place=cases,physical_trials_added=0,qualification=False)
    if args.trace_branch:
        fixed = cases[-1]
        if not (grasp.get('closure',{}).get('passed') and fixed['yaw_deg']==0 and fixed['proposal']['kinematic']):
            raise ValueError('fixed endpoint branch requires a verified pickup and pose-valid starting state')
        states={}; ends={}; branch_requests={}
        for direction in (-1,1):
            joints,end=trace_branch(fk,hand,np.array(fixed['proposal']['joints']),low,high,direction)
            ends[str(direction)]={'samples':len(joints),'stop':end}
            for n,q in enumerate(joints):
                key=f'{3 if direction<0 else 4}-{n}'
                req=deepcopy(original);arm(req,q)
                branch_requests[key]=save_request(out,key,req)
                states[key]=q
        inspected=checked_rows(args.checker,args.parameters,out,[(k,1) for k in states],'branch-loaded')
        clear=[(k,1) for k,row in inspected.items() if not row['collision']]
        open_states=checked_rows(args.checker,args.parameters,out,clear,'branch-release',True)
        if any(dist(row['center_m'],place)>2e-5 for row in open_states.values()):
            raise ValueError('branch release center differs')
        passed=[key for key,r in open_states.items() if not r['collision'] and r['clearance_m']>=MIN_SUFFIX_CLEARANCE]
        result['fixed_goal_branch']=dict(ends=ends,states=states,request_sha256=branch_requests,loaded=inspected,
                                         released=open_states,admitted=passed)
        print('branch',ends,'loaded clear',len(clear),'release admitted',len(passed))
    result['parameters_sha256']=digest(args.parameters)
    result['checker_sha256']=digest(args.checker)
    result['fk_sha256']=digest(Path(endpoint_fk.__file__))
    atomic(out/'result.json',result)
    print(result['observed_hand_delta_world_zyx_deg'],grasp['kinematic'],grasp.get('closure',{}).get('reasons'))
    for case in cases: print(case['yaw_deg'],case['proposal']['kinematic'],case['loaded'],case['released'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('output','release','survey','exact','endpoint-audit','parameters','checker','fk-build'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--trace-branch',action='store_true')
    run(parser.parse_args())
