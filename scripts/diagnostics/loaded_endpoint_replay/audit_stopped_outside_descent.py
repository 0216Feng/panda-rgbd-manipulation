"""Counterfactual descent geometry from stopped transfer feedback. Never dispatches motion."""
import argparse
from pathlib import Path
import json
from hashlib import sha256
from copy import deepcopy
import subprocess
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_prefix
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation_cpp.endpoint_fk import EndpointFk
from panda_manipulation.pick_plan_pipeline import object_aligned_place_pose
from panda_manipulation.ik_consistency import source_position_domains,ARM,FINGERS
from panda_manipulation.attachment_calibration import event_errors
from panda_manipulation.shared_payload_contact import phase_errors
from generate_fused_placement import projection_solver
from replay_certified_carry_pair import model_parameters,ROOT,require
from run import endpoint_scene,serialize
from check_standoff import save_request

def replay(folder,out):
    r=json.loads((folder/'result.json').read_text());t=r['pipeline_result']
    require(r['strict_shutdown_verified'] and r['final_state']=='FAILED' and
            t['arm_action_deadline_events'][-1]['stage']=='cartesian_pre_place_transfer_stage_4_of_4' and
            t['arm_action_deadline_events'][-1]['action_status']==4 and
            t['failure_reason'].startswith('cartesian_place_descent_stage_1_of_6: unsafe Cartesian trajectory:'),
            'requires actual transfer and first descent rejection before motion')
    measured=r['physical_row']['home_feedback']
    require(measured['joint_names']==ARM+FINGERS and not measured['initial_home_substituted'] and
            len(measured['samples'])>=3 and all(s['valid'] for s in measured['samples']),'missing independent stopped feedback')
    samples=np.array([s['positions'] for s in measured['samples']]);q=samples[0,:7]
    require(np.ptp(samples,axis=0).max()<.0001,'post-terminal endpoint not stationary')
    a=t['start_scene_admission'];params=model_parameters(a,dict(finger_contact_profile='stock'))
    xml=params['robot_description'];lim=source_position_domains(xml);fk=EndpointFk(xml)
    ev,=[e for e in t['payload_contact_events'] if 'calibration' in e];require(not event_errors(ev),'calibration changed')
    goal=object_aligned_place_pose(t['shared_grasp_contract']['place_center'],ev['calibration']['measured_object_in_hand_pose'])
    g=np.array([goal['position'][k] for k in 'xyz']+[goal['orientation'][k] for k in 'xyzw'])
    origin=np.array(fk.pose(q));err=(Rotation.from_quat(origin[3:]).inv()*Rotation.from_quat(g[3:])).magnitude()
    require(np.linalg.norm(origin[:3]-g[:3]-[0,0,.12])<.0001 and err<.0001,'post-terminal hand is not the compensated pre-place pose')
    ready=t['payload_contact_events'][0]['observed'];attached=t['payload_contact_events'][-1]['observed']
    require(not phase_errors(ready,'READY_WORLD') and not phase_errors(attached,'ATTACHED_DESCENT'),'wrong source scopes')
    entry=deepcopy(next(e['request'] for e in t['private_prediction_events'] if e['mode']==0 and e['phase']=='ATTACHED_DESCENT'))
    obj,=attached['robot_state']['attached_collision_objects']
    entry.update(source_phase='READY_WORLD',payload=obj['object'])
    entry['start_state']['attached_collision_objects']=[obj]
    req,_=serialize(Query.Request,entry);js=req.start_state.joint_state
    js.name=ARM+FINGERS;js.position=samples[0].tolist();js.velocity=[];js.effort=[]
    require(out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),'fresh local output required')
    out.mkdir();(out/'scene-0.cdr').write_bytes(endpoint_scene(a,ready))
    settings=out/'model.yaml';settings.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    solve,_=projection_solver(fk,g[3:],np.array(lim['lower_bounds']),np.array(lim['upper_bounds']))
    qs=[q];edges=[];xyz=origin[:3]
    for i in range(121):
        target=xyz-[0,0,i*.001]
        if i:qs.append(solve(qs[-1],target));edges.append(f'{i-1} 0 {i}')
        for k,v in zip('xyz',target):setattr(req.waypoints[0].position,k,float(v))
        for k,v in zip('xyzw',g[3:]):setattr(req.waypoints[0].orientation,k,float(v))
        js.position=qs[-1].tolist()+samples[0,7:].tolist();save_request(out,str(i),req)
    schedule=out/'edges.txt';schedule.write_text('\n'.join(edges)+'\n')
    checker=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
    run=subprocess.run([str(checker),str(out),str(schedule),'--redundant-descent-edges','--ros-args','--params-file',str(settings)],
        capture_output=True,text=True,timeout=60)
    (out/'checker.log').write_text(run.stdout+run.stderr);run.check_returncode()
    lines=[l.split() for l in run.stdout.splitlines() if l.startswith('EDGE ')]
    require(len(lines)==120 and [int(l[1]) for l in lines]==list(range(120)),'checker coverage differs')
    stages=[]
    for i in range(6):
        section=lines[20*i:20*i+20];clear=[float(l[6]) for l in section if len(l)>=9 and l[6]!='NA']
        stages.append(dict(stage=i+1,path_rad=float(np.linalg.norm(np.diff(qs[20*i:20*i+21],axis=0),axis=1).sum()),
            samples=sum(int(l[2]) for l in section),collisions=sum(int(l[3]) for l in section),
            max_pos_error_m=max(float(l[4]) for l in section),max_angle_error_rad=max(float(l[5]) for l in section),
            minimum_sampled_clearance_m=min(clear) if clear else None))
    report=dict(source_sha256=sha256((folder/'result.json').read_bytes()).hexdigest(),checker_sha256=sha256(checker.read_bytes()).hexdigest(),
        observation='stationary post-terminal feedback, not live dispatch feedback',source_failure=t['failure_reason'],
        first_colliding_edge=next((int(l[1]) for l in lines if int(l[3])),None),first_clearance_pair=lines[0][7:9],original_descent=t['cartesian_trajectory_metrics'][-1],stages=stages,qualification=False,timed=False,commands=0)
    (out/'result.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(stages))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();replay(args.folder.resolve(),args.output.resolve())
