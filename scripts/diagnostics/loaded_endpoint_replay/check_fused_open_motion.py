"""Screen a short open-hand recenter against the same worlds used for closure; no actions."""
import argparse
from copy import deepcopy
from math import ceil
from pathlib import Path
from shutil import copyfile
import sys

import numpy as np
import yaml
from moveit_msgs.msg import PlanningScene
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker,lift_edges
from check_standoff import arm,save_request
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require
from panda_manipulation.ik_consistency import ARM


def run(source,study,binary,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (source,study,binary,out)) and
            not out.exists(),'fresh local replay required')
    record=read(study/'result.json')
    require(record['capture_sha256']==digest(source/'result.json') and record['closure_authorized'] is False and
            record['fused_grid_passes']==record['fused_grid_cases']==27,'missing bounded closure study')
    generated=source/'generated';config=generated/'matched_params.yaml';gen=read(generated/'result.json')
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118';sys.path.insert(0,str(fk_dir));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==gen['fk_sha256'],'FK mismatch')
    fk=endpoint_fk.EndpointFk(yaml.safe_load(config.read_text())['payload_prediction_server']['ros__parameters']['robot_description'])
    joint=read(source/'open_sensor_view.json')['samples'][-1]['joint']
    measured=dict(zip(joint['names'],joint['positions'],strict=True))
    cases=record['cases'];start=np.array([measured[n] for n in ARM])
    end=np.array(cases['corrected_visual']['joints'])
    require(np.array_equal(start,cases['current_visual']['joints']) and max(abs(end-start))<.03,'wrong start or excessive step')
    pose=np.array(fk.pose(start));offset=np.array(record['correction_m']);length=np.linalg.norm(offset)
    require(0<length<=.004,'not a local recenter')
    steps=ceil(length/.001);out.mkdir();expected=[];schedule=[]
    for i in range(27):
        case=cases[f'fused_grid_{i}'];idx=case['id']
        require(case['passed'] and np.array_equal(case['joints'],end),'closure and path endpoints differ')
        path=study/f'scene-{idx}.cdr';copyfile(path,out/f'scene-{i}.cdr')
        scene=load_cdr(path,PlanningScene);obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
        req=load_cdr(study/(idx+'.cdr'));req.phase='READY_WORLD';req.start_state.attached_collision_objects=[]
        req.payload=deepcopy(obj)
        js=req.start_state.joint_state
        for n in ('panda_finger_joint1','panda_finger_joint2'):js.position[js.name.index(n)]=measured[n]
        for k,v in zip('xyzw',pose[3:],strict=True):setattr(req.waypoints[0].orientation,k,v)
        for j,t in enumerate(np.linspace(0,1,steps+1)):
            arm(req,start+t*(end-start))
            for k,v in zip('xyz',pose[:3]+t*offset,strict=True):setattr(req.waypoints[0].position,k,v)
            key=i*(steps+1)+j;save_request(out,str(key),req)
            if j<steps:
                expected.append((str(key),max(4,ceil(max(abs(end-start))/steps/.001))+1))
                schedule.append(f'{key} {i} {key+1}')
    rows=lift_edges(checker(binary,config,out,schedule,'--open-recenter-edges','fused_edges'),expected)
    passed=all(r['collision_samples']==0 and r['clearance_m'] is not None and r['clearance_m']>=.005 and
               r['position_error_m']<=1e-5 and r['rotation_error_rad']<=1e-5 for r in rows)
    report=dict(passed=passed,edges=rows,samples=sum(r['samples'] for r in rows),
                min_gap_m=min((r['clearance_m'] for r in rows if r['clearance_m'] is not None),default=None),
                capture_sha256=record['capture_sha256'],study_sha256=digest(study/'result.json'),checker_sha256=digest(binary),
                qualification=False,closure_authorized=False,controller_goals=0,
                scope='sampled joint-linear geometry only; not timed execution or a fresh live observation')
    atomic(out/'result.json',report);print({k:v for k,v in report.items() if k!='edges'})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','study','checker','output'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in vars(a).values()))
