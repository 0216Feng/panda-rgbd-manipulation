"""Read back visual inputs, independent score timing and every closure-sweep result."""
import argparse
from collections import defaultdict
from math import dist
from pathlib import Path
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from endpoint_table_evidence import run as regrade
from inspect_endpoint_sensors import ROOT,require,digest,read,atomic
from audit_closure_sweep import grade
from check_standoff import arm,object_pose


def audit(source,geometry):
    scored=regrade(source);saved=read(source/'blind_shadow.json')
    require(saved==scored and len(saved['phases'])==6,'visual or independent score changed')
    raw=read(source/'result.json');estimate=read(geometry/'result.json');blind=read(geometry/'visual_inputs.json')
    require(raw['controller_goals']==2 and not raw['qualification'] and not raw['physical_grasp'] and
            estimate['capture_sha256']==blind['capture_sha256']==digest(source/'result.json') and
            estimate['shadow_sha256']==digest(source/'blind_shadow.json') and not estimate['closure_authorized'],
            'scope, capture or geometry changed')
    measured=raw['open_execution']['final']['positions']
    log=defaultdict(list)
    for line in (geometry/'all.log').read_text().splitlines():
        if line.startswith('GRASP '):log[line.split()[1]].append(line)
    require(len(set(v['id'] for v in estimate['cases'].values()))==len(estimate['cases'])==len(log),'duplicate case')
    for name,v in estimate['cases'].items():
        idx=v['id'];q=deserialize_message((geometry/(idx+'.cdr')).read_bytes(),Query.Request)
        scene=deserialize_message((geometry/f'scene-{idx}.cdr').read_bytes(),PlanningScene)
        obj,=[o for o in scene.world.collision_objects if o.id=='target_cube'];m=obj.primitive_poses[0].position
        require(obj.header.frame_id=='world' and [m.x,m.y,m.z]==v['center_m'] and
                dist(object_pose(q).position.as_dict().values(),v['center_m'])<1e-8 and arm(q).tolist()==v['joints'],
                'box, hand transform or joints differ')
        if name not in ('current_oracle_score','corrected_oracle_score'):
            require(all(blind['cases'][name][k]==v[k] for k in ('center_m','id','joints')),'vision-only proposal changed')
        else:require(name not in blind['cases'],'oracle used in proposal')
        if name.startswith('current_') or name=='as_planned':
            require(max(abs(measured[f'panda_joint{i}']-x) for i,x in enumerate(v['joints'],1))<.001,'measured posture changed')
        else:require(v['joints']==estimate['cases']['corrected_visual']['joints'],'perturbed case used a different hand')
        verdict=grade('\n'.join(log[idx]),idx)
        require(verdict['passed']==v['passed'] and verdict['reasons']==v['reasons'] and len(verdict['samples'])==v['samples']==33
                and verdict['first_contact_m']==v['first_contact_m'],'closure judgement changed')
    corners=[v['passed'] for k,v in estimate['cases'].items() if k.startswith('corrected_corner_')]
    stress=[v['passed'] for k,v in estimate['cases'].items() if k.startswith('anchor_error_')]
    require(len(corners)==24 and len(stress)==2*len(corners) and sum(corners)==estimate['corrected_corner_passes']
            and sum(stress)==estimate['anchor_error_passes'],'incomplete stress set')
    return dict(source_sha256=saved['capture_sha256'],shadow_sha256=digest(source/'blind_shadow.json'),
        geometry_sha256=digest(geometry/'result.json'),sweep_log_sha256=digest(geometry/'all.log'),
        sweep_cases=len(log),samples_per_case=33,relative_corner_passes=sum(corners),anchor_stress_passes=sum(stress),
        phases={k:[a['with_background']['state'] for a in rows] for k,rows in saved['phases'].items()},
        closure_authorized=False,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','geometry','output'):p.add_argument(k,type=Path)
    a=p.parse_args();paths=[v.resolve() for v in (a.source,a.geometry,a.output)]
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in paths) and not paths[-1].exists(),'fresh private output required')
    r=audit(*paths[:-1]);atomic(paths[-1],r);print(r)
