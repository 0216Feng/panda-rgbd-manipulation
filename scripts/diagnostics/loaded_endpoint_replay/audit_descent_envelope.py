"""Cross-check a private enclosing-payload sweep against every full-grid timed descent verdict."""
import argparse
from itertools import product
from pathlib import Path
from shutil import copyfile
import sys
import time
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from panda_manipulation.ik_consistency import ARM
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query


def validate_grid(points,lower,upper):
    expected=np.array(list(product(*zip(lower,(lower+upper)/2,upper))))
    points=np.asarray(points)
    require(points.shape==expected.shape==(27,3) and np.isfinite(points).all() and
            np.allclose(points,expected,rtol=0,atol=1e-9),'incomplete or displaced translation family')


def run(root,binary,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local comparison only')
    source=root/'cruise_placement';full=read(source/'result.json');gen=root/'generated'
    require(full['source_sha256']==digest(root/'result.json') and full['all_checked'] and len(full['stages'])==7 and
            full['geometry_sha256']==digest(root/'refined_descent/result.json'),'missing full-grid reference')
    cfg=gen/'matched_params.yaml';params=yaml.safe_load(cfg.read_text())['payload_prediction_server']['ros__parameters']
    sys.path.insert(0,str(ROOT/'artifacts/runs/coupled_clearance_fk_20261118'));import endpoint_fk
    require(digest(Path(endpoint_fk.__file__))==read(gen/'result.json')['fk_sha256'],'FK differs')
    q=read(root/'contact_lift_preview.json')['measured_joints'];fk=endpoint_fk.EndpointFk(params['robot_description'])
    at=np.asarray(fk.pose([q[n] for n in ARM]));rot=Rotation.from_quat(at[3:])
    now=time.monotonic();out.mkdir();points=[];family=[]
    for i in range(27):
        f=source/f'stage_0/{i}.cdr';req=load_cdr(f);p=req.payload.pose
        require(list(req.payload.primitives[0].dimensions)==[.05,.05,.08] and
                (rot*Rotation.from_quat([getattr(p.orientation,k) for k in 'xyzw'])).magnitude()<1e-8 and
                all(getattr(req.payload.primitive_poses[0].position,k)==0. for k in 'xyz') and req.payload.primitive_poses[0].orientation.w==1.,
                'not an upright known box at closure')
        points.append(at[:3]+rot.apply([getattr(p.position,k) for k in 'xyz']))
        family.append(req.payload);copyfile(f,out/f'family-{i}.cdr')
    env=read(root/'close_candidate.json')['checked'];validate_grid(points,np.asarray(env['lower_m']),np.asarray(env['upper_m']))
    copyfile(gen/'outside_45/scene-1.cdr',out/'scene-0.cdr');schedule=[]
    for k,stage in enumerate(full['stages']):
        d=source/f'stage_{k}';require(stage['passes']==27 and stage['command_sha256']==digest(d/'command.cdr'),'unverified stage')
        copyfile(d/'13.cdr',out/f'{k}.cdr');copyfile(d/'command.cdr',out/f'{k}-spline.cdr');schedule.append(f'{k} 0')
    pre=time.monotonic();text=checker(binary,cfg,out,schedule,'--envelope-descent-spline','envelope');wall=time.monotonic()-now
    results=[]
    for k,stage in enumerate(full['stages']):
        d=source/f'stage_{k}';nominal=load_cdr(out/f'{k}.cdr')
        for i in range(27):
            item=load_cdr(d/f'{i}.cdr');require(item.payload==family[i],'reference family changed between stages')
            item.payload=nominal.payload
            require(item==nominal and digest(d/f'{i}-spline.cdr')==stage['command_sha256'],'reference changed more than payload offset')
        line,=[l for l in text.splitlines() if l.startswith(f'SPLINE {k} ')];v=line.split()
        gap=float(v[5]) if v[2]=='SAMPLED' and v[5]!='NA' else None
        matches=[l.split()[2:] for l in text.splitlines() if l.startswith(f'DESCENT_FK {k} ')]
        ok=(gap is not None and int(v[3])==2*stage['knots']-1 and int(v[4])==0 and gap>=.005 and
            len(matches)==1 and all(0<=float(x)<=1e-5 for x in matches[0]))
        grid_min=min(row['gap_m'] for row in stage['cases'])
        require(gap is None or gap<=grid_min+1e-7,'envelope gives optimistic distance')
        results.append(dict(stage=k,passed=ok,record=line,envelope_min_m=gap,grid_min_m=grid_min))
    report=dict(results=results,passed=sum(r['passed'] for r in results),preparation_s=pre-now,
                checker_and_preparation_s=wall,grid_identity_audit_s=time.monotonic()-now-wall,
                reference_sha256=digest(source/'result.json'),checker_sha256=digest(binary),positive_contacts_validated=False,
                online_budget_verified=False,controller_goals=0,qualification=False)
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','output'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in vars(a).values()))
