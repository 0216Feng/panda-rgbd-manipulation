"""Paired nominal endpoint and local path screen in a captured flat-pad center world."""
import argparse
from copy import deepcopy
from math import dist
from pathlib import Path
import sys

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.geometry import pose_from_dict
from panda_manipulation.grasp_standoff import adjust,readback_errors
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.shared_grasp_candidates import object_frame_candidates,shared_payload
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from check_grasp_pitch import check_sections,set_hand_preserving_box
from check_corrected_contact import checker
from check_standoff import arm,checked_rows,digest,hand_goal,object_pose,read,save_request
from audit_closure_sweep import grade
from run import endpoint_scene,serialize,solve
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from audit_center_pad_midpoint import proposed_offset
from replay_certified_carry_pair import ROOT,model_parameters,require,verify_source,frozen_benchmark_files


def same_pose(a,b):
    return (a.frame_id==b.frame_id and dist(a.position.as_dict().values(),b.position.as_dict().values())<1e-8
            and rotation_distance(a.as_dict(),b.as_dict())<1e-7)


def local_step(fk,goal,seed,low,high):
    """Correct a 1 mm waypoint in the plane orthogonal to the local IK null space."""
    goal=np.asarray(goal);seed=np.asarray(seed);rot=Rotation.from_quat(goal[3:])
    def residual(q):
        pose=np.asarray(fk.pose(q))
        return np.r_[pose[:3]-goal[:3],(rot.inv()*Rotation.from_quat(pose[3:])).as_rotvec()]
    h=1e-5
    jac=np.column_stack([(residual(seed+d)-residual(seed-d))/(2*h) for d in np.eye(7)*h])
    _,singular,vt=np.linalg.svd(jac,full_matrices=True)
    q=seed
    if singular[-1]>1e-5:
        q=least_squares(lambda x:np.r_[residual(x),vt[-1]@(x-seed)],seed,
                        bounds=(np.maximum(seed-.03,low),np.minimum(seed+.03,high)),
                        max_nfev=40,gtol=1e-12,ftol=1e-12,xtol=1e-12).x
    error=residual(q);p,r=map(float,(np.linalg.norm(error[:3]),np.linalg.norm(error[3:])))
    return dict(joints=q.tolist(),kinematic=bool(singular[-1]>1e-5 and p<=1e-5 and r<=1e-5),pos_m=p,rot_rad=r)


def compare(args):
    folder=args.capture.resolve();out=args.output.resolve()
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (folder,out)) and not out.exists(),'fresh local output required')
    hashes=read(ROOT/'artifacts/baselines/geometry_selector_peer_20261118/cohort.json')['evidence_sha256']
    prior=folder.parent/'pad_midpoint.json'
    require(digest(prior)==hashes['failed_early_contacts'] and read(prior)['source_sha256']==digest(folder/'result.json'),
            'expected frozen center drift case')
    cfg=read(folder/'experiment_config.json');task=read(folder/'result.json')['pipeline_result']
    verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
    admission=task['start_scene_admission'];replay_readback(admission)
    require(digest(folder/'world.sdf')==admission['world_sha256']==cfg['world_sha256']
            and cfg['finger_contact_profile']=='flat_pad_v1' and not readback_errors(task,True),'capture or standoff differs')
    params=model_parameters(admission,cfg);urdf=params['robot_description']
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    fk=endpoint_fk.EndpointFk(urdf)
    domains=source_position_domains(urdf)
    low,high=(np.asarray(domains[k]) for k in ('lower_bounds','upper_bounds'))
    contract=task['shared_grasp_contract']
    pick,place=[pose_from_dict(contract[k]) for k in ('target_center','place_center')]
    shared=shared_payload(pick,place,contract['task_geometry_policy'])
    name=task['selected_grasp_candidate_id']
    candidate,=[c for c in adjust(shared['candidates']) if c['candidate_id']==name]
    local,=[r[-1] for r in object_frame_candidates() if r[0]==name]
    offset=proposed_offset(urdf,local)
    require(shared['shared_grasp_contract']==contract and name=='shared_palm_v1_pitch-20_yaw00'
            and offset==read(prior)['model'] and candidate['tilted_grasp_standoff_m']==.004,'grasp profile differs')
    row,=[r for r in task['grasp_candidate_prevalidation_results'] if r['candidate_id']==name and r['feasible']]
    events=task['private_prediction_events']
    def event(seq):
        e=events[seq-1]
        require(e['sequence']==seq and not e['executed'] and not e['errors'] and e['fraction']==1.,'invalid nominal request')
        return e
    lift=event(row['loaded_path_checks'][0]['private_prediction_sequence'])
    retreat=event(row['loaded_path_checks'][-2]['private_prediction_sequence'])
    endpoint,=[e for e in row['place_endpoint_checks'] if e['endpoint_valid']]
    base,_=serialize(Query.Request,event(endpoint['private_prediction_sequence'])['request'])
    require(same_pose(object_pose(base),place) and lift['phase']=='ATTACHED_LIFT' and retreat['phase']=='RELEASED_CLEARANCE',
            'original place or seed stages differ')
    contact_seq=lift['source_scene_event_sequence']
    ready=task['payload_contact_events'][contact_seq-2]
    require(ready['phase']=='READY_WORLD' and ready['sequence']==contact_seq-1 and ready['apply_acknowledged']
            and not snapshot_errors(ready['expected'],ready['observed']),'observed world ownership differs')
    cdr=endpoint_scene(admission,ready['observed'])
    base.source_phase='READY_WORLD'
    seeds=[arm(serialize(Query.Request,e['request'])[0]) for e in (lift,retreat)]
    out.mkdir()
    parameters=out/'parameters.yaml'
    parameters.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    report=dict(policy='fixed_center_pad_midpoint_pair_v1',capture_sha256=digest(folder/'result.json'),
                world_sha256=cfg['world_sha256'],urdf_sha256=admission['robot_description_sha256'],
                checker_sha256=digest(args.binary),fk_sha256=digest(Path(endpoint_fk.__file__)),matched_seeds=[q.tolist() for q in seeds],
                section_solver='local_null_plane' if args.local_sections else 'original_free_ik',
                cases={},nominal_approach_mm=80,nominal_lift_mm=120,physical_trials_added=0,qualification=False)
    for key,shift in [('original',[0.,0.,0.]),('centered',offset['hand_shift_base_mm'])]:
        case=out/key;case.mkdir();(case/'scene-1.cdr').write_bytes(cdr)
        record=dict(shift_base_mm=shift,eligible=False);report['cases'][key]=record
        for ident,pose_key,obj,seed in zip(('0','3'),('grasp_pose','place_pose'),(pick,place),seeds,strict=True):
            req=deepcopy(base)
            hand=pose_from_dict(candidate[pose_key]).translated(*(v/1000 for v in shift))
            set_hand_preserving_box(req,hand,obj)
            if ident=='0':attachment=deepcopy(req.payload.pose)
            else:
                from check_standoff import spec
                require(same_pose(spec(req.payload.pose),spec(attachment)),'nonrigid pick/place change')
            answer=solve(fk,hand_goal(req),seed,low,high)
            row_result=dict(ik=answer['kinematic'],pos_error_m=answer['pos_m'],rot_error_rad=answer['rot_rad'])
            record[pose_key]=row_result
            if not answer['kinematic']:continue
            arm(req,answer['joints']);row_result['request_sha256']=save_request(case,ident,req)
            if ident=='0':
                closure=grade(checker(args.binary,parameters,case,['0 1'],'--closure-sweep','closure'))
                row_result['closure']=closure
                if closure['passed']:
                    sections=check_sections(req,fk,low,high,case,args.binary,parameters,lift_mm=120,
                                            solver=local_step if args.local_sections else solve)
                    row_result.update({k:{kk:vv for kk,vv in v.items() if kk!='requests'} for k,v in sections.items()})
            else:
                loaded=checked_rows(args.binary,parameters,case,[(ident,1)],'loaded')[ident]
                row_result['loaded']=loaded
                if not loaded['collision']:
                    release=checked_rows(args.binary,parameters,case,[(ident,1)],'release',True)[ident]
                    require(dist(release['center_m'],place.position.as_dict().values())<=2e-5,'released center moved')
                    row_result['release']=release
        g=record['grasp_pose'];r=record['place_pose'].get('release',{})
        record['eligible']=all(g.get(k,{}).get('passed',False) for k in ('closure','approach','lift')) and (
            not r.get('collision',True) and r['clearance_m']>=MIN_SUFFIX_CLEARANCE)
        atomic(case/'verdict.json',record)
        print(key,record['eligible'],g['ik'],g.get('closure',{}).get('reasons'),r,flush=True)
    atomic(out/'result.json',report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('capture','fk-build','binary','output'):p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--local-sections',action='store_true')
    compare(p.parse_args())
