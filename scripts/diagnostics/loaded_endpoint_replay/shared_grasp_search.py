"""Paired pick/place IK with one object-relative grasp and two independent arm states."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3, pose_from_dict
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_clearance_guided_pick import BARRIERS, LINKS, box_distance, mesh_samples
from check_corrected_contact import checker
from check_grasp_pitch import check_sections, set_hand_preserving_box
from check_standoff import arm, checked_rows, digest, hand_goal, read, save_request
from run import solve


def grasp_goals(hand, pick, place, variables):
    """Upright box frames have parallel axes; the same local hand pose serves both."""
    angle, lateral, height = variables
    original = Rotation.from_quat(hand[3:])
    closing = original.as_matrix()[:,1]
    if abs(closing[2])>1e-7:
        raise ValueError('expected a horizontal closing axis')
    rotation = original * Rotation.from_rotvec([0,angle,0])
    offset = rotation.apply(original.inv().apply(hand[:3]-place))
    offset += np.array([-closing[1]*lateral,closing[0]*lateral,height])
    return [np.r_[center+offset,rotation.as_quat()] for center in (pick,place)]


def fit(fk, hand, centers, seeds, bounds, samples, boxes, movable):
    def obstacle_terms(q):
        values=[]
        for link,points in samples.items():
            m=np.asarray(fk.link_matrix(q,link)).reshape(3,4)
            world=points@m[:,:3].T+m[:,3]
            values.extend(max(0.,.010-box_distance(world,c,h).min()) for c,h in boxes)
        return values

    def residual(x):
        goals=grasp_goals(hand,*centers,x[14:] if movable else (0,0,0))
        return np.concatenate([np.r_[fk.residual(q,g),obstacle_terms(q)] for q,g in
                               zip((x[:7],x[7:14]),goals,strict=True)])

    low,high=(np.tile(b,2) for b in bounds)
    start=np.concatenate(seeds)
    if movable:
        span=np.array([np.deg2rad(30),.015,.015])
        low,high,start=np.r_[low,-span],np.r_[high,span],np.r_[start,[0.]*3]
    result=least_squares(residual,start,bounds=(low,high),max_nfev=100,ftol=1e-10,xtol=1e-10,gtol=1e-10)
    variables=result.x[14:].tolist() if movable else [0.]*3
    goals=grasp_goals(hand,*centers,variables)
    # Remove remaining pose bias without changing the shared grasp. FCL judges the polished states.
    exact=[solve(fk,g,q,*bounds) for g,q in zip(goals,(result.x[:7],result.x[7:14]),strict=True)]
    return goals,exact,dict(variables=variables,iterations=result.nfev,status=result.status,
                           optimized_joints=result.x[:14].tolist(),cost=result.cost)


def run(args):
    out=args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):raise ValueError('new local output required')
    archive=read(args.manifest)
    if digest(args.pick_history)!=archive['residual_replay_result_sha256']:raise ValueError('pick seed archive differs')
    history=read(args.pick_history)
    endpoints=args.cohort/'endpoints'
    prior=read(args.cohort/'pick/result.json')
    if (digest(args.cohort/'pick/result.json')!=archive['release_input_sha256'] or
            prior['source_sha256']!=digest(endpoints/'result.json') or
            digest(args.binary)!=history['checker_sha256'] or digest(args.parameters)!=prior['parameters_sha256']):
        raise ValueError('release source, checker or model differs')
    plan=read(endpoints/'plan.json')
    if digest(args.survey/'result.json')!=plan['capture_sha256']:raise ValueError('survey differs')
    survey=read(args.survey/'result.json')['pipeline_result']
    centers=[]; poses=[]
    for key in ('target_center','place_center'):
        p=survey['shared_grasp_contract'][key]
        if p['frame_id']!='panda_link0' or p['orientation']!=dict(x=0.,y=0.,z=0.,w=1.):raise ValueError('unexpected box pose')
        poses.append(pose_from_dict(p)); centers.append(np.array([p['position'][k] for k in 'xyz']))
    boxes=[]
    for name in BARRIERS:
        b,=[v for v in survey['start_scene_admission']['expected_geometry']['boxes'] if v['id']==name]
        boxes.append((np.asarray(b['pose_xyz']),np.asarray(b['size'])/2))
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    if digest(Path(endpoint_fk.__file__))!=history['fk_sha256']:raise ValueError('FK module differs')
    urdf=yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk=endpoint_fk.EndpointFk(urdf);model=ET.fromstring(urdf)
    domains=source_position_domains(urdf)
    bounds=tuple(np.asarray(domains[k]) for k in ('lower_bounds','upper_bounds'))
    samples={}
    for link in LINKS:
        mesh=Path(model.find(f"link[@name='{link}']/collision/geometry/mesh").get('filename').removeprefix('file://'))
        if digest(mesh)!=history['mesh_sha256'][link]:raise ValueError('collision mesh differs')
        samples[link]=np.vstack(mesh_samples(mesh))
    hashes=read(endpoints/'solver_rows.json')['collision_inputs_sha256']
    out.mkdir(); rows=[]
    for seed in history['rows']:
        if seed['method']!='face_guided':continue
        key=seed['release_ids'][0]; scene=f"scene-{key.split('-')[0]}.cdr"
        if any(digest(endpoints/n)!=hashes[n] for n in (key+'.cdr',scene)):raise ValueError('CDR identity differs')
        original=deserialize_message((endpoints/(key+'.cdr')).read_bytes(),Query.Request)
        for movable in (False,True):
            folder=out/str(len(rows));folder.mkdir()
            (folder/'scene-1.cdr').write_bytes((endpoints/scene).read_bytes())
            goals,answers,meta=fit(fk,np.array(hand_goal(original)),centers,(seed['joints'],arm(original)),bounds,samples,boxes,movable)
            row=dict(candidate=seed['candidate'],pitch=seed['pitch'],seed=seed['seed'],release_id=key,
                     movable=movable,proposal=meta,exact=answers,goals=[v.tolist() for v in goals],passed=False)
            rows.append(row)
            requests=[]
            for i,(goal,answer,pose) in enumerate(zip(goals,answers,poses,strict=True)):
                req=deepcopy(original)
                set_hand_preserving_box(req,PoseSpec('panda_link0',Vector3(*goal[:3]),Quaternion(*goal[3:])),pose)
                arm(req,answer['joints']);requests.append(req)
                row[f'request_{i}_sha256']=save_request(folder,str(i),req)
            if not np.allclose(hand_goal(requests[1])[:3],np.array(hand_goal(requests[0])[:3])+centers[1]-centers[0],atol=1e-10,rtol=0):
                raise ValueError('shared hand translation differs')
            if answers[0]['kinematic']:
                row['closure']=grade(checker(args.binary,args.parameters.resolve(),folder,['0 1'],'--closure-sweep','closure'))
            if answers[1]['kinematic']:
                row['loaded']=checked_rows(args.binary,args.parameters,folder,[('1',1)],'loaded')['1']
                if not row['loaded']['collision']:
                    row['release']=checked_rows(args.binary,args.parameters,folder,[('1',1)],'released',True)['1']
            release=row.get('release',{})
            if row.get('closure',{}).get('passed') and release.get('clearance_m') is not None and release['clearance_m']>=MIN_SUFFIX_CLEARANCE:
                row.update(check_sections(requests[0],fk,*bounds,folder,args.binary,args.parameters.resolve()))
                row['passed']=row['approach']['passed'] and row['lift']['passed']
            atomic(folder/'row.json',row)
            print(seed['pitch'],seed['seed'],movable,meta['variables'],row.get('closure',{}).get('reasons'),
                  release.get('clearance_m'),row['passed'],flush=True)
    atomic(out/'result.json',dict(rows=rows,pick_history_sha256=digest(args.pick_history),physical_trials=0,qualification=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('output','manifest','pick-history','cohort','survey','binary','parameters','fk-build'):
        parser.add_argument('--'+key,type=Path,required=True)
    run(parser.parse_args())
