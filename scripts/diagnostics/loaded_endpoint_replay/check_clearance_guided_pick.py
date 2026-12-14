"""Bounded proposal comparison for grasps with verified fixed-goal release states."""
import argparse
from copy import deepcopy
from itertools import product
from math import dist
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.ik_consistency import ARM, source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import check_sections
from check_standoff import arm, digest, hand_goal, object_pose, read, save_request
from run import solve


LINKS = ('panda_link4','panda_link5','panda_link6')
BARRIERS = ('obstacle_block','static_auxiliary_obstacle')


def mesh_samples(path):
    raw=path.read_bytes()
    count=int.from_bytes(raw[80:84],'little')
    if not 0<count<=100000 or len(raw)!=84+50*count:raise ValueError('expected bounded binary STL')
    dtype=np.dtype([('normal','<f4',3),('points','<f4',(3,3)),('attribute','<u2')])
    triangles=np.frombuffer(raw,offset=84,count=count,dtype=dtype)['points'].astype(float)
    points=triangles.reshape(-1,3)
    if not np.isfinite(points).all():raise ValueError('nonfinite mesh')
    directions=np.array([v for v in product((-1,0,1),repeat=3) if any(v)])
    extreme=np.unique(points[np.argmax(points@directions.T,axis=0)],axis=0)
    support=np.vstack([extreme,(extreme+points.mean(axis=0))/2.,points.mean(axis=0)])
    interior=np.vstack([triangles.mean(axis=1), ((triangles+np.roll(triangles,1,axis=1))/2.).reshape(-1,3)])
    return support,np.unique(interior,axis=0)


def box_distance(points,center,half):
    offset=np.abs(points-center)-half
    return np.linalg.norm(np.maximum(offset,0.),axis=1)+np.minimum(offset.max(axis=1),0.)


def clearance_solve(fk,goal,seed,bounds,meshes,boxes,faces):
    def residual(q):
        parts=[fk.residual(q,goal)]
        for link,(samples,interior) in meshes.items():
            frame=np.asarray(fk.link_matrix(q,link)).reshape(3,4)
            xyz=samples@frame[:,:3].T+frame[:,3]
            if faces:surface=interior@frame[:,:3].T+frame[:,3]
            for center,half in boxes:
                parts.append(np.maximum(.010-box_distance(xyz,center,half),0.))
                if faces:parts.append([max(0.,.010-box_distance(surface,center,half).min())])
        return np.concatenate(parts)
    result=least_squares(residual,seed,bounds=bounds,method='trf',max_nfev=100,ftol=1e-10,xtol=1e-10,gtol=1e-10)
    delta=fk.residual(result.x,goal)
    pos,rot=(float(np.linalg.norm(values)) for values in (delta[:3],delta[3:]))
    return dict(joints=result.x.tolist(),nfev=result.nfev,solver_status=result.status,
                pos_m=pos,rot_rad=rot,kinematic=max(pos,rot)<=1e-5)


def run(args):
    out=args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):raise ValueError('local runs directory required')
    prior=read(args.prior/'pick/result.json')
    manifest=read(args.manifest)
    endpoints=args.prior/'endpoints'
    if (digest(args.prior/'pick/result.json')!=manifest['pick_result_sha256']
            or digest(endpoints/'result.json')!=manifest['endpoint_result_sha256']
            or digest(args.survey/'result.json')!=manifest['capture_sha256']
            or digest(args.parameters)!=prior['parameters_sha256'] or digest(args.binary)!=prior['checker_sha256']):
        raise ValueError('input identity differs')
    survey=read(args.survey/'result.json')['pipeline_result']
    geometry=survey['start_scene_admission']['expected_geometry']
    boxes=[]
    for name in BARRIERS:
        box,=[b for b in geometry['boxes'] if b['id']==name]
        boxes.append((np.asarray(box['pose_xyz']),np.asarray(box['size'])/2.))
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    urdf=yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk=endpoint_fk.EndpointFk(urdf)
    model=ET.fromstring(urdf)
    domains=source_position_domains(urdf)
    bounds=tuple(np.array(domains[key]) for key in ('lower_bounds','upper_bounds'))
    meshes,hashes={},{}
    for link in LINKS:
        collision,=model.findall(f"link[@name='{link}']/collision")
        mesh=collision.find('geometry/mesh')
        if collision.find('origin') is not None or 'scale' in mesh.attrib or not mesh.attrib['filename'].startswith('file:///'):
            raise ValueError('unhandled collision mesh transform')
        path=Path(mesh.attrib['filename'].removeprefix('file://'))
        meshes[link],hashes[link]=mesh_samples(path),digest(path)
    target,place=(survey['shared_grasp_contract'][k] for k in ('target_center','place_center'))
    if target['orientation']!=place['orientation']:raise ValueError('object rotations differ')
    out.mkdir()
    accepted={}
    for row in read(endpoints/'result.json')['eligible']:
        key=row['id']; release=prior['released'][key]
        if not release['collision'] and release['clearance_m']>=MIN_SUFFIX_CLEARANCE:
            accepted.setdefault((row['candidate'],row['added_hand_pitch_deg']),[]).append(key)
    inputs=read(endpoints/'solver_rows.json')['collision_inputs_sha256']
    rows=[]
    for (face,pitch),keys in accepted.items():
        key=keys[0];scene='scene-'+key.split('-')[0]+'.cdr'
        if any(digest(endpoints/name)!=inputs[name] for name in (key+'.cdr',scene)):raise ValueError('endpoint bytes differ')
        original=deserialize_message((endpoints/(key+'.cdr')).read_bytes(),Query.Request)
        for axis in 'xyz':
            p=original.waypoints[0].position
            setattr(p,axis,getattr(p,axis)+target['position'][axis]-place['position'][axis])
        box=object_pose(original).as_dict()
        if dist(tuple(box['position'].values()),tuple(target['position'][a] for a in 'xyz'))>1e-8 or rotation_distance(box,target)>1e-7:
            raise ValueError('pick goal changed the observed workpiece')
        source,=[r for r in survey['endpoint_survey_reports'] if r['candidate_id']==face]
        for slot,trial in enumerate(source['attempts']):
            raw=survey['private_prediction_events'][trial['private_prediction_sequence']-1]['request']['start_state']['joint_state']
            q=dict(zip(raw['name'],raw['position'],strict=True)); seed=np.array([q[n] for n in ARM])
            for method in ('pose_only','clearance_guided','face_guided'):
                req=deepcopy(original);goal=hand_goal(req)
                answer=(solve(fk,goal,seed,*bounds) if method=='pose_only' else clearance_solve(
                    fk,goal,seed,bounds,meshes,boxes,method=='face_guided'))
                row=dict(method=method,candidate=face,pitch=pitch,seed=slot,release_ids=keys,ik=bool(answer['kinematic']),
                         **{k:answer[k] for k in ('nfev','joints','pos_m','rot_rad','solver_status')})
                rows.append(row)
                if not row['ik']:continue
                folder=out/f'{len(rows):02d}';folder.mkdir()
                (folder/'scene-1.cdr').write_bytes((endpoints/scene).read_bytes())
                arm(req,answer['joints']);row['request_sha256']=save_request(folder,'0',req)
                row['closure']=grade(checker(args.binary,args.parameters.resolve(),folder,['0 1'],'--closure-sweep','closure'))
                if row['closure']['passed']:
                    row.update(check_sections(req,fk,*bounds,folder,args.binary,args.parameters.resolve()))
    atomic(out/'result.json',dict(policy='release_admitted_clearance_guided_pick_v1',mesh_sha256=hashes,
        input_sha256=manifest['pick_result_sha256'],checker_sha256=digest(args.binary),fk_sha256=digest(Path(endpoint_fk.__file__)),
        qualified=False,physical_tasks=0,rows=rows))
    for row in rows:print(row['method'],row['pitch'],row['seed'],row['ik'],(row.get('closure') or {}).get('reasons'),
        [(s,row[s]['passed']) for s in ('approach','lift') if s in row])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ('output','prior','manifest','survey','parameters','binary','fk-build'):
        parser.add_argument('--'+arg,required=True,type=Path)
    run(parser.parse_args())
