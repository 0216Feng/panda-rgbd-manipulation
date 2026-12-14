"""Separate relative displacement from absolute centering and bilateral-contact feasibility."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path
import sys
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message,serialize_message
from sensor_msgs.msg import Image
from moveit_msgs.msg import PlanningScene
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from panda_manipulation.ik_consistency import source_position_domains,ARM
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.rgbd_target_pose_estimator import ray_plane_intersection
from inspect_endpoint_sensors import ROOT,digest,read,require,atomic,unpack
from audit_silhouette_visibility import visibility,camera
from audit_fresh_outside_chain import load_cdr
from audit_closure_sweep import grade
from check_corrected_contact import checker
from check_grasp_pitch import set_hand_preserving_box,assign_pose
from check_standoff import arm,save_request
from compare_center_pad_shift import local_step


def fused_bounds(top,side,frames,sides,capture):
    if not (top['source_sha256']==side['source_sha256']==capture and
            len(frames)==len(sides)==len(top['cases']['static'])==len(side['cases']['static'])==3):
        raise ValueError('mismatched capture or missing static sample')
    for stamps in ([f['rgb_stamp_ns'] for f in frames],[s['stamp_ns'] for s in sides]):
        if stamps!=sorted(set(stamps)):
            raise ValueError('repeated or out-of-order exposure')
    boxes=[]
    for t,s,f,b in zip(top['cases']['static'],side['cases']['static'],frames,sides,strict=True):
        if not (s['valid'] and t['state']=='bounded' and
                s['stamp_ns']==b['stamp_ns'] and s['sha256']==b['cdr_sha256'] and
                t['rgb_ns']==f['rgb_stamp_ns'] and t['image_cdr_sha256']==f['image_cdr_sha256'] and
                b['overhead_publication_ns']==f['publication_stamp_ns'] and
                abs(s['stamp_ns']-t['rgb_ns'])<=70_000_000 and abs(s['stamp_ns']-f['cloud_stamp_ns'])<=50_000_000):
            raise ValueError('invalid or unpaired spatial estimates')
        lo=np.r_[t['lower_xy_m'],t['z_center_m']-t['z_half_m']]
        hi=np.r_[t['upper_xy_m'],t['z_center_m']+t['z_half_m']]
        if not np.isfinite([s['lower_y_m'],s['upper_y_m']]).all():
            raise ValueError('invalid side bounds')
        lo[1]=max(lo[1],s['lower_y_m']);hi[1]=min(hi[1],s['upper_y_m'])
        if not np.isfinite([lo,hi]).all() or np.any(lo>=hi):
            raise ValueError('empty spatial intersection')
        boxes.append([lo,hi])
    return np.min(np.array(boxes)[:,0],axis=0),np.max(np.array(boxes)[:,1],axis=0)


def run(source,out,reference_stress=False,jaw_side=False):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (source,out)) and not out.exists(),'fresh local diagnostic required')
    score=read(source/'blind_shadow.json');raw=read(source/'result.json')
    require(score['capture_sha256']==digest(source/'result.json') and score['closure_authorized'] is False and
            raw['passed'] and raw['controller_goals']==2 and raw['open_execution']['observed_after_open'] is False
            and all(r['with_background']['state']=='below' for r in score['phases']['static'])
            and all(r['with_background']['state']=='above' for r in score['phases']['displaced']),'missing validated contrast')
    # This historical intrinsics/TF record is independently pinned, not a contemporaneous calibration.
    cal=ROOT/'artifacts/runs/rgb_projection_sweep_20261114/positive/sample_00.json'
    require(digest(cal)==read(ROOT/'artifacts/baselines/silhouette_visibility_20261114/visibility_audit.json')['calibration_sha256'],'camera calibration differs')
    k,t,r=camera(read(cal))
    refdir=source/'source_sensors';record,=read(refdir/'frames.json')
    _,_,det=unpack(refdir,0,record);im=deserialize_message((refdir/'0_image.cdr').read_bytes(),Image)
    image=CvBridge().imgmsg_to_cv2(im,desired_encoding='bgr8')
    require(image.shape[:2]==(480,640) and abs(r[2,2]+1)<1e-8,'unexpected overhead view')
    sensor_ref=read(source/'sensor_reference.json')
    require(record['observation']==sensor_ref,'absolute fit reference differs')
    rows=read(source/'open_sensor_view.json')['samples']
    for obs in [sensor_ref,*rows]:
        d=obs['detection'];line=d['input_lineage'];ray=ray_plane_intersection(d['pixel_centroid'],k,t,r,line['object_height_m'])
        require(np.linalg.norm(np.array(d['rgb_seed_base'])-np.array(ray)-[line['rgb_x_bias_m'],line['rgb_y_bias_m'],0.])<1e-6,
                'archived optical mapping differs from the live detector')
    dims=[.05,.05,.08]
    refpose=visibility(image,dims,k,t,r,det['depth_surface_z_m'])
    require(refpose['accepted'],'reference box silhouette incomplete')
    center=np.array(refpose['center_m']);h=rows[-1]['detection']['depth_surface_z_m']
    transform=r[:2,:2]@np.diag((t[2]-.08)/np.array([k[0,0],k[1,1]]))
    ds={tuple(d) for row in score['phases']['static'] for d in row['surviving_uv']}
    offsets=np.array([transform@d for d in sorted(ds)])
    delta=(offsets.min(axis=0)+offsets.max(axis=0))/2
    estimate=np.r_[center[:2]+delta,h-.04]
    if jaw_side:
        from absolute_endpoint_box import run as overhead_bounds
        from jaw_face_study import run as side_bounds
        require(not reference_stress,'use the legacy reference study separately')
        f=source/'open_sensors'
        lo,hi=fused_bounds(overhead_bounds(source),side_bounds(source),read(f/'frames.json'),
                           read(f/'side_frames.json'),score['capture_sha256'])
        estimate=(lo+hi)/2
    g=source/'generated';gen=read(g/'result.json');pick,_=gen['cases']['45']['local_pair'];case=g/'outside_45'
    base=load_cdr(case/(pick+'.cdr'))
    original=load_cdr(case/'scene-1.cdr',PlanningScene)
    mount=read(source/'initial.json')['expected_geometry']['base_translation_world']
    fk_dir=ROOT/'artifacts/runs/coupled_clearance_fk_20261118';lib,=fk_dir.glob('endpoint_fk*.so')
    binary=ROOT/'artifacts/runs/transfer_spline_offline_build_20261115/check_loaded_endpoint'
    require(digest(lib)==gen['fk_sha256'] and digest(binary)==gen['checker_sha256'],'checker or FK changed')
    sys.path.insert(0,str(fk_dir));import endpoint_fk
    params=g/'matched_params.yaml';urdf=yaml.safe_load(params.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk=endpoint_fk.EndpointFk(urdf);joint=rows[-1]['joint'];values=dict(zip(joint['names'],joint['positions'],strict=True))
    q=np.array([values[n] for n in ARM]);end=raw['open_execution']['final']['positions']
    require(all(abs(v-end[n])<=.001 for n,v in values.items()) and all(abs(values[n]-.04)<=.00005 for n in
            ('panda_finger_joint1','panda_finger_joint2')),'not the observed open stationary endpoint')
    nominal=np.array([gen['observed_target']['position'][n] for n in 'xyz'])
    desired=np.array(fk.pose(q));desired[:3]+=estimate-nominal
    dom=source_position_domains(urdf)
    corrected=local_step(fk,desired,q,np.array(dom['lower_bounds']),np.array(dom['upper_bounds']))
    require(corrected['kinematic'] and np.max(np.abs(np.array(corrected['joints'])-q))<.03,'bounded correction proposal failed')
    out.mkdir();report=dict(capture_sha256=score['capture_sha256'],shadow_sha256=digest(source/'blind_shadow.json'),
        calibration_sha256=digest(cal),reference_fit=refpose,arm_source='measured open endpoint',original_center_m=nominal.tolist(),
        proposed_center_m=estimate.tolist(),correction_m=(estimate-nominal).tolist(),cases={},physical_trials_added=0,closure_authorized=False)
    def probe(label,posture,xyz,orient=(0,0,0,1)):
        scene=deepcopy(original);obj,=[o for o in scene.world.collision_objects if o.id=='target_cube']
        require(list(obj.primitives[0].dimensions)==dims and [getattr(obj.pose.position,n) for n in 'xyz']==mount and
                obj.pose.orientation.w==1.,'unexpected source world pose')
        box=PoseSpec('panda_link0',Vector3(*map(float,xyz)),Quaternion(*map(float,orient)));assign_pose(obj.primitive_poses[0],box)
        i=len(report['cases']);(out/f'scene-{i}.cdr').write_bytes(serialize_message(scene))
        current=fk.pose(posture);hand=PoseSpec('panda_link0',Vector3(*current[:3]),Quaternion(*current[3:]))
        req=deepcopy(base);arm(req,posture);set_hand_preserving_box(req,hand,box);key=str(i);save_request(out,key,req)
        report['cases'][label]=dict(id=key,center_m=list(xyz),joints=list(posture))
    probe('as_planned',q,nominal);probe('current_visual',q,estimate);probe('corrected_visual',corrected['joints'],estimate)
    if jaw_side:
        report.update(lower_m=lo.tolist(),upper_m=hi.tolist(),jaw_mount_sha256=digest(source/'jaw_view_binding.json'))
        for i,point in enumerate(product(*zip(lo,estimate,hi))):
            probe(f'fused_grid_{i}',corrected['joints'],point)
    else:
        for n,(u,v) in enumerate(sorted(ds)):
            for m,(a,b) in enumerate(product((-.5,.5),repeat=2)):
                xy=center[:2]+transform@np.array([u+a,v+b])
                probe(f'corrected_corner_{n}_{m}',corrected['joints'],[*xy,estimate[2]])
    if reference_stress:
        validation=ROOT/'artifacts/baselines/silhouette_visibility_20261114/visibility_audit.json'
        heldout=read(validation)
        radius=max(s['offline_xy_error_m'] for case in heldout['scenes'].values() for s in case['samples'])
        require(len(heldout['scenes'])==4 and 0<radius<.002,'reference holdout scale differs')
        direction=Rotation.from_quat(desired[3:]).apply([0.,1.,0.])
        require(abs(direction[2])<.01,'closing axis not tangent to support')
        axis=direction[:2]/np.linalg.norm(direction[:2])
        corners=[(name,np.array(value['center_m'])) for name,value in report['cases'].items() if name.startswith('corrected_corner_')]
        for name,point in corners:
            for sign in (-1,1):
                shifted=point.copy();shifted[:2]+=sign*radius*axis
                probe(f'anchor_error_{name}_{sign}',corrected['joints'],shifted)
        report.update(reference_holdout_sha256=digest(validation),reference_sensitivity_radius_m=radius)
    # Freeze every vision-only input before reading ground truth for independent scoring.
    atomic(out/'visual_inputs.json',report)
    truth=read(source/'object_observer.json')
    t0=rows[-1]['detection']['input_lineage']['points_stamp_ns']
    measured=min(truth['rows'],key=lambda v:abs(v['ros_ns']-t0))
    require(abs(measured['ros_ns']-t0)<=50_000_000 and not truth['used_for_control'],'unbound object scoring sample')
    pose=measured['pose'];actual=np.array([pose['position'][n] for n in 'xyz'])-mount
    orient=[pose['orientation'][n] for n in 'xyzw']
    probe('current_oracle_score',q,actual,orient);probe('corrected_oracle_score',corrected['joints'],actual,orient)
    text=checker(binary,params,out,[v['id']+' '+v['id'] for v in report['cases'].values()],'--closure-sweep','all')
    for v in report['cases'].values():
        idx=v['id'];row=grade('\n'.join(s for s in text.splitlines() if s.startswith(f'GRASP {idx} ')),idx)
        v.update(passed=row['passed'],reasons=row['reasons'],first_contact_m=row['first_contact_m'],samples=len(row['samples']))
    report.update(visual_xyz_error_m=float(np.linalg.norm(actual-estimate)),original_xyz_error_m=float(np.linalg.norm(actual-nominal)),
                  corrected_corner_passes=sum(v['passed'] for n,v in report['cases'].items() if n.startswith('corrected_corner_')),
                  corrected_corners=sum(k.startswith('corrected_corner_') for k in report['cases']))
    if jaw_side:
        grid=[v for k,v in report['cases'].items() if k.startswith('fused_grid_')]
        report.update(fused_grid_passes=sum(v['passed'] for v in grid),fused_grid_cases=len(grid),
                      model_scope='sampled upright box translations; not a continuous proof or a motion check')
    else:
        report['source_of_half_pixel_envelope']='relative silhouette only; absolute reference calibration error excluded'
    if reference_stress:
        extra=[v for k,v in report['cases'].items() if k.startswith('anchor_error_')]
        report.update(anchor_error_passes=sum(v['passed'] for v in extra),anchor_error_cases=len(extra))
    atomic(out/'result.json',report);print(report['correction_m'],report['visual_xyz_error_m'],report['corrected_corner_passes'],report['corrected_corners'],
         {k:v['passed'] for k,v in report['cases'].items() if not k.startswith('corrected_corner_')})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--reference-stress',action='store_true',help='also perturb the reference along the finger closing axis by the prior holdout XY error scale')
    p.add_argument('--jaw-side',action='store_true',help='recompute paired raw measurements and sweep the absolute XYZ bounds')
    a=p.parse_args();run(a.source.resolve(),a.output.resolve(),a.reference_stress,a.jaw_side)
