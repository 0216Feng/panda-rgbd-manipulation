"""Offline absolute XY cell rejection using the known box, observed red, and visible table."""
import argparse
from itertools import product
from pathlib import Path
import cv2
import numpy as np
from endpoint_table_evidence import ROOT,read,digest,require,atomic,table_palette,table_pixels
from inspect_endpoint_sensors import unpack,center_intervals,CvBridge,Image,deserialize_message
from audit_silhouette_visibility import camera
from panda_manipulation.rgbd_target_pose_estimator import ray_plane_intersection

SIGNS=np.array(list(product((-1.,1.),repeat=3)))


def project(points,k,t,rotation):
    cam=(points-t)@rotation
    if np.any(cam[...,2]<=0):raise ValueError('box behind camera')
    pix=cam@k.T
    return pix[...,:2]/pix[...,2:]


def signed_planes(vertices):
    edges=np.roll(vertices,-1,axis=0)-vertices
    normal=np.column_stack((-edges[:,1],edges[:,0]))/np.linalg.norm(edges,axis=1)[:,None]
    intercept=np.einsum('ij,ij->i',normal,vertices)
    if np.min(vertices.mean(axis=0)@normal.T-intercept)<0:
        normal=-normal;intercept=-intercept
    return normal,intercept


def cells(mask,table,xy,z,k,t,rot):
    bounds=center_intervals(xy)
    if bounds is None:return dict(state='missing_depth_support')
    lo,hi=bounds;counts=np.maximum(1,np.ceil((hi-lo)/.00025).astype(int))
    if counts.prod()>4096:return dict(state='cell_budget_exceeded')
    dx=(hi-lo)/counts;half=np.r_[dx/2,.001]
    obj=SIGNS*np.array([.025,.025,.04])
    limits=np.array([[x,y,zz] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for zz in (z-.001,z+.001)])
    image_bounds=project(limits[:,None,:]+obj,k,t,rot).reshape(-1,2)
    uv0=np.floor(image_bounds.min(axis=0)-2).astype(int);uv1=np.ceil(image_bounds.max(axis=0)+2).astype(int)
    if np.any(uv0<0) or np.any(uv1>=np.array(mask.shape[::-1])):return dict(state='at_image_border')
    ring=table[uv0[1]:uv1[1]+1,uv0[0]:uv1[0]+1]
    bg=np.column_stack(np.nonzero(ring)[::-1])+uv0
    obs=cv2.convexHull(np.column_stack(np.nonzero(mask)[::-1]).astype(np.float32)).reshape(-1,2)
    feasible=[];rejected_red=0;rejected_table=0
    for i,j in np.ndindex(tuple(counts)):
        mid=lo+(np.array([i,j])+.5)*dx
        vertices=np.r_[mid,z]+obj
        uv=project(vertices,k,t,rot)
        extremes=project(vertices[None,:,:]+(SIGNS*half)[:,None,:],k,t,rot)
        # Fixed camera, positive depths: extrema bound the image of each translated vertex cell.
        margin=1.+np.linalg.norm(extremes-uv,axis=-1).max()
        hull=cv2.convexHull(uv.astype(np.float32)).reshape(-1,2).astype(float)
        normal,bias=signed_planes(hull)
        if np.min(obs@normal.T-bias)<-margin:rejected_red+=1;continue
        if len(bg) and np.any(np.min(bg@normal.T-bias,axis=1)>margin):rejected_table+=1;continue
        feasible.append(mid)
    report=dict(depth_points=len(xy),cells=int(counts.prod()),remaining=len(feasible),red_rejections=rejected_red,
                table_rejections=rejected_table,grid_step_xy_m=dx.tolist(),z_center_m=z,z_half_m=.001,
                raster_allowance_px=1.)
    if not feasible:return dict(**report,state='inconsistent')
    lower=np.min(feasible,axis=0)-dx/2;upper=np.max(feasible,axis=0)+dx/2
    return dict(**report,state='bounded',lower_xy_m=lower.tolist(),upper_xy_m=upper.tolist(),
                midpoint_xy_m=((lower+upper)/2).tolist(),half_width_xy_m=((upper-lower)/2).tolist())


def calibrated_frames(folder):
    path=ROOT/'artifacts/runs/rgb_projection_sweep_20261114/positive/sample_00.json'
    require(digest(path)==read(ROOT/'artifacts/baselines/silhouette_visibility_20261114/visibility_audit.json')['calibration_sha256'],'camera differs')
    k,t,rotation=camera(read(path));cal=read(path)['camera_info']
    def load(d,index,record):
        mask,top,det=unpack(d,index,record)
        msg=deserialize_message((d/f'{index}_image.cdr').read_bytes(),Image)
        require((msg.width,msg.height)==(cal['width'],cal['height']),'resolution differs')
        q=ray_plane_intersection(det['pixel_centroid'],k,t,rotation,det['input_lineage']['object_height_m'])
        bias=np.array([det['input_lineage']['rgb_x_bias_m'],det['input_lineage']['rgb_y_bias_m'],0])
        require(np.linalg.norm(np.array(q)+bias-det['rgb_seed_base'])<1e-6,'live ray does not match fixed calibration')
        return mask,top,det,CvBridge().imgmsg_to_cv2(msg,desired_encoding='bgr8')
    ref=folder/'source_sensors';rec,=read(ref/'frames.json');mask,_,_,im=load(ref,0,rec)
    palette=table_palette(im,mask)
    cache={}
    def bounds(d,idx,rec):
        mask,top,det,im=load(d,idx,rec);line=det['input_lineage'];key=(line['rgb_data_sha256'],line['points_data_sha256'])
        if key not in cache:cache[key]=cells(mask,table_pixels(im,palette),top,det['depth_surface_z_m']-.04,k,t,rotation)
        return dict(**cache[key],rgb_ns=line['rgb_stamp_ns'],image_cdr_sha256=rec['image_cdr_sha256'])
    return bounds,digest(path)


def run(folder):
    shadow=read(folder/'blind_shadow.json')
    require(shadow['capture_sha256']==digest(folder/'result.json') and shadow['shadow_only'],'relative contrast differs')
    bounds,cal=calibrated_frames(folder)
    report=dict(source_sha256=shadow['capture_sha256'],calibration_sha256=cal,closure_authorized=False,
                assumptions='upright known 50x50x80 mm opaque box; top samples are target; rigid camera and table palette; not a general accuracy certificate',cases={})
    for phase in ['reference',*shadow['phases']]:
        d=folder/'source_sensors' if phase=='reference' else folder/'open_sensors' if phase=='static' else (
            folder if phase=='displaced' else folder/phase)/'shifted_sensors'
        report['cases'][phase]=[bounds(d,i,r) for i,r in enumerate(read(d/'frames.json'))]
    truth=read(folder/'object_observer.json')['rows'];mount=np.array(read(folder/'initial.json')['expected_geometry']['base_translation_world'])
    for rows in report['cases'].values():
        for row in rows:
            pose=min(truth,key=lambda s:abs(s['ros_ns']-row['rgb_ns']))
            require(abs(pose['ros_ns']-row['rgb_ns'])<=50_000_000,'unmatched scoring pose')
            actual=np.array(list(pose['pose']['position'].values()))-mount
            if row['state']=='bounded':
                lower,upper=np.array(row['lower_xy_m']),np.array(row['upper_xy_m'])
                row['scored_truth_in_xy']=bool(np.all(actual[:2]>=lower) and np.all(actual[:2]<=upper))
                row['scored_midpoint_xy_error_m']=float(np.linalg.norm(actual[:2]-row['midpoint_xy_m']))
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();root=a.run.resolve();out=a.out.resolve()
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local output required')
    report=run(root);atomic(out,report)
    for phase,rows in report['cases'].items():
        r=rows[0];print(phase,r['state'],r.get('half_width_xy_m'),r.get('scored_truth_in_xy'),r.get('scored_midpoint_xy_error_m'))
