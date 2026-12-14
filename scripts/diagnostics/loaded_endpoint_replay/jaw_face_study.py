"""Observation-only metric closing coordinate from a side face and a fixed in-frame plane."""
import argparse
from hashlib import sha256
from math import dist
from pathlib import Path
import zlib
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from approach_rgbd_observation import stamp
from endpoint_table_evidence import run as overhead_review
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic
from panda_manipulation.planning_world import collision_world_scene

ANCHOR_STRESS=.00075  # Above the historical 0.7273 mm holdout scale; not an accuracy guarantee.


def patch(points,center,width):
    keep=(np.abs(points[:,0]-center[0])<=width[0]) & (np.abs(points[:,2]-center[2])<=width[1]) & (np.abs(points[:,1]-center[1])<=.012)
    p=points[keep]
    if len(p)<20:return None
    # Retain only a dominant thin plane; never choose the mode closest to the target estimate.
    median=np.median(p[:,1]);inliers=p[np.abs(p[:,1]-median)<=.001]
    if len(inliers)<max(20,.8*len(p)):return None
    return inliers


def plane(p,min_span):
    if len(p)<8 or np.any(np.ptp(p[:,[0,2]],axis=0)<min_span):return None
    origin=p.mean(axis=0);_,s,v=np.linalg.svd(p-origin,full_matrices=False)
    n=v[-1]*np.sign(v[-1,1])
    if s[1]/np.sqrt(len(p))<.002 or n[1]<.999 or np.max(np.abs((p-origin)@n))>.0005:return None
    return origin,n


def measure(red,green,seed,obstacle):
    ref=np.asarray(obstacle['pose_xyz'],float).copy();ref[1]+=obstacle['size'][1]/2.
    fixed=patch(green,ref,[.045,.10])
    obj=patch(red,np.asarray(seed)+[0,.025,0],[.016,.025])
    if fixed is None or obj is None:return dict(valid=False,reason='missing dominant plane',fixture=0 if fixed is None else len(fixed),
                                               object=0 if obj is None else len(obj))
    target=plane(obj,[.012,.014])
    if target is None:return dict(valid=False,reason='red face lacks two-dimensional support')
    mids=np.median(fixed[:,[0,2]],axis=0)
    groups=[fixed]+[fixed[((fixed[:,0]>=mids[0])==u)&((fixed[:,2]>=mids[1])==v)] for u in (False,True) for v in (False,True)]
    estimates=[]
    for group in groups:
        cal=plane(group,[.014,.024])
        if cal is None:return dict(valid=False,reason='fixture plane quadrant lacks support',counts=[len(g) for g in groups])
        origin,normal=cal
        if abs((origin-ref)@normal)>.002 or target[1]@normal<.999:
            return dict(valid=False,reason='mounted fixture or target face disagrees')
        estimates.extend((ref[1]+(obj-origin)@normal-.025).tolist())
    low=min(estimates)-ANCHOR_STRESS;high=max(estimates)+ANCHOR_STRESS
    return dict(valid=True,lower_y_m=low,upper_y_m=high,center_y_m=(low+high)/2,
                half_width_m=(high-low)/2,fixture_quadrants=[len(g) for g in groups[1:]],target_count=len(obj),
                empirical_reserve_m=ANCHOR_STRESS)


def face_from_cloud(msg,mount,seed,obstacle):
    packed,=[f.name for f in msg.fields if f.name in ('rgba','rgb')]
    raw=point_cloud2.read_points(msg,field_names=['x','y','z',packed],skip_nans=False)
    color=np.asarray(raw[packed]).view(np.uint32);r,g,b=(color>>16)&255,(color>>8)&255,color&255
    xyz=np.column_stack([raw[k] for k in 'xyz'])
    def base(mask):return xyz[mask & np.isfinite(xyz).all(axis=1)]@np.array(mount['camera_to_base_rotation']).T+mount['camera_origin_base_m']
    return measure(base((r>75)&(r>1.45*g)&(r>1.45*b)),base((g>65)&(g>1.45*r)&(g>1.45*b)),seed,obstacle)


def run(root):
    overhead=overhead_review(root)
    plan=read(root/'plan.json');mount=read(root/'jaw_view_binding.json')
    require(plan['jaw_side_observer'] and plan['cross_axis_control'] and mount['profile']=='jaw_side' and not mount['used_for_control']
            and digest(root/'world.sdf')==plan['world_sha256']==mount['derived_sha256']
            and digest(root/'base_world.sdf')==mount['source_sha256'],'side camera/world binding differs')
    xacro=ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro'
    geom=collision_world_scene(root/'world.sdf',xacro)
    require(geom==collision_world_scene(root/'base_world.sdf',xacro)==read(root/'initial.json')['expected_geometry'],'collision world changed')
    obstacle,=[b for b in geom['boxes'] if b['id']=='obstacle_block']
    seed=read(root/'sensor_reference.json')['position_m'];cases={}
    for stage in ('source','static','displaced','negative_x','positive_y','negative_y','restored'):
        folder=root/'source_sensors' if stage=='source' else root/'open_sensors' if stage=='static' else (
            root if stage=='displaced' else root/stage)/'shifted_sensors'
        rows=[];cache=set()
        for side,main in zip(read(folder/'side_frames.json'),read(folder/'frames.json'),strict=True):
            path=folder/(str(side['index'])+'_side.cdr.zlib')
            require(digest(path)==side['compressed_sha256'],'side capture changed')
            data=zlib.decompress(path.read_bytes());require(sha256(data).hexdigest()==side['cdr_sha256'],'side CDR differs')
            msg=deserialize_message(data,PointCloud2);ss=stamp(msg)
            require(ss==side['stamp_ns'] and ss not in cache and msg.header.frame_id==mount['frame'] and
                    abs(ss-main['rgb_stamp_ns'])<=70_000_000 and abs(ss-main['cloud_stamp_ns'])<=50_000_000 and
                    side['overhead_publication_ns']==main['publication_stamp_ns'],'unpaired side view')
            cache.add(ss)
            rows.append(dict(**face_from_cloud(msg,mount,seed,obstacle),stamp_ns=ss,sha256=side['cdr_sha256']))
        cases[stage]=rows
    # Truth is used only after all estimates are computed; never refit on a scored phase.
    truth=read(root/'object_observer.json')['rows']
    for stage,rows in cases.items():
        for row in rows:
            obs=min(truth,key=lambda s:abs(row['stamp_ns']-s['ros_ns']))
            require(abs(row['stamp_ns']-obs['ros_ns'])<=50_000_000,'missing independent score')
            y=obs['pose']['position']['y']-geom['base_translation_world'][1]
            row['scored_y_m']=y
            if row['valid']:row.update(contains_truth=row['lower_y_m']<=y<=row['upper_y_m'],y_error_m=row['center_y_m']-y)
    return dict(cases=cases,source_sha256=overhead['capture_sha256'],mount_sha256=digest(root/'jaw_view_binding.json'),
                shadow_only=True,closure_authorized=False,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();root=a.root.resolve();out=a.out.resolve();require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local output required')
    result=run(root);atomic(out,result)
    for k,rows in result['cases'].items():print(k,rows[0],flush=True)
