"""Compare centroid drift with ambiguity under a fixed upright footprint and partial occlusion."""
import argparse
from hashlib import sha256
from math import tan
from pathlib import Path
from xml.etree import ElementTree as ET
import cv2
from cv_bridge import CvBridge
import numpy as np
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image,PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.serialization import deserialize_message
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region
from panda_manipulation.resumable_experiment import atomic
from audit_live_outside_pregrasp import ROOT,audit,require,digest,read
from approach_rgbd_observation import stamp


def shifts(full,partial):
    """Integer translations consistent with losing pixels, allowing one pixel of rasterization."""
    template=cv2.dilate(full,np.ones((3,3),np.uint8));y,x=np.nonzero(partial);ry,rx=np.nonzero(template)
    if not len(x) or not len(rx):raise ValueError('empty silhouette')
    dx=range(int(x.max()-rx.max()),int(x.min()-rx.min())+1)
    dy=range(int(y.max()-ry.max()),int(y.min()-ry.min())+1)
    if len(dx)*len(dy)>4096:raise ValueError('silhouette underdetermined')
    return [(u,v) for u in dx for v in dy if np.all(template[y-v,x-u])]


def center_intervals(xy,size=.05,slack=.0005):
    if len(xy)<8 or not np.isfinite(xy).all():return None
    low=xy.max(axis=0)-size/2-slack;high=xy.min(axis=0)+size/2+slack
    return (low,high) if np.all(low<=high) else None


def pixel_diagnostic(offsets,matrix):
    if not offsets:return dict(state='inconsistent',count=0)
    norms=[float(np.linalg.norm(matrix@d)) for d in offsets]
    half=max(float(np.linalg.norm(matrix@[u,v])) for u in (-.5,.5) for v in (-.5,.5))
    lower=max(0.,min(norms)-half);upper=max(norms)+half
    return dict(count=len(norms),half_pixel_diagonal_m=half,lower_m=lower,upper_m=upper,
                state='above' if lower>.002 else 'below' if upper<=.002 else 'ambiguous')


def unpack(folder,i,record):
    row=record['observation'];det=row['detection'];line=det['input_lineage']
    paths=[folder/f'{i}_{n}.cdr' for n in ('image','cluster')]
    require(all(digest(p)==record[n+'_cdr_sha256'] for p,n in zip(paths,('image','cluster'))),'sensor CDR changed')
    image,cloud=[deserialize_message(p.read_bytes(),t) for p,t in zip(paths,(Image,PointCloud2))]
    require(stamp(image)==line['rgb_stamp_ns'] and stamp(cloud)==line['points_stamp_ns'] and
            sha256(bytes(image.data)).hexdigest()==line['rgb_data_sha256'] and cloud.header.frame_id=='panda_link0' and
            image.header.frame_id==line['rgb_frame'],'input lineage differs')
    region,mask=largest_red_region(CvBridge().imgmsg_to_cv2(image,desired_encoding='bgr8'))
    require(region and [region.centroid_u,region.centroid_v]==det['pixel_centroid'] and region.area_px==det['segmentation_area_px'],
            'red region did not reproduce the live centroid')
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    filled=np.zeros_like(mask);cv2.drawContours(filled,[max(contours,key=cv2.contourArea)],0,255,-1)
    xyz=point_cloud2.read_points_numpy(cloud,field_names=['x','y','z'],skip_nans=True)
    require(len(xyz)==det['depth_points'] and xyz.shape==(len(xyz),3) and np.isfinite(xyz).all() and
            abs(np.median(xyz[:,2])-det['depth_surface_z_m'])<1e-6,'cluster differs from detector')
    top=xyz[abs(xyz[:,2]-det['depth_surface_z_m'])<=.001,:2].astype(float)
    return filled,top,det


def run(folder):
    audited=audit(folder);plan=read(folder/'plan.json')
    require(plan['observe_endpoint_sensors'] and audited['open_executed'],'expected open end sensor record')
    world=ET.parse(folder/'world.sdf').getroot().find("./world/model[@name='overhead_camera']")
    pose=[float(x) for x in world.findtext('pose').split()]
    camera=world.find("./link/sensor[@name='rgb_camera']/camera")
    f=.5*int(camera.findtext('image/width'))/tan(.5*float(camera.findtext('horizontal_fov')))
    rot=Rotation.from_euler('xyz',pose[3:]).as_matrix()@np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
    require(abs(rot[2,2]+1.)<1e-8,'comparison assumes downward camera')
    base_height=read(folder/'initial.json')['expected_geometry']['base_translation_world'][2]
    matrix=rot[:2,:2]*((pose[2]-base_height-.08)/f)
    reference=read(folder/'reference.json')
    sr=read(folder/'source_sensors/frames.json');require(len(sr)==1 and sr[0]['observation']==reference,'source frame differs')
    full,src_pts,src=unpack(folder/'source_sensors',0,sr[0]);src_int=center_intervals(src_pts)
    result=dict(source_sha256=audited['capture_sha256'],physical_trials_added=0,qualification=False,closure_authorized=False,
                assumptions='one-pixel-dilated silhouette can lose but not gain pixels; depth interval assumes upright target-only top points',
                source_top_points=len(src_pts),phases={})
    for phase,file in [('pregrasp','arrival_view'),('open','open_endpoint_view')]:
        dest=folder/(phase+'_sensors');records=read(dest/'frames.json');samples=read(folder/(file+'.json'))['samples']
        require(len(records)==3 and [v['observation'] for v in records]==samples,'frame association differs')
        rows=[]
        for i,v in enumerate(records):
            mask,points,det=unpack(dest,i,v);bounds=center_intervals(points)
            shift=matrix@(np.array(det['pixel_centroid'])-src['pixel_centroid'])
            actual=np.array(det['rgb_seed_base'][:2])-src['rgb_seed_base'][:2]
            require(np.linalg.norm(actual-shift)<.00002,'image-plane mapping inconsistent with measured seed change')
            possible=shifts(full,mask)
            combined=[];depth_box=None
            if src_int is not None and bounds is not None:
                lo=bounds[0]-src_int[1];hi=bounds[1]-src_int[0]
                depth_box=[lo.tolist(),hi.tolist()]
                for d in possible:
                    vxy=matrix@d
                    if np.all(vxy>=lo) and np.all(vxy<=hi):combined.append(d)
            injected={}
            if phase=='open' and i==0:
                for u,vv in ((4,0),(-4,0),(0,4),(0,-4)):
                    shifted=cv2.warpAffine(mask,np.array([[1.,0.,u],[0.,1.,vv]]),(mask.shape[1],mask.shape[0]),flags=cv2.INTER_NEAREST)
                    require(cv2.countNonZero(shifted)==cv2.countNonZero(mask),'shift cropped input')
                    fits=shifts(full,shifted)
                    require(set(fits)=={(a+u,b+vv) for a,b in possible},'translation equivariance failed')
                    injected[f'{u},{vv}']=pixel_diagnostic(fits,matrix)
            rows.append(dict(pixel_shift=(np.array(det['pixel_centroid'])-src['pixel_centroid']).tolist(),
                rgb_seed_change_m=actual.tolist(),surface_z_change_m=det['depth_surface_z_m']-src['depth_surface_z_m'],
                published_delta_m=samples[i]['delta_m'],area_ratio=samples[i]['area_ratio'],top_points=len(points),
                depth_displacement_box_m=depth_box,silhouette_integer_offsets=possible,combined_integer_offsets=combined,
                rgb_grid_with_half_pixel_allowance=pixel_diagnostic(possible,matrix),rgb_only_synthetic_shifts=injected,
                max_silhouette_delta_m=max((np.linalg.norm(matrix@d) for d in possible),default=None),
                max_combined_delta_m=max((np.linalg.norm(matrix@d) for d in combined),default=None)))
        result['phases'][phase]=rows
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();folder=a.run.resolve();out=a.output.resolve()
    require(folder.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(folder) and not out.exists(),'fresh private output required')
    result=run(folder);atomic(out,result)
    for name,rows in result['phases'].items():print(name,[(v['top_points'],len(v['silhouette_integer_offsets']),
         len(v['combined_integer_offsets']),v['max_combined_delta_m']) for v in rows])
