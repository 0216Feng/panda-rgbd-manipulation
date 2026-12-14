"""Shadow-only displacement interval: visible table must not occupy the predicted box interior."""
import argparse
from math import dist,tan,radians
from pathlib import Path
from xml.etree import ElementTree as ET
import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from scipy.spatial.transform import Rotation
from inspect_endpoint_sensors import ROOT,audit,read,require,digest,atomic,unpack,shifts,pixel_diagnostic
from panda_manipulation.attachment_calibration import rotation_distance


def table_pixels(image,palette):
    return np.logical_or.reduce([np.max(np.abs(image.astype(np.int16)-c),axis=2)<=2 for c in palette])


def table_palette(image,mask):
    band=cv2.dilate(mask,np.ones((17,17),np.uint8))>cv2.dilate(mask,np.ones((5,5),np.uint8))
    colors,counts=np.unique(image[band],axis=0,return_counts=True)
    order=np.argsort(-counts)[:2];palette=colors[order].astype(np.int16)
    if len(palette)!=2 or any(n<.05*band.sum() for n in counts[order]) or any(g-max(b,r)<5 for b,g,r in palette):
        raise ValueError('no supported green-table palette in the reference annulus')
    if np.any(table_pixels(image,palette)&(cv2.erode(mask,np.ones((3,3),np.uint8))!=0)):
        raise ValueError('table palette also present inside reference object')
    return palette


def contrast(full,visible,table,matrix):
    candidates=shifts(full,visible);y,x=np.nonzero(cv2.erode(full,np.ones((3,3),np.uint8)))
    if len(x)<80 or full.shape!=table.shape or full.shape!=visible.shape:raise ValueError('invalid footprint or image shape')
    retained=[];rejected=[]
    for u,v in candidates:
        xx=x+u;yy=y+v
        if xx.min()<0 or yy.min()<0 or xx.max()>=full.shape[1] or yy.max()>=full.shape[0]:raise ValueError('cropped template')
        count=int(table[yy,xx].sum())
        if count:rejected.append(dict(uv=[u,v],background_conflicts=count))
        else:retained.append([u,v])
    return dict(silhouette_only=pixel_diagnostic(candidates,matrix),with_background=pixel_diagnostic(retained,matrix),
                surviving_uv=retained,removed=rejected,closure_authorized=False)


def run(folder):
    plan=read(folder/'plan.json');review=audit(folder)
    require(plan.get('observe_endpoint_sensors') and review['open_executed'],'missing actual open endpoint evidence')
    w=ET.parse(folder/'world.sdf').find("./world/model[@name='overhead_camera']")
    xyzrpy=list(map(float,w.findtext('pose').split()));cam=w.find("./link/sensor[@name='rgb_camera']/camera")
    f=int(cam.findtext('image/width'))/(2*tan(float(cam.findtext('horizontal_fov'))/2))
    rot=Rotation.from_euler('xyz',xyzrpy[3:]).as_matrix()@np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
    require(abs(rot[2,2]+1)<1e-8,'unsupported projection')
    base=read(folder/'initial.json')['expected_geometry']['base_translation_world'][2]
    matrix=rot[:2,:2]*((xyzrpy[2]-base-.08)/f)
    def frame(d,i,r):
        mask,_,det=unpack(d,i,r)
        msg=deserialize_message((d/f'{i}_image.cdr').read_bytes(),Image)
        return mask,CvBridge().imgmsg_to_cv2(msg,desired_encoding='bgr8'),det
    d=folder/'source_sensors';ref,=read(d/'frames.json');full,image,refdet=frame(d,0,ref)
    ref_file=folder/'sensor_reference.json' if (folder/'sensor_reference.json').exists() else folder/'reference.json'
    require(ref['observation']==read(ref_file),'reference changed')
    palette=table_palette(image,full)
    results={}
    phases=[('static',folder,'open','open_sensor_view' if (folder/'open_sensor_view.json').exists() else 'open_endpoint_view')]
    if plan.get('post_stop_shift'):phases.append(('displaced',folder,'shifted','shifted_endpoint_view'))
    if plan.get('cross_axis_control'):
        phases.extend((key,folder/key,'shifted','shifted_endpoint_view') for key in ('negative_x','positive_y','negative_y','restored'))
    for phase,base_dir,label,view in phases:
        d=base_dir/(label+'_sensors');records=read(d/'frames.json');observed=read(base_dir/(view+'.json'))
        require(observed['reference']==ref['observation'] and len(records)==len(observed['samples'])==3,'endpoint frames differ')
        for record,sample in zip(records,observed['samples']):
            require(all(sample[k]==v for k,v in record['observation'].items()),'endpoint sensor association differs')
        rows=[];seen_rgb=set();seen_depth=set()
        for i,r in enumerate(records):
            m,im,det=frame(d,i,r);line=det['input_lineage']
            measured=(np.array(det['rgb_seed_base'][:2])-refdet['rgb_seed_base'][:2])
            require(np.linalg.norm(measured-matrix@(np.array(det['pixel_centroid'])-refdet['pixel_centroid']))<.00002
                    and min(line['rgb_stamp_ns'],line['points_stamp_ns'])>observed['settled_ros_ns'],'projection, clock or phase differs')
            seen_rgb.add(line['rgb_stamp_ns']);seen_depth.add(line['points_stamp_ns'])
            legacy=dist(r['observation']['position_m'],ref['observation']['position_m'])
            require(abs(legacy-observed['samples'][i]['delta_m'])<1e-12,'legacy displacement differs')
            rows.append(dict(**contrast(full,m,table_pixels(im,palette),matrix),centroid_filtered_delta_m=legacy,
                             rgb_ns=line['rgb_stamp_ns'],points_ns=line['points_stamp_ns'],image_sha256=r['image_cdr_sha256']))
        require(len(seen_rgb)==len(seen_depth)==3,'duplicate frames')
        results[phase]=rows
    # Score only after every visual decision is made. These poses are not estimator inputs.
    observer=read(folder/'object_observer.json');truth=observer['rows']
    require(not observer['used_for_control'] and not observer['transport']['permanent_fault'],'invalid independent observer')
    def closest(ns):
        row=min(truth,key=lambda s:abs(s['ros_ns']-ns));require(abs(row['ros_ns']-ns)<=50_000_000,'no acquisition near selected image')
        return row['pose']
    reference=closest(ref['rgb_stamp_ns'])
    for phase,rows in results.items():
        for row in rows:
            p=closest(row['rgb_ns'])
            row['scored_displacement_m']=dist(reference['position'].values(),p['position'].values())
            row['scored_delta_m']=[p['position'][k]-reference['position'][k] for k in 'xyz']
    if plan.get('post_stop_shift'):
        req=read(folder/'shift_request.json');verified=read(folder/'shift_truth.json');gate=read(folder/'shift_dispatch_check.json')
        expected=dict(req['before']['pose']['position']);expected['x']+=.004
        op=read(folder/'result.json')['open_execution']
        require(req['desired']['position']==expected and req['desired']['orientation']==req['before']['pose']['orientation']
                and op['terminal_monotonic_s']<req['before']['steady_s']<gate['object']['steady_s']<=gate['monotonic_s']
                and 0<=gate['monotonic_s']-gate['object']['steady_s']<=.15 and 0<=gate['ros_ns']-gate['object']['ros_ns']<=150_000_000
                and 0<=gate['monotonic_s']-gate['joint']['received_monotonic_s']<=.15 and
                0<=gate['ros_ns']-gate['joint']['stamp_ns']<=150_000_000 and
                all(dist(expected.values(),s['pose']['position'].values())<=.0005 and rotation_distance(s['pose'],req['desired'])<=radians(1.)
                    for s in verified['samples']),'shift direction, orientation or post-I/O clocks differ')
        require(req['axis']=='world_x' and req['delta_m']==.004 and len(verified['samples'])==3 and
                not verified['used_for_control'] and all(s['ros_ns']>verified['after_ack_ros_ns'] for s in verified['samples']) and
                all(min(r['points_ns'],r['rgb_ns'])>verified['samples'][-1]['ros_ns'] for r in results['displaced']),
                'unverified moved-object control')
        require(all(r['scored_displacement_m']<=.0005 for r in results['static']) and
                all(.0035<=r['scored_displacement_m']<=.0045 for r in results['displaced']),'physical contrast not achieved')
        if plan.get('cross_axis_control'):
            from endpoint_shift_probe import OFFSETS
            last=max(r['points_ns'] for r in results['displaced'])
            for case in ('negative_x','positive_y','negative_y','restored'):
                d=folder/case;cmd=read(d/'shift_request.json');shots=read(d/'shift_truth.json');g=read(d/'shift_dispatch_check.json')
                dx,dy=OFFSETS[case];dxyz=np.array([dx,dy,0.])
                require(cmd['case']==case and cmd['origin']==req['before']['pose'] and cmd['offset_xy_m']==[dx,dy] and
                        dist(np.array(list(cmd['origin']['position'].values()))+dxyz,cmd['desired']['position'].values())<1e-12
                        and cmd['desired']['orientation']==req['desired']['orientation'] and
                        last<cmd['before']['ros_ns']<=g['object']['ros_ns']<=shots['after_ack_ros_ns']
                        and 0<=g['ros_ns']-g['joint']['stamp_ns']<=150_000_000 and 0<=g['ros_ns']-g['object']['ros_ns']<=150_000_000
                        and 0<=g['monotonic_s']-g['joint']['received_monotonic_s']<=.15 and 0<=g['monotonic_s']-g['object']['steady_s']<=.15
                        and len(shots['samples'])==3 and all(shots['after_ack_ros_ns']<s['ros_ns'] and
                            dist(cmd['desired']['position'].values(),s['pose']['position'].values())<=.0005 and
                            rotation_distance(cmd['desired'],s['pose'])<=radians(1.) for s in shots['samples'])
                        and all(min(r['rgb_ns'],r['points_ns'])>shots['samples'][-1]['ros_ns'] and
                                np.linalg.norm(np.array(r['scored_delta_m'])-dxyz)<=.0005 for r in results[case]),
                        'cross-axis physical control or capture differs: '+case)
                last=max(r['points_ns'] for r in results[case])
    return dict(commit=plan['commit'],capture_sha256=review['capture_sha256'],palette_bgr=palette.tolist(),phases=results,
                shadow_only=True,closure_authorized=False,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();folder=a.folder.resolve();out=a.out.resolve()
    require(folder.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(folder) and not out.exists(),'fresh private output required')
    result=run(folder);atomic(out,result)
    for k,rows in result['phases'].items():print(k,[(r['with_background'],r['scored_displacement_m']) for r in rows])
