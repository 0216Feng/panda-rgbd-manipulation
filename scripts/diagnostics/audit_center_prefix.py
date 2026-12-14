"""Read-only contact geometry comparison; the finger midpoint is not a pressure center."""
import argparse
from collections import Counter
from pathlib import Path

from xml.etree import ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from audit_center_drift_axis import ROOT, capture, read, require, rotation, sha
from compare_center_contact_support import motion
from panda_manipulation import carry_contact_window
from panda_manipulation.carry_contact_prefix import Prefix,window
from panda_manipulation.resumable_experiment import atomic


def geometry(rows,watch):
    times=np.array([r['tf_ns'] for r in watch],dtype=np.int64)
    require(np.all(np.diff(times)>0) and all(r['tf_ns']==r['receipt']['ros_ns'] for r in watch),
            'unsynchronized pose feedback')
    ns=np.array([r[0] for r in rows],dtype=np.int64)
    require(times[0]<=ns.min()<=ns.max()<=times[-1],'pose extrapolation refused')
    sample=(ns-times[0])*1e-9
    t=(times-times[0])*1e-9
    positions=np.array([[r['receipt']['pose']['position'][k] for k in 'xyz'] for r in watch])
    center=np.array([np.interp(sample,t,positions[:,i]) for i in range(3)]).T
    orientation=Slerp(t,Rotation.concatenate([rotation(r['receipt']['pose']) for r in watch]))(sample)
    hand=Slerp(t,Rotation.concatenate([rotation(r['hand']) for r in watch]))(sample)
    counts=[Counter(),Counter()]; spans=[[],[]]; levers=[]; face=[]
    for i,(_,left,right) in enumerate(rows):
        mid=[]
        for side,pts in enumerate((left,right)):
            counts[side][len(pts)]+=1
            if not pts:continue
            p=np.asarray(pts)
            local=orientation[i].inv().apply(p-center[i])
            # Verified center fixture: left and right close onto opposite local Y faces.
            face.append(float(np.max(abs(local[:,1]-(-.025 if side==0 else .025)))))
            if np.any(np.abs(local[:,[0,2]])>[.026,.041]):raise ValueError('contact outside box face')
            spans[side].append(float(np.linalg.norm(p[:,None]-p[None,:],axis=2).max())*1000)
            mid.append(p.mean(axis=0))
        if len(mid)==2:
            axis=hand[i].apply([0,1,0])
            levers.append(float(np.dot(axis,np.cross(center[i]-np.mean(mid,axis=0),[0,0,-1]))*1000))
    require(face and max(face)<.001 and levers,'opposing face positions or bilateral midpoint unavailable')
    return dict(packets=len(rows),bilateral=len(levers),maximum_face_residual_mm=1000*max(face),
                point_counts=dict(zip(('left','right'),map(dict,counts),strict=True)),
                median_span_mm=[float(np.median(s)) for s in spans],
                unweighted_gravity_lever_mm_p10_p50_p90=np.percentile(levers,[10,50,90]).tolist())


def compare(historical,fresh,bound):
    require(sha(historical/'result.json')==read(bound)['result_sha256'],'historical input differs')
    report={}
    for key,folder in [('historical_failure',historical),('fresh',fresh)]:
        original=read(folder/'result.json')
        if key=='fresh' and not any(e.get('stage')=='ompl_to_pre_place' and e.get('loaded_transfer_watch')
                for e in original['pipeline_result']['arm_action_deadline_events']):
            require(original['final_state']=='FAILED' and original['strict_shutdown_verified'] is True,
                    'no monitored transfer without a clean failure')
            report[key]=dict(state='FAILED',result_sha256=sha(folder/'result.json'),matched=dict(
                available=False,reason='no monitored transfer'),reason=original['pipeline_result']['failure_reason'])
            continue
        result,event=capture(folder)
        samples=event['loaded_transfer_watch']['samples']
        config=read(folder/'experiment_config.json')
        require(config['world_sha256']==sha(folder/'world.sdf') and config['finger_contact_profile']=='flat_pad_v1',
                'world or contact model differs')
        target=ET.parse(folder/'world.sdf').find(".//model[@name='target_cube']/link")
        require(target is not None and target.find('inertial/pose') is None
                and target.find('collision/pose') is None and target.find('pose') is None
                and list(map(float,target.findtext('collision/geometry/box/size').split()))==[.05,.05,.08],
                'expected centered box collision and inertia')
        if key=='historical_failure':
            world=config['world_sha256']
            hi=samples[-1]['tf_ns']-samples[0]['tf_ns'];lo=hi-300_000_000
            f,=folder.glob('*/carry_contacts.json');raw=read(f)
            require(sha(f)==result['carry_contact_observer']['trace_sha256'] and
                    not carry_contact_window.readback_errors(raw,result['pipeline_result']),'raw contact replay failed')
            w,=[w for w in raw['windows'] if w['goal_uuid']==event['goal_uuid']]
            p=Prefix()
            for packet in w['packets']:p.observe(packet)
            value=p.report(result['pipeline_result'])
        else:
            require(config['world_sha256']==world,'center worlds differ')
            f,=folder.glob('*/carry_contact_prefix.json');value=read(f)
            require(read(f.with_name('summary.json'))['carry_contact_prefix_rows_sha256']==value['rows_sha256'],
                    'summary/prefix digest mismatch')
        record=dict(result_sha256=sha(folder/'result.json'),contact_file_sha256=sha(f),state=result['final_state'])
        intervals={'matched':(lo,hi)}
        if key=='fresh':intervals['early']=(250_000_000,550_000_000)
        for label,(a,b) in intervals.items():
            try:rows=window(value,event,a,b)
            except ValueError as exc:
                record[label]=dict(available=False,reason=str(exc));continue
            record[label]=dict(available=True,motion=motion(samples,a,b),geometry=geometry(rows,samples))
        report[key]=record
    return dict(policy='center_bilateral_geometry_v1',matched_interval_ns=[lo,hi],cases=report,
                qualification=False,measured_force=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('historical','fresh','manifest','output'):p.add_argument('--'+key,type=Path,required=True)
    args=p.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT/'artifacts/runs'):
        p.error('new local output required')
    result=compare(args.historical,args.fresh,args.manifest)
    atomic(args.output,result)
    print(result)
