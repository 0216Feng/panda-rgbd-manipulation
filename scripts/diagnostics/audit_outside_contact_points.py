"""Audit Gripper contact points against the registered box and independent pose receipts."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from panda_manipulation.physical_pose_trace import trace_errors
from panda_manipulation.probe_contacts import TOPIC,FINGERS


def read(p):return json.loads(p.read_text())


def audit(run):
    folder=run/'python';path=folder/'validator_probe_contacts.json';pose_path=folder/'validator_physical_pose_trace.json'
    trace=read(path);poses=read(pose_path);result=read(folder/'result.json');task=result['pipeline_result']
    world=folder/'world.sdf';world_hash=sha256(world.read_bytes()).hexdigest()
    cfg=read(folder/'experiment_config.json')
    if (not cfg['observe_probe_contacts'] or not result['strict_shutdown_verified'] or
            cfg['world_sha256']!=world_hash or task['outside_branch_receipt']['world_sha256']!=world_hash or
            trace['policy']!='passive_probe_contact_positions_v1' or trace['side_order']!=list(FINGERS) or
            trace['source']!=TOPIC or trace['used_for_control'] or trace['capacity_drops'] or trace['invalid'] or
            trace['received']!=len(trace['samples'])+trace['decimated'] or trace_errors(poses)):
        raise ValueError('capture or scene binding differs')
    link=ET.parse(world).find(".//model[@name='target_cube']/link")
    if (list(map(float,link.findtext('collision/geometry/box/size').split()))!=[.05,.05,.08] or
            any(link.find(k) is not None for k in ('pose','collision/pose','inertial/pose'))):
        raise ValueError('box or center of mass differs')
    events={e['stage']:e for e in task['arm_action_deadline_events']}
    probe=events.get('cartesian_grasp_probe')
    if not probe:raise ValueError('no dispatched probe; no contact comparison')
    times=np.array([s['receipt_steady_ns']*1e-9 for s in poses['samples']])
    pos=np.array([s['position'] for s in poses['samples']])
    rotations=Rotation.from_quat([s['quaternion'] for s in poses['samples']])
    interpolate=Slerp(times,rotations)
    ranges={'closed_before_probe':(probe['sent_monotonic_s']-.4,probe['sent_monotonic_s']),
            'probe':(probe['sent_monotonic_s'],probe['terminal_monotonic_s'])}
    if task['payload_settling_events']:
        hold=task['payload_settling_events'][-1];ranges['hold']=(hold['started_monotonic_s'],hold['completed_monotonic_s'])
    by_stage={}
    for stage,(start,end) in ranges.items():
        selected=[s for s in trace['samples'] if start<=s['receipt_ns']*1e-9<=end]
        seen=set();metrics=[];bilateral=0;bracketed=0;angles=[]
        for s in selected:
            if s['source_ns']<=0 or s['source_ns'] in seen:continue
            seen.add(s['source_ns'])
            if not all(s['points']):continue
            bilateral+=1;t=s['receipt_ns']*1e-9
            i=times.searchsorted(t)
            if i==0 or i==len(times) or times[i]-times[i-1]>.15:continue
            bracketed+=1;f=(t-times[i-1])/(times[i]-times[i-1])
            origin=(1-f)*pos[i-1]+f*pos[i];r=interpolate(t)
            local=[r.inv().apply(np.array(points)-origin) for points in s['points']]
            # Check the world-coordinate interpretation against the registered opposite Y faces.
            err=max(np.max(np.abs(np.abs(p[:,1])-.025)) for p in local)
            if (err>.003 or local[0][:,1].mean()*local[1][:,1].mean()>=0 or
                    any(np.max(abs(p[:,0]))>.028 or np.max(abs(p[:,2]))>.043 for p in local)):continue
            centers=np.array([p.mean(axis=0) for p in local]);offset=centers.mean(axis=0)
            metrics.append([*offset,*r.apply(offset),err,*centers[0],*centers[1]])
            angles.append(float(np.rad2deg((r*rotations[0].inv()).magnitude())))
        summary=dict(retained=len(selected),distinct_source_stamps=len(seen),bilateral=bilateral,bracketed=bracketed,
                     box_consistent=len(metrics))
        if metrics:
            m=np.median(metrics,axis=0)*1000
            summary.update(median_local_midpoint_mm=m[:3].tolist(),median_world_midpoint_minus_center_mm=m[3:6].tolist(),
                median_max_face_error_mm=float(m[6]),median_local_finger_centroids_mm=[m[7:10].tolist(),m[10:13].tolist()],
                first_last_rotation_deg=[angles[0],angles[-1]])
        by_stage[stage]=summary
    return dict(source_commit=cfg['source_commit'],world_sha256=world_hash,snapshot_id=task['controlled_target_snapshot']['snapshot_id'],
        raw_sha256={p.name:sha256(p.read_bytes()).hexdigest() for p in (path,pose_path,folder/'result.json')},
        selected=task['selected_grasp_candidate_id'],source_frames=sorted({s['source_frame'] for s in trace['samples']}),
        final_state=result['final_state'],failure=task['failure_reason'],stages=by_stage,
        steps=[r for r in task['steps'] if r['step'] in ('physical_grasp_check','payload_grasp_calibration','return_home')],
        scope='independent receipt interpolation; unweighted geometry on opposite box faces, not a force or torque measurement',
        qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();report=audit(a.run)
    with a.output.open('x') as out:json.dump(report,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps(report['stages']))
