"""Within one carry, compare equal observed intervals of post-lift holding and motion."""
import argparse
import csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from audit_center_prefix import capture
from audit_ranked_pregrasp_pair import ROOT,require,sha
from panda_manipulation.resumable_experiment import atomic


def observed(rows):
    valid=[]
    for row in rows:
        if row['rotation_status']!='valid':continue
        stamp=int(row['rotation_pose_receipt_ros_ns'])
        require(int(row['rotation_tf_returned_ros_ns'])==stamp==int(row['rotation_tf_requested_ros_ns']),
                'telemetry is not receipt-TF aligned')
        if valid and stamp==valid[-1][0]:continue
        require(not valid or stamp>valid[-1][0],'nonmonotone observation')
        valid.append((stamp,row))
    require(len(valid)>=2,'missing aligned observations')
    return valid


def metrics(values,start,end):
    stamps=np.array([v[0] for v in values],dtype=np.int64)
    require(stamps[0]<=start<end<=stamps[-1],'extrapolation not permitted')
    i=stamps.searchsorted(start,side='right')-1;j=stamps.searchsorted(end)
    frames=[p[1] for p in values[i:j+1]]
    grid=np.unique(np.r_[start,stamps[(stamps>start)&(stamps<end)],end])
    times=(stamps[i:j+1]-start)*1e-9
    require(np.diff(times).max()<=.151,'receipt-time gap too large')
    query=(grid-start)*1e-9
    def orientation(prefix):
        q=np.asarray([[float(r[prefix+k]) for k in 'xyzw'] for r in frames])
        require(np.isfinite(q).all(),'invalid measured orientations')
        return Slerp(times,Rotation.from_quat(q))(query)
    hand=orientation('rotation_hand_q');obj=orientation('rotation_object_q')
    rel=hand.inv()*obj;vectors=(rel*rel[0].inv()).as_rotvec()
    jvals=np.asarray([[float(r['arm_feedback_panda_joint'+str(k)]) for k in range(1,8)] for r in frames])
    require(np.isfinite(jvals).all(),'missing arm feedback')
    joint_obs=np.column_stack([np.interp(query,times,jvals[:,k]) for k in range(7)])
    return dict(start_ns=int(start),end_ns=int(end),span_s=(end-start)*1e-9,source_rows=len(frames),
                max_source_gap_s=float(np.diff(times).max()),max_joint_excursion_rad=float(np.ptp(joint_obs,axis=0).max()),
                hand_max_rotation_deg=float(np.rad2deg((hand*hand[0].inv()).magnitude()).max()),
                relative_max_rotation_deg=float(np.rad2deg(np.linalg.norm(vectors,axis=1)).max()),
                relative_final_hand_y_deg=float(np.rad2deg(vectors[-1,1])))


def run(folder):
    result,event=capture(folder);watch=event['loaded_transfer_watch']
    require(result['pipeline_result'].get('center_pad_case')=='centered' and watch['trigger']['reason']=='drift'
            and event['cancellation']['verified'],'expected an observed centered drift cancellation')
    trace,=folder.glob('*/samples.csv')
    with trace.open(newline='') as stream:rows=list(csv.DictReader(stream))
    begin=next(i for i,r in enumerate(rows) if r['stage']=='ompl_to_pre_place' and r['mode']=='executing')
    floor=begin
    while floor and rows[floor-1]['stage']=='payload_settling' and rows[floor-1]['mode']=='observing':floor-=1
    stop=begin
    while stop<len(rows) and rows[stop]['stage']=='ompl_to_pre_place' and rows[stop]['mode']=='executing':stop+=1
    still=observed(rows[floor:begin]);moving=observed(rows[begin:stop])
    first=max(watch['samples'][0]['tf_ns'],moving[0][0]);last=min(watch['samples'][-1]['tf_ns'],moving[-1][0])
    rest_end=min(still[-1][0],watch['samples'][0]['tf_ns'])
    return dict(capture_sha256=sha(folder/'result.json'),telemetry_sha256=sha(trace),
        hold=metrics(still,rest_end-(last-first),rest_end),carry=metrics(moving,first,last),
        scope='within-run receipt-clock observation; not a matched force experiment',qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args()
    if a.out.exists() or not a.out.resolve().is_relative_to(ROOT/'artifacts/runs'):p.error('fresh local output required')
    report=run(a.folder);atomic(a.out,report);print(report)
