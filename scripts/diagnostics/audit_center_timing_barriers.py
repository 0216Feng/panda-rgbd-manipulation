"""Replay two center pre-dispatch refusals and test one local correction offline only."""
import argparse
from copy import deepcopy
import os
from pathlib import Path
import subprocess
import sys
import numpy as np
import yaml
from moveit_msgs.msg import Constraints,RobotTrajectory
from rclpy.serialization import deserialize_message,serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation.first_pass_reference import unpacked,checked_selection
from panda_manipulation.isolated_acceleration import configured_caps,segment_bound,check_projected
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_projection import MAX_WALL_S,SEARCH_MARKER,validate_search
from panda_manipulation import transfer_spline_projection_worker as w
from panda_manipulation.loaded_transfer_duration import MINIMUM_CLEARANCE_M
from panda_manipulation.carry_time_law import time_ns
from replay_certified_carry_pair import (ROOT,require,digest,read,model_parameters,rebuild_held_scene,replay,
    scene_snapshot,request_for,response_evidence,trajectory_digest)
from compare_curved_references import polyline_gap
import json


def corrected_reference(ref):
    path,t=w.trajectory_inputs(ref,check_initial_velocity=False);caps=configured_caps()
    q,v,a=[np.asarray([getattr(pt,k) for pt in path.points]) for k in ('positions','velocities','accelerations')]
    ids=np.flatnonzero((abs(a)>1000*caps[:,1]).any(axis=1))
    require(len(ids)==1 and 0<ids[0]<len(q)-1,'expected one extreme interior knot')
    i=int(ids[0]);sl=slice(i-1,i+2);d=q[i+1]-q[i-1];square=float(d@d)
    require(np.isfinite(square) and square>0,'invalid local segment')
    u=(q[sl]-q[i-1])@d/square
    require(np.all(np.diff(u)>0) and np.linalg.norm(q[sl]-q[i-1]-np.outer(u,d),axis=1).max()<1e-9 and
            np.linalg.norm(v[sl]-np.outer(v[sl]@d/square,d),axis=1).max()<1e-9,'not locally straight and tangent')
    dt=np.diff(t[sl])*1e-9
    for j,h in zip((i-1,i),dt,strict=True):
        require(np.linalg.norm(q[j+1]-q[j]-.5*h*(v[j]+v[j+1]))<=1e-5,'adjacent poses/velocities differ')
    estimate=(v[i+1]-v[i-1])/sum(dt)
    require(np.all(abs(estimate)<=caps[:,1]+1e-8) and np.all(abs(v)<=caps[:,0]+1e-8),'local derivative limits exceeded')
    # Refuse mixed ordinary/extreme components at the substituted knot in this contrast.
    require(np.all(abs(a[i])>caps[:,1]),'not an all-axis corrupt knot')
    fixed=deepcopy(ref);fixed.joint_trajectory.points[i].accelerations=estimate.tolist()
    checks=segment_bound(fixed.joint_trajectory,t)
    require(checks<=1e-5,'corrected curve is not certified against its geometric segments')
    return fixed,dict(knot=i,time_ns=t[i],original=a[i].tolist(),replacement=estimate.tolist(),
        maximum_other_input_acceleration_ratio=float(np.max(abs(np.delete(a,i,axis=0))/caps[:,1])),
        corrected_hull_bound_rad=checks)


def run(folder,out,case):
    task=read(folder/'result.json')['pipeline_result'];cfg=read(folder/'experiment_config.json')
    require(task['center_pad_case']==cfg['center_pad_case']==case and task['final_state']=='FAILED','wrong case')
    e,=[e for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER']
    require(not e['controller_commanded'] and not e['executed'],'expected unsent transfer')
    rec=e['first_pass_reference'];first,second=[unpacked(rec[k+'_cdr']) for k in ('first','second')]
    require(checked_selection(rec,first,second)=='second','not a verified second-reference decision')
    source=second
    record=dict(case=case,capture_sha256=digest(folder/'result.json'),controller_commands=0,qualification=False,
                historical_reason=task['failure_reason'],first_sha256=trajectory_digest(first),second_sha256=trajectory_digest(second))
    positions=lambda path:np.asarray([p.positions for p in path.joint_trajectory.points])
    record['geometry']=polyline_gap(positions(first),positions(second))
    worker=[sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest']
    if case=='centered':
        denied=subprocess.run(worker,input=serialize_message(second),capture_output=True,timeout=MAX_WALL_S)
        require(denied.returncode and not denied.stdout and denied.stderr.decode().splitlines()[-1] in task['failure_reason'],
                'uncorrected worker refusal not reproduced')
        source,record['correction']=corrected_reference(second)
    projected=subprocess.run(worker,input=serialize_message(source),capture_output=True,timeout=MAX_WALL_S,check=True)
    cmd=deserialize_message(projected.stdout,RobotTrajectory)
    record['projected_hull_bound_rad']=check_projected(source,cmd)
    require(w.geometry_digest(cmd)==w.geometry_digest(second),'second-reference knots differ')
    search,=[json.loads(l[len(SEARCH_MARKER):]) for l in projected.stderr.decode().splitlines() if l.startswith(SEARCH_MARKER)]
    validate_search(search,time_ns(second.joint_trajectory.points[-1]),time_ns(cmd.joint_trajectory.points[-1]))
    record.update(search=search,projected_sha256=trajectory_digest(cmd))
    adm=task['start_scene_admission'];a=deepcopy(task['calibrated_suffix_audit']['confirmed_anchor'])
    from panda_manipulation.execution_scene_readback import snapshot_errors
    require(digest(folder/'world.sdf')==adm['world_sha256']==cfg['world_sha256'] and
            not snapshot_errors(a['source_expected'],e['source_observed']),'observed held scene differs')
    a['source_expected']=e['source_observed'];scene=rebuild_held_scene(adm,a)
    out.mkdir();params=out/'params.yaml'
    params.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':model_parameters(adm,cfg)}}))
    constraints=Constraints();set_message_fields(constraints,e['low_attitude_constraints'])
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    require(digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],'guard binary differs')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
    def guard(call):
        req=request_for(cmd,constraints);res=call(req,'guard',allow_no_scene=True)
        if not res.valid:return dict(guard_passed=False,reason=res.reason)
        require(scene_snapshot(scene)==e['source_observed'],'held ownership differs')
        try:proof=response_evidence(req,res,e['source_expected'])
        except ValueError as error:
            if case!='original' or 'clearance below reference floor' not in str(error):raise
            return dict(guard_passed=False,reason=str(error),measured_clearance_m=res.minimum_world_clearance_m,
                        floor_m=MINIMUM_CLEARANCE_M,samples=res.validated_samples)
        return dict(guard_passed=True,proof=proof)
    record.update(replay(out,binary,params,scene,None,None,projection_probe=guard))
    atomic(out/'result.json',record);print(case,record['guard_passed'],record.get('proof',{}).get('clearance',{}),
                                           record.get('measured_clearance_m'),record.get('reason'),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('pair',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args()
    if a.out.exists() or not a.out.resolve().is_relative_to(ROOT/'artifacts/runs'):p.error('fresh local output required')
    require(read(a.pair/'summary.json')['qualification'] is False,'expected a completed development pair')
    a.out.mkdir()
    for c in ('original','centered'):run(a.pair/c/'ranked',a.out/c,c)
