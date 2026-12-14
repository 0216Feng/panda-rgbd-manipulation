"""Construct a stopped stock/effort comparison fixture from an actual cancelled carry. Never dispatch."""
import argparse
from copy import deepcopy
import os
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import brentq
import yaml
from moveit_msgs.msg import Constraints
from rclpy.serialization import serialize_message
from rosidl_runtime_py.set_message import set_message_fields
from panda_manipulation import calibrated_suffix,loaded_transfer_watch
from panda_manipulation.carry_time_law import set_time,time_ns,trajectory_inputs
from panda_manipulation.execution_scene_readback import snapshot_errors
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_projection_worker import reference_controls
from panda_manipulation.carry_prefix_admission import IDENTITY_KEYS,JOINTS,LIMITS,scene_geometry
from panda_manipulation.first_pass_reference import packed
from panda_manipulation.stopped_prefix_probe import POLICY
from rosidl_runtime_py.convert import message_to_ordereddict
from replay_certified_carry_pair import (
    ROOT,digest,read,require,verify_source,frozen_benchmark_files,model_parameters,rebuild_held_scene,
    replay,request_for,response_evidence,trajectory_digest)

NS=10**9
GEOMETRY_LIMIT_RAD=1e-5


def stopped_prefix(original,cover_ns):
    path,times=trajectory_inputs(original)
    require(type(cover_ns) is int and cover_ns>0 and path.header.stamp.sec==path.header.stamp.nanosec==0,
            'expected a positive clock span and immediate command')
    # Round up to a whole second, then use existing joint knots at both ends of the brake.
    target=((cover_ns+NS-1)//NS)*NS
    cut=next((i for i,t in enumerate(times) if t>=target),None)
    require(cut is not None,'missing unchanged prefix')
    end=next((i for i,t in enumerate(times) if t>=times[cut]+2*NS),None)
    require(end is not None,'insufficient source for braking')
    span=times[end]-times[cut];duration=2*span
    result=deepcopy(original);dst=result.joint_trajectory
    dst.points=list(dst.points[:end+1])
    for i in range(cut+1,end+1):
        remain=(times[end]-times[i])/span
        u=brentq(lambda s:(1.-s)**3*(1.+s)-remain,0.,1.)
        delta=round(u*duration);u=delta/duration
        rate=(1.-u)**2*(1.+2.*u)
        rate_dot=-6.*u*(1.-u)/(duration*1e-9)
        v=np.array(path.points[i].velocities);a=np.array(path.points[i].accelerations)
        dst.points[i].velocities=(v*rate).tolist()
        dst.points[i].accelerations=(a*rate**2+v*rate_dot).tolist()
        set_time(dst.points[i],times[cut]+delta)
    _,new_times=trajectory_inputs(result)
    require(dst.points[:cut+1]==path.points[:cut+1] and all(p.positions==q.positions for p,q in
            zip(dst.points,path.points[:end+1],strict=True)) and
            not any(dst.points[-1].velocities) and not any(dst.points[-1].accelerations),'prefix/stop identity differs')
    return result,dict(cover_ns=cover_ns,cut_knot=cut,end_knot=end,unchanged_ns=times[cut],source_end_ns=times[end],
                       duration_ns=new_times[-1],brake_ns=duration)


def chord_proof(original,stopped,cut):
    """Monotone chord progress permits a common longitudinal coordinate, not a common clock."""
    n=len(stopped.joint_trajectory.points)
    require(stopped.joint_trajectory.joint_names==original.joint_trajectory.joint_names and
            0<=cut<n-1 and n<=len(original.joint_trajectory.points) and all(
            p.positions==q.positions for p,q in zip(original.joint_trajectory.points[:n],stopped.joint_trajectory.points,strict=True)),
            'segment endpoints differ')
    groups=[]
    for traj in (original,stopped):
        p,t=trajectory_inputs(traj)
        controls=reference_controls(p,t)[cut:n-1]
        segments=controls[:,-1];square=np.einsum('ij,ij->i',segments,segments)
        require(np.all(square>0),'zero-length brake segment')
        progress=np.einsum('ijk,ik->ij',controls,segments)/square[:,None]
        require(np.all(np.diff(progress,axis=1)>=0),'longitudinal monotonicity not certified')
        groups.append(np.linalg.norm(controls-progress[:,:,None]*segments[:,None,:],axis=2).max(axis=1))
    bounds=groups[0]+groups[1];index=int(bounds.argmax())
    bound=float(bounds[index])
    require(bound<=GEOMETRY_LIMIT_RAD,'braking curve separation not certified within original geometry tolerance')
    return dict(maximum_brake_curve_separation_rad=bound,worst_segment=cut+index,
                checked_brake_segments=len(bounds),tolerance_rad=GEOMETRY_LIMIT_RAD)


def run(folder,out):
    require(folder.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(ROOT/'artifacts/runs') and not out.exists(),
            'expected local capture and fresh output')
    manifest=read(ROOT/'artifacts/baselines/center_pad_midpoint_pair_20261118/cohort.json')
    checked_path=ROOT/'artifacts/runs/center_pad_canceled_command_20261118/result.json'
    require(digest(checked_path)==manifest['evidence_sha256']['canceled_command_guard'],'source guard identity differs')
    check=read(checked_path);cfg=read(folder/'experiment_config.json');result=read(folder/'result.json')
    require(digest(folder/'result.json')==check['result_sha256'] and result['final_state']=='FAILED'
            and result['strict_shutdown_verified'] and cfg['center_pad_case']=='centered','source terminal or geometry differs')
    verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
    task=result['pipeline_result'];require(not calibrated_suffix.readback_errors(task,True) and
            not loaded_transfer_watch.readback_errors(task),'carry admission or cancellation evidence differs')
    timing,=[e for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER' and e['controller_commanded']]
    action,=[e for e in task['arm_action_deadline_events'] if e['stage']=='ompl_to_pre_place' and 'loaded_transfer_watch' in e]
    samples=action['loaded_transfer_watch']['samples']
    require(action['cancellation']['verified'] and action['loaded_transfer_watch']['trigger']['reason']=='drift'
            and cfg['loaded_transfer_pose_clock']=='acquisition' and samples[0]['steady_s']<=action['sent_monotonic_s'],
            'expected actual preflight and verified drift cancel')
    audit=task['calibrated_suffix_audit'];source=calibrated_suffix.decode_projected_command(audit['projected_transfer_command'])
    require(trajectory_digest(source)==timing['execution_trajectory_sha256']==check['independent_guard']['command_sha256'],
            'original command identity differs')
    cover=int(samples[-1]['tf_ns']-samples[0]['tf_ns'])
    out.mkdir()
    record=dict(policy='center_stopped_carry_prefix_v1',source_commit=cfg['source_commit'],capture_sha256=digest(folder/'result.json'),
                source_command_sha256=trajectory_digest(source),physical_trials_added=0,live_admission=False,qualification=False)
    try:
        cmd,details=stopped_prefix(source,cover);record.update(details,command_sha256=trajectory_digest(cmd))
        record.update(chord_proof(source,cmd,details['cut_knot']))
        (out/'prefix.cdr').write_bytes(serialize_message(cmd))
        admission=task['start_scene_admission'];anchor=deepcopy(audit['retimed_confirmation'])
        require(not snapshot_errors(anchor['source_expected'],timing['source_observed']) and
                digest(folder/'world.sdf')==cfg['world_sha256']==admission['world_sha256'],'held scene mismatch')
        anchor['source_expected']=timing['source_observed'];scene=rebuild_held_scene(admission,anchor)
        params=out/'params.yaml';params.write_text(yaml.safe_dump(
            {'payload_prediction_server':{'ros__parameters':model_parameters(admission,cfg)}}))
        binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
        require(digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
                'guard binary differs')
        os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        for k in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(k,None)
        constraints=Constraints();set_message_fields(constraints,deepcopy(timing['low_attitude_constraints']))
        def guard(call):
            req=request_for(cmd,constraints);ans=call(req,'stopped',allow_no_scene=True)
            require(ans.valid,ans.reason)
            proof=response_evidence(req,ans,timing['source_expected'])
            require(proof['command_sha256']==record['command_sha256'],'guard did not inspect generated prefix')
            return proof
        record['guard']=replay(out,binary,params,scene,None,None,projection_probe=guard)
        fixture=dict(policy=POLICY,limits=LIMITS,guard=record['guard'],source_scope=anchor['source_expected'],
                     candidate_id=task['selected_grasp_candidate_id'],joint_names=anchor['feedback']['joint_names'],
                     joint_positions=anchor['feedback']['positions'],scene_geometry_sha256=scene_geometry(message_to_ordereddict(scene)),
                     constraints=timing['low_attitude_constraints'],command_cdr=packed(cmd),
                     **{k:admission[k] for k in IDENTITY_KEYS},
                     **{k:record[k] for k in ('capture_sha256','command_sha256','source_command_sha256','unchanged_ns','cover_ns')})
        require(fixture['joint_names']==JOINTS,'unexpected source joints')
        from panda_manipulation.open_reverse_branch import readback_errors as reverse_errors
        require(not reverse_errors(task),'original reverse search did not replay')
        search,=[s for s in task['open_reverse_branch_audits'] if s['candidate_id']==fixture['candidate_id'] and s['success']]
        branch=search['attempts'][search['selected_seed_index']]['reverse']
        sequence=branch['private_prediction_sequence']
        query=task['private_prediction_events'][sequence-1]
        js=query['request']['start_state']['joint_state']
        joints=dict(zip(js['name'],js['position'],strict=True))
        require(query['executed'] is False and query['phase']=='READY_WORLD' and query['fraction']==1.
                and not query['errors'] and branch['success'] and branch['joint_names']==JOINTS[:7]
                and [joints[k] for k in JOINTS[:7]]==branch['joint_positions'][0]
                and all(joints[k]==.035 for k in JOINTS[-2:]),'no verified open grasp seed')
        fixture['pick_seed']=dict(arm=branch['joint_positions'][0],pose=search['candidate']['grasp_pose'],
                                  reverse_sequence=sequence)
        conn=search['attempts'][search['selected_seed_index']]['connection']
        conn_event=task['private_prediction_events'][conn['private_prediction_sequence']-1]
        targets,=conn_event['request']['motion_plan_request']['goal_constraints']
        joints=targets['joint_constraints']
        require(conn['success'] and conn_event['mode']==2 and not conn_event['executed'] and not conn_event['errors']
                and conn['joint_names']==JOINTS[:7]==[j['joint_name'] for j in joints]
                and all(j['tolerance_above']==j['tolerance_below']==.002 for j in joints),'connection scope differs')
        fixture['connection_endpoint']=dict(arm=conn['joint_positions'][-1],original_goal=[j['position'] for j in joints],
                                           sequence=conn_event['sequence'])
        atomic(out/'fixture.json',fixture)
        record['fixture_sha256']=digest(out/'fixture.json')
        record['state']='OFFLINE_ADMITTED'
    except (ValueError,RuntimeError) as error:
        record.update(state='REFUSED',reason=str(error))
    atomic(out/'result.json',record);print(record)
    return 0 if record['state']=='OFFLINE_ADMITTED' else 1


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('capture',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();raise SystemExit(run(a.capture.resolve(),a.output.resolve()))
