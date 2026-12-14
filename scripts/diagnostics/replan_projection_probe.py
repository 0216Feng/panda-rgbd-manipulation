"""Replay a measured planning request, not a historical trajectory or physical trial."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import sys
import numpy as np
import yaml
from rclpy.serialization import deserialize_message,serialize_message
from moveit_msgs.msg import RobotTrajectory
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction,RetimeArmTrajectory
from panda_manipulation.low_attitude_transfer import checked, metrics,refusals
from panda_manipulation.command_clearance import metric_errors,response_report
from panda_manipulation.transfer_spline_projection import MAX_WALL_S
from panda_manipulation.projection_refusal import PREFIX,selected_event
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_guard import request_for,response_evidence
from replay_certified_carry_pair import (
    ROOT,TIMING,digest,read,verify_source,frozen_benchmark_files,require,scene_snapshot,
    model_parameters,rebuild_held_scene,replay,response_timing_errors,trajectory_digest)
sys.path.insert(0,str(Path(__file__).resolve().parent/'loaded_endpoint_replay'))
from loaded_endpoint_replay.run import serialize
from localize_projection_refusal import analyze_trajectory


def acceleration_peak(trajectory):
    path=trajectory.joint_trajectory
    values=np.asarray([p.accelerations for p in path.points],dtype=float)
    require(values.shape==(len(path.points),7) and np.all(np.isfinite(values)),'incomplete derivative evidence')
    k,j=np.unravel_index(np.abs(values).argmax(),values.shape)
    return dict(knots=len(path.points),knot=int(k),joint=path.joint_names[j],rad_s2=float(values[k,j]),
                joint1_knot1_rad_s2=float(values[1,0]))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','output','manifest'):p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--timing-sequence',type=int,help='one two-pass provenance probe for the bound positive-Y refusal')
    p.add_argument('--clearance-portfolio',action='store_true',help='one offline clearance-screened plan for a frozen center pair input')
    args=p.parse_args();root=args.capture.resolve();out=args.output.resolve()
    if not all(d.is_relative_to(ROOT/'artifacts/runs') for d in (root,out)) or out.exists():
        p.error('original local capture and fresh local output required')
    expected=digest(root/'result.json')
    manifest=read(args.manifest)
    if args.clearance_portfolio:
        require(args.timing_sequence is None and manifest['qualification'] is False and
                any(r['result_sha256']==expected and r['state']=='FAILED' and r['carry']==[] for r in manifest['cases']),
                'expected an unsent matched-pair transfer')
    elif args.timing_sequence is not None:
        require(manifest['positive_y_result_sha256']==expected and manifest['positive_y_physical_state']=='FAILED',
                'expected the bound positive-Y refusal')
    else:
        require(any(r['result_sha256']==expected and not r['carry_dispatched'] for r in manifest['physical_trials']),
                'expected a bound historical pre-dispatch refusal')
    config=read(root/'experiment_config.json');result=read(root/'result.json');task=result['pipeline_result']
    verify_source(read(root/'source_manifest.json'),config,config['source_commit'],
                  required_files=frozen_benchmark_files(config['source_commit']))
    require(result['final_state']=='FAILED' and result['strict_shutdown_verified'] is True
            and (PREFIX in task['failure_reason'] or args.clearance_portfolio and
                 'retimed transfer clearance below reference floor' in task['failure_reason']),'wrong original terminal')
    audit=task['calibrated_suffix_audit']
    if args.timing_sequence is not None:
        prior=selected_event(result,args.timing_sequence)
        if prior.get('projection_retry_refused'):audit=audit['projection_replan']['previous']
    else:prior,=[e for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER']
    require(not prior['executed'] and not prior['controller_commanded'],'original controller status differs')
    check=audit['checks'][0];events=task['private_prediction_events']
    entry=events[check['private_prediction_sequence']-1]
    require(checked(check,events),'original low-attitude admission differs')
    admission=task['start_scene_admission']
    scene=rebuild_held_scene(admission,audit['confirmed_anchor'])
    require(scene_snapshot(scene)==entry['source_expected'] and
            digest(root/'world.sdf')==admission['world_sha256']==config['world_sha256'],'held owner/world differs')
    request,_=serialize(EvaluatePayloadPrediction.Request,deepcopy(entry['request']))
    params=model_parameters(admission,config)
    for key in ('private_sparse_transfer_response','private_bounded_joint_search'):
        require(config[key] is True,'original planner profile differs')
        params[key]=True
    if args.clearance_portfolio:
        require(not config.get('private_bounded_joint_clearance_screen'),'portfolio already enabled in source')
        params['private_bounded_joint_clearance_screen']=True
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    require(digest(binary)==config['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
            'installed service binary differs')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
    out.mkdir();params_file=out/'params.yaml'
    params_file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    rows=[]
    def probe(call):
        for i in range(3 if args.timing_sequence is None and not args.clearance_portfolio else 1):
            row={'attempt':i+1};rows.append(row)
            ans=call(request,f'plan-{i}',prediction=True,allow_no_scene=True)
            row.update(plan_valid=ans.valid,plan_reason=ans.reason)
            if not ans.valid:continue
            require(scene_snapshot(ans.source_scope)==entry['source_expected'] and ans.fraction==1. and
                    ans.reason=='low-attitude transfer timed and validated; not executed','planning scope differs')
            proof=metrics(ans.trajectory);row.update(plan=proof,dispatch_guard=refusals(proof))
            row['preview_peak']=acceleration_peak(ans.trajectory)
            row['matches_original_preview']=proof['trajectory_sha256']==prior['input_trajectory_sha256']
            if row['dispatch_guard']:continue
            req=RetimeArmTrajectory.Request(arm_timing_policy=TIMING,phase='ATTACHED_TRANSFER',
                command_clearance_policy='phase_world_clearance_v1',trajectory=ans.trajectory,
                path_constraints=request.motion_plan_request.path_constraints)
            ans=call(req,f'retime-{i}',retime=True,allow_no_scene=True)
            row['retime_errors']=response_timing_errors(req,ans)
            if row['retime_errors']:continue
            require(ans.path_constraints_checked and scene_snapshot(ans.source_scope)==entry['source_expected']
                    and not metric_errors(response_report(ans),ans.validated_samples),'retimed scope differs')
            source=ans.trajectory;row['retimed_sha256']=trajectory_digest(source)
            row['retimed_peak']=acceleration_peak(source)
            row['matches_original_retiming']=row['retimed_sha256']==prior['retimed_trajectory_sha256']
            payload=serialize_message(source)
            (out/f'solver-{i}.cdr').write_bytes(payload)
            def project():
                return subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                                      input=payload,capture_output=True,timeout=MAX_WALL_S)
            run=project()
            if not run.returncode:
                require(bool(run.stdout),'missing projected output')
                command=deserialize_message(run.stdout,RobotTrajectory)
                require(len(command.joint_trajectory.points)==len(source.joint_trajectory.points) and
                        command.joint_trajectory.joint_names==source.joint_trajectory.joint_names and
                        all(a.positions==b.positions for a,b in zip(command.joint_trajectory.points,
                            source.joint_trajectory.points,strict=True)),'projection changed joint knots')
                guard=request_for(command,req.path_constraints)
                response=call(guard,f'guard-{i}',allow_no_scene=True)
                row['projection']='returned; not executed'
                if not response.valid:row['guard_refusal']=response.reason;continue
                row['guard']=response_evidence(guard,response,entry['source_expected'])
                row['historical_suffix_entry_delta_rad']=max(abs(x-y) for x,y in zip(
                    command.joint_trajectory.points[-1].positions,audit['transfer_endpoint'],strict=True))
                continue
            reason='transfer spline worker refused: '+run.stderr.decode(errors='replace').splitlines()[-1]
            row['projection']=reason
            if reason.startswith(PREFIX):
                repeat=project()
                require(repeat.returncode and not repeat.stdout and repeat.stderr.splitlines()[-1]==run.stderr.splitlines()[-1],
                        'refusal did not reproduce')
                row['diagnosis']=analyze_trajectory(source,reason)
                break
        return dict(attempts=rows)
    try:
        report=replay(out,binary,params_file,scene,None,None,projection_probe=probe)
    finally:
        atomic(out/'observations.json',dict(attempts=rows,source_capture_sha256=expected,
                                           scope='partial observations; not a terminal verdict'))
    if args.clearance_portfolio:
        records=[json.loads(l.split('PANDA_PRIVATE_BOUNDED_CLEARANCE ',1)[1]) for l in (out/'server.log').read_text().splitlines()
                 if 'PANDA_PRIVATE_BOUNDED_CLEARANCE ' in l]
        from panda_manipulation.loaded_transfer_duration import MINIMUM_CLEARANCE_M
        require(records and all(r['original_validity_retained'] is True and r['minimum_m']==MINIMUM_CLEARANCE_M
                and 0<=r['queries']<=r['query_limit']==16384 for r in records),'clearance search not verified')
        report['clearance_search']=records
    report.update(source_capture_sha256=expected,original_retimed_sha256=prior['retimed_trajectory_sha256'],
                  physical_trials_added=0,qualification=False)
    atomic(out/'result.json',report)
    print(json.dumps(report))


if __name__=='__main__':
    main()
