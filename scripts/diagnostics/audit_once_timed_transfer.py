"""Test the hash-matched original preview as a projection reference. No dispatch."""
import argparse
from copy import deepcopy
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import deserialize_message,serialize_message
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction,RetimeArmTrajectory
from panda_manipulation.projection_refusal import selected_event,decode
from panda_manipulation.isolated_acceleration import check_projected
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_projection import MAX_WALL_S
from replay_certified_carry_pair import (
    ROOT,digest,read,require,verify_source,frozen_benchmark_files,model_parameters,rebuild_held_scene,
    scene_snapshot,replay,request_for,response_evidence,trajectory_digest)


from panda_manipulation.first_pass_reference import line_error

def run(folder,probe,out):
    require(all(f.is_relative_to(ROOT/'artifacts/runs') for f in (folder,probe,out)) and not out.exists(),'invalid run directory')
    result=read(folder/'result.json');task=result['pipeline_result'];cfg=read(folder/'experiment_config.json')
    verify_source(read(folder/'source_manifest.json'),cfg,cfg['source_commit'],required_files=frozen_benchmark_files(cfg['source_commit']))
    saved=read(probe/'result.json');row,=saved['attempts'];event=selected_event(result,6)
    require(saved['source_capture_sha256']==digest(folder/'result.json') and
            row['matches_original_preview'] and row['matches_original_retiming'],'expected exact two-pass replay')
    planning=deserialize_message((probe/'plan-0_response.cdr').read_bytes(),EvaluatePayloadPrediction.Response)
    req=deserialize_message((probe/'retime-0_request.cdr').read_bytes(),RetimeArmTrajectory.Request)
    res=deserialize_message((probe/'retime-0_response.cdr').read_bytes(),RetimeArmTrajectory.Response)
    original=deserialize_message(decode(event),RobotTrajectory)
    require(planning.valid and res.valid and req.phase=='ATTACHED_TRANSFER' and
            trajectory_digest(planning.trajectory)==trajectory_digest(req.trajectory)==event['input_trajectory_sha256']
            and trajectory_digest(res.trajectory)==trajectory_digest(original)==event['retimed_trajectory_sha256'],
            'source trajectory differs')
    deviation=line_error(req.trajectory,original)
    run=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
        input=serialize_message(req.trajectory),capture_output=True,timeout=MAX_WALL_S)
    out.mkdir();report=dict(physical_trials_added=0,qualification=False,source_capture_sha256=digest(folder/'result.json'),
        first_pass_sha256=event['input_trajectory_sha256'],second_pass_sha256=event['retimed_trajectory_sha256'],
        maximum_chord_error_rad=deviation)
    if run.returncode:report['projection_refusal']=run.stderr.decode(errors='replace').splitlines()[-1]
    else:
        cmd=deserialize_message(run.stdout,RobotTrajectory)
        report['segment_hull_bound_rad']=check_projected(req.trajectory,cmd)
        admission=task['start_scene_admission'];anchor=task['calibrated_suffix_audit']['projection_replan']['previous']['confirmed_anchor']
        scene=rebuild_held_scene(admission,anchor)
        require(admission['world_sha256']==digest(folder/'world.sdf') and scene_snapshot(scene)==event['source_expected'],
                'held scene mismatch')
        constraints=deepcopy(req.path_constraints)
        from rosidl_runtime_py.convert import message_to_ordereddict
        require(message_to_ordereddict(constraints)==event['low_attitude_constraints'],'path constraints differ')
        params=out/'params.yaml'
        params.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':model_parameters(admission,cfg)}}))
        binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
        require(digest(binary)==cfg['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],'guard binary differs')
        os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
        def guard(call):
            request=request_for(cmd,constraints);response=call(request,'once_timed',allow_no_scene=True)
            return dict(guard=response_evidence(request,response,event['source_expected'])) if response.valid else dict(guard_refusal=response.reason)
        report.update(replay(out,binary,params,scene,None,None,projection_probe=guard))
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','probe','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();run(a.capture.resolve(),a.probe.resolve(),a.output.resolve())
