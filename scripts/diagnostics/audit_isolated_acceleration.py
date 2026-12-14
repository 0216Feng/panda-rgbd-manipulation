"""Read-only test of one derivative outlier on an unchanged measured-scene straight path."""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml
from moveit_msgs.msg import Constraints,RobotTrajectory
from rosidl_runtime_py.set_message import set_message_fields
from rclpy.serialization import deserialize_message,serialize_message
from panda_manipulation import transfer_spline_projection_worker as w
from panda_manipulation.projection_refusal import decode,replay as replay_refusal,selected_event
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.transfer_spline_projection import MAX_WALL_S,SEARCH_MARKER,validate_search
from replay_certified_carry_pair import (
    ROOT,digest,read,require,verify_source,frozen_benchmark_files,model_parameters,rebuild_held_scene,
    scene_snapshot,replay,request_for,response_evidence,trajectory_digest)


from panda_manipulation.isolated_acceleration import reconstruct,segment_bound

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('capture','output'):p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--timing-sequence',type=int,required=True)
    args=p.parse_args();folder=args.capture.resolve();out=args.output.resolve()
    require(not out.exists() and all(f.is_relative_to(ROOT/'artifacts/runs') for f in (folder,out)),'invalid local run path')
    config=read(folder/'experiment_config.json');result=read(folder/'result.json');task=result['pipeline_result']
    verify_source(read(folder/'source_manifest.json'),config,config['source_commit'],required_files=frozen_benchmark_files(config['source_commit']))
    e=selected_event(result,args.timing_sequence);reason=replay_refusal(e)
    original=deserialize_message(decode(e),RobotTrajectory)
    limits=yaml.safe_load((Path(w.get_package_share_directory('moveit_resources_panda_moveit_config'))/'config/joint_limits.yaml').read_text())['joint_limits']
    caps=np.array([[limits[n][k] for k in ('max_velocity','max_acceleration','max_jerk')] for n in w.ARM])*[.03,.03,1.]
    corrected,proof=reconstruct(original,caps)
    # The repaired reference is a hypothesis, never substituted for the archived refusal.
    raw=serialize_message(corrected)
    run=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                       input=raw,capture_output=True,timeout=MAX_WALL_S,check=True)
    projected=deserialize_message(run.stdout,RobotTrajectory)
    path,t=w.trajectory_inputs(projected)
    line,=[s for s in run.stderr.decode().splitlines() if s.startswith(SEARCH_MARKER)]
    search=json.loads(line[len(SEARCH_MARKER):])
    validate_search(search,w.trajectory_inputs(original,check_initial_velocity=False)[1][-1],t[-1])
    bound=segment_bound(path,t)
    require(bound<=1e-5 and w.geometry_digest(projected)==w.geometry_digest(original),'projected geometry changed')
    audit=task['calibrated_suffix_audit']
    if e.get('projection_retry_refused'):audit=audit['projection_replan']['previous']
    admission=task['start_scene_admission'];anchor=audit['confirmed_anchor']
    require(config['world_sha256']==digest(folder/'world.sdf')==admission['world_sha256'] and
            e['input_trajectory_sha256']==audit['input_trajectory_sha256'],'capture binding differs')
    scene=rebuild_held_scene(admission,anchor);constraints=Constraints()
    set_message_fields(constraints,deepcopy(e['low_attitude_constraints']))
    params=model_parameters(admission,config)
    binary=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    require(digest(binary)==config['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
            'installed guard differs')
    os.environ.update(ROS_DOMAIN_ID='230',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):os.environ.pop(key,None)
    out.mkdir();params_file=out/'params.yaml'
    params_file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    (out/'corrected.cdr').write_bytes(raw)
    def guard(call):
        req=request_for(projected,constraints);resp=call(req,'guard',allow_no_scene=True)
        return dict(guard=response_evidence(req,resp,scene_snapshot(scene))) if resp.valid else dict(guard_refusal=resp.reason)
    report=replay(out,binary,params_file,scene,None,None,projection_probe=guard)
    report.update(result_sha256=digest(folder/'result.json'),original_reason=reason,reference_sha256=trajectory_digest(original),
        corrected_sha256=trajectory_digest(corrected),projected_sha256=trajectory_digest(projected),repair=proof,
        search=search,projected_segment_hull_bound_rad=bound,physical_trials_added=0,qualification=False)
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':main()
