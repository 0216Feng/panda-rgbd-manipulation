#!/usr/bin/env python3
"""Reaudit an archived projected carry and its exact 5% stretch without actuators."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from math import isfinite
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
from audit_ranked_pregrasp_pair import frozen_benchmark_files
from run_fixed_regression import read, verify_source

from panda_manipulation import calibrated_suffix, loaded_transfer_watch
from panda_manipulation.carry_time_law import ARM, FLAT_STRETCH_RATIO, build_pair, geometry_digest, time_ns
from panda_manipulation.loaded_transfer_duration import MAXIMUM_DURATION_NS
from panda_manipulation.payload_contact_session import ros_scene_fields, scene_snapshot
from panda_manipulation.shared_arm_timing import POLICY as TIMING, response_timing_errors, strict_ompl_response_parameters, trajectory_digest
from panda_manipulation.start_scene_admission import replay_readback
from panda_manipulation.transfer_dispatch_guard import rejection_reasons
from panda_manipulation.calibrated_bridge_probe import path_budget
from panda_manipulation.transfer_spline_guard import SERVICE, request_for, response_evidence


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def verified_nodes(names, reader):
    remaining = list(names)
    for name in (reader,'payload_prediction_server','moveit'):
        if remaining.count(name)!=1:return False
        remaining.remove(name)
    for pattern in (r'moveit_[0-9]+',r'payload_prediction_server_private_[0-9]+',r'transform_listener_impl_[0-9a-f]+'):
        matches=[name for name in remaining if re.fullmatch(pattern,name)]
        if len(matches)!=1:return False
        remaining.remove(matches[0])
    return not remaining


def rebuild_held_scene(admission, anchor):
    """Use the observed static world, then restore only the captured held owner."""
    from moveit_msgs.msg import PlanningScene
    from rosidl_runtime_py.set_message import set_message_fields
    import yaml
    replay_readback(admission)
    raw = yaml.safe_load(admission['raw_scene_yaml'])
    world = raw['world']['collision_objects']
    require(sum(obj['id']=='target_cube' for obj in world)<=1, 'initial scene has duplicate targets')
    require(not raw['robot_state']['attached_collision_objects'], 'initial scene already owns an attachment')
    world[:] = [obj for obj in world if obj['id']!='target_cube']
    for obj in world:
        obj['operation'] = bytes([ord(obj['operation'])])
    held = ros_scene_fields(anchor['source_expected'])
    require(not held['world']['collision_objects'], 'held owner still exists in the world')
    raw['allowed_collision_matrix'] = held['allowed_collision_matrix']
    raw['robot_state']['attached_collision_objects'] = held['robot_state']['attached_collision_objects']
    feedback = anchor['feedback']
    raw['robot_state']['joint_state'].update(name=feedback['joint_names'], position=feedback['positions'],
                                            velocity=[], effort=[])
    raw['robot_state']['is_diff'] = False
    raw['is_diff'] = False
    scene = PlanningScene()
    set_message_fields(scene, raw)
    require(scene_snapshot(scene)==anchor['source_expected'], 'held scene does not reproduce archived ownership')
    return scene


def configured_model_parameters(config):
    from ament_index_python.packages import get_package_share_directory
    from moveit_configs_utils import MoveItConfigsBuilder
    from panda_manipulation.finger_contact_geometry import configure

    share = Path(get_package_share_directory('panda_manipulation'))
    builder = (MoveItConfigsBuilder('panda', package_name='moveit_resources_panda_moveit_config')
        .robot_description(file_path=str(share/'urdf/panda_gz.urdf.xacro'))
        .trajectory_execution(file_path=str(share/'config/moveit_gazebo_controllers.yaml'))
        .planning_pipelines(default_planning_pipeline='ompl', pipelines=['ompl','pilz_industrial_motion_planner','stomp']))
    params = strict_ompl_response_parameters(builder.to_moveit_configs().to_dict())
    params['robot_description'] = configure(params['robot_description'], config['finger_contact_profile'])
    return params


def model_parameters(admission,config):
    params=configured_model_parameters(config)
    for name in ('robot_description','robot_description_semantic'):
        require(sha256(params[name].encode()).hexdigest()==admission[name+'_sha256'], name+' differs from captured model')
    return params


def read_capture(capture, expected_sha):
    from moveit_msgs.msg import Constraints
    from rosidl_runtime_py.set_message import set_message_fields

    require(digest(capture/'result.json')==expected_sha, 'archived result hash differs')
    config = read(capture/'experiment_config.json')
    commit = config['source_commit']
    require(re.fullmatch(r'[0-9a-f]{40}', commit), 'capture commit is malformed')
    verify_source(read(capture/'source_manifest.json'),config,commit,required_files=frozen_benchmark_files(commit))
    require(digest(capture/'world.sdf')==config['world_sha256'], 'archived world hash differs')
    result = read(capture/'result.json')
    require(result['final_state']=='SUCCESS' and result['strict_shutdown_verified'] is True,
            'fixture requires a successful and cleanly stopped carry')
    task = result['pipeline_result']
    errors = calibrated_suffix.readback_errors(task,True)+loaded_transfer_watch.readback_errors(task)
    require(not errors, '; '.join(errors))
    audit = task['calibrated_suffix_audit']
    event, = (e for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER')
    require(event['executed'] is True and event['action_status']==4 and event['error_code']==1,
            'fixture carry has no successful controller terminal')
    source = calibrated_suffix.decode_projected_command(audit['projected_transfer_command'])
    require(trajectory_digest(source)==event['execution_trajectory_sha256'], 'stored command was not executed')
    reference,slower,pair = build_pair(source,ratio=FLAT_STRETCH_RATIO)
    require(time_ns(slower.joint_trajectory.points[-1])<=MAXIMUM_DURATION_NS, 'slower candidate exceeds original transfer cap')
    admission = task['start_scene_admission']
    require(admission['world_sha256']==config['world_sha256'], 'admission world differs')
    scene = rebuild_held_scene(admission,audit['retimed_confirmation'])
    constraints = Constraints()
    set_message_fields(constraints,deepcopy(event['low_attitude_constraints']))
    return config,commit,admission,scene,constraints,source,reference,slower,pair


def read_entry(capture, expected_sha, reference_admission):
    require(digest(capture/'result.json')==expected_sha, 'archived entry result hash differs')
    config=read(capture/'experiment_config.json')
    commit=config['source_commit']
    require(re.fullmatch(r'[0-9a-f]{40}',commit), 'entry capture commit is malformed')
    verify_source(read(capture/'source_manifest.json'),config,commit,required_files=frozen_benchmark_files(commit))
    result=read(capture/'result.json')
    require(result['strict_shutdown_verified'] is True, 'entry did not stop cleanly')
    task=result['pipeline_result']
    admission=task['start_scene_admission']
    require(digest(capture/'world.sdf')==config['world_sha256']==admission['world_sha256'], 'entry world differs')
    for key in ('world_sha256','robot_description_sha256','robot_description_semantic_sha256'):
        require(admission[key]==reference_admission[key], 'entry model or world differs: '+key)
    errors=calibrated_suffix.readback_errors(task,True)+loaded_transfer_watch.readback_errors(task)
    require(not errors, '; '.join(errors))
    audit=task['calibrated_suffix_audit']
    require(audit['pre_transfer_attachment_check']['passed'] is True, 'entry attachment was not verified')
    scene=rebuild_held_scene(admission,audit['retimed_confirmation'])
    return scene,dict(commit=commit,result_sha256=expected_sha,task_state=task['final_state'])


def arm_positions(scene):
    joint=scene.robot_state.joint_state
    values=dict(zip(joint.name,joint.position,strict=True))
    require(len(values)==len(joint.name) and all(isfinite(values[name]) for name in ARM), 'invalid measured entry joints')
    return [values[name] for name in ARM]


def project_connection(trajectory):
    from moveit_msgs.msg import RobotTrajectory
    from rclpy.serialization import deserialize_message, serialize_message
    from panda_manipulation.transfer_spline_projection import (
        MAX_BYTES, MAX_WALL_S, SEARCH_MARKER, calibrated_rest_seed, validate_search,
    )
    rest=calibrated_rest_seed(trajectory)[1]
    payload=serialize_message(trajectory)
    require(0<len(payload)<=MAX_BYTES,'connection exceeds projection input bound')
    outcome=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                           input=payload,capture_output=True,timeout=MAX_WALL_S,check=False)
    lines=outcome.stderr.decode(errors='replace').strip().splitlines()
    require(outcome.returncode==0 and 0<len(outcome.stdout)<=MAX_BYTES,
            'connection projection refused: '+(lines[-1] if lines else str(outcome.returncode)))
    searches=[json.loads(line[len(SEARCH_MARKER):]) for line in lines if line.startswith(SEARCH_MARKER)]
    require(len(searches)==1,'connection projection did not return one bounded search')
    candidate=deserialize_message(outcome.stdout,RobotTrajectory)
    digest=geometry_digest(trajectory)
    require(geometry_digest(candidate)==digest and not any(candidate.joint_trajectory.points[0].velocities),
            'projection changed connection knots or exact rest')
    reference_ns=time_ns(trajectory.joint_trajectory.points[-1])
    duration_ns=time_ns(candidate.joint_trajectory.points[-1])
    validate_search(searches[0],reference_ns,duration_ns)
    return candidate,dict(geometry_sha256=digest,reference_duration_ns=reference_ns,duration_ns=duration_ns,
                          source_sha256=trajectory_digest(trajectory),command_sha256=trajectory_digest(candidate),
                          calibrated_rest=rest,search=searches[0])


def bridge_trial(scene, schedules, constraints, call, replace_snapshot):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from panda_manipulation.command_clearance import metric_errors, response_report

    reference=schedules['reference']
    first=arm_positions(scene)
    target=list(reference.joint_trajectory.points[0].positions)
    delta=max(abs(a-b) for a,b in zip(first,target,strict=True))
    result=dict(entry_delta_rad=delta,exit_delta_rad=None,connection=None,continued=False)
    require(delta>.005,'this bridge diagnostic needs a captured start outside direct admission')
    direct=call(request_for(reference,constraints),'direct_entry',allow_no_scene=True)
    require(not direct.valid and 'does not match measured scene joints' in direct.reason,
            'fixed reference was not specifically refused by the entry gate')
    result['direct_refusal']=direct.reason
    path=RobotTrajectory()
    path.joint_trajectory.joint_names=ARM
    path.joint_trajectory.points=[JointTrajectoryPoint(positions=q) for q in (first,target)]
    request=RetimeArmTrajectory.Request(arm_timing_policy=TIMING,phase='ATTACHED_TRANSFER',
        command_clearance_policy='phase_world_clearance_v1',trajectory=path,path_constraints=constraints)
    timing=call(request,'connection_retime',retime=True,allow_no_scene=True)
    if errors:=response_timing_errors(request,timing):
        return dict(result,state='REFUSED_RETIME',reason='; '.join(errors))
    if (timing.path_constraints_checked is not True or scene_snapshot(timing.source_scope)!=scene_snapshot(scene)
            or metric_errors(response_report(timing),timing.validated_samples)):
        return dict(result,state='REFUSED_SCOPE',reason='connection retiming lacks full-scope clearance and constraints')
    bridge=timing.trajectory
    points=bridge.joint_trajectory.points
    require(list(bridge.joint_trajectory.joint_names)==ARM and all(
        max(abs(a-b) for a,b in zip(point.positions,q,strict=True))<=1e-9
        for point,q in ((points[0],first),(points[-1],target))), 'retimed connection changed its endpoints')
    limit=path_budget(bridge,schedules['slower'])
    result['combined_slowest_budget']=limit
    if errors:=rejection_reasons(limit):
        return dict(result,state='REFUSED_COMBINED_BUDGET',reason='; '.join(errors))
    request=request_for(bridge,constraints)
    response=call(request,'connection_guard',allow_no_scene=True)
    if not response.valid and re.fullmatch(r'transfer spline acceleration bound not proved at segment [0-9]+ joint panda_joint[1-7]',response.reason):
        result['original_spline_refusal']=response.reason
        try:bridge,result['projection']=project_connection(bridge)
        except (ValueError,subprocess.TimeoutExpired) as error:return dict(result,state='REFUSED_PROJECTION',reason=str(error))
        limit=path_budget(bridge,schedules['slower'])
        result['combined_slowest_budget']=limit
        if errors:=rejection_reasons(limit):
            return dict(result,state='REFUSED_COMBINED_BUDGET',reason='; '.join(errors))
        request=request_for(bridge,constraints)
        response=call(request,'projected_connection_guard',allow_no_scene=True)
    if not response.valid:
        return dict(result,state='REFUSED_SPLINE',reason=response.reason)
    try:result['connection']=response_evidence(request,response,scene_snapshot(scene))
    except ValueError as error:return dict(result,state='REFUSED_SPLINE',reason=str(error))
    endpoint=deepcopy(scene)
    joints=endpoint.robot_state.joint_state
    closed=dict(zip(ARM,bridge.joint_trajectory.points[-1].positions,strict=True))
    joints.position=[closed.get(name,value) for name,value in zip(joints.name,joints.position,strict=True)]
    result['exit_delta_rad']=max(abs(a-b) for a,b in zip(arm_positions(endpoint),target,strict=True))
    replace_snapshot(endpoint)
    result['post_connection']={}
    for label in ('reference','slower'):
        request=request_for(schedules[label],constraints)
        response=call(request,label,allow_no_scene=True)
        try:result['post_connection'][label]=response_evidence(request,response,scene_snapshot(endpoint))
        except ValueError as error:return dict(result,state='REFUSED_FIXED_PATH',reason=str(error))
    return dict(result,state='PASS_READONLY_CONNECTION',continued=True,predicted_endpoint_only=True)


def replay(out, binary, params_file, scene, constraints, schedules, *, bridge=False, projection_probe=None):
    import rclpy
    from moveit_msgs.srv import GetPlanningScene
    from panda_manipulation_cpp.srv import RetimeArmTrajectory
    from rclpy.action.graph import get_action_names_and_types
    from rclpy.serialization import serialize_message

    rclpy.init()
    node = rclpy.create_node('certified_carry_readonly_replay')
    server = None
    snapshot = scene
    source_calls = []
    results = {}

    def get_scene(request, response):
        source_calls.append(request.components.components)
        response.scene = deepcopy(snapshot)
        return response

    def replace_snapshot(value):
        nonlocal snapshot
        snapshot=value

    def call(request, label, *, retime=False, allow_no_scene=False, prediction=False):
        before = len(source_calls)
        if prediction=='reachable_ik':
            require(reachable_client.wait_for_service(timeout_sec=2.),'native pre-place service unavailable')
        if prediction=='continuous':
            require(continuous_client.wait_for_service(timeout_sec=2.),'continuous descent service unavailable')
        service=(continuous_client if prediction=='continuous' else
                 reachable_client if prediction=='reachable_ik' else ik_client if prediction=='ik' else
                 prediction_client if prediction else retime_client if retime else client)
        future = service.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=12.)
        require(future.done() and future.result() is not None, 'spline service did not finish')
        response = future.result()
        calls=source_calls[before:]
        require(calls==[1023] or allow_no_scene and not response.valid and calls==[],
                'spline/retime service did not bind the full reconstructed scene')
        for suffix, msg in (('request', request), ('response', response)):
            (out/f'{label}_{suffix}.cdr').write_bytes(serialize_message(msg))
        return response

    try:
        node.create_service(GetPlanningScene,'/get_planning_scene',get_scene)
        until = time.monotonic()+1.
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
        require(node.get_node_names()==[node.get_name()], 'replay ROS domain is not isolated')
        with (out/'server.log').open('x') as log:
            server = subprocess.Popen([str(binary),'--ros-args','--params-file',str(params_file)],
                                      stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            client = node.create_client(RetimeArmTrajectory,SERVICE)
            require(client.wait_for_service(timeout_sec=15.), 'isolated spline service unavailable')
            until=time.monotonic()+2.
            while time.monotonic()<until and not verified_nodes(node.get_node_names(),node.get_name()):
                rclpy.spin_once(node,timeout_sec=.05)
            names=node.get_node_names()
            require(verified_nodes(names,node.get_name()), f'unexpected replay graph nodes: {names}')
            require(not get_action_names_and_types(node), 'action endpoint found in read-only replay')
            if projection_probe is not None:
                from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
                from panda_manipulation.low_attitude_transfer import SERVICE as LOW_ATTITUDE
                prediction_client=node.create_client(EvaluatePayloadPrediction,LOW_ATTITUDE)
                ik_client=node.create_client(EvaluatePayloadPrediction,'/evaluate_payload_prediction')
                reachable_client=node.create_client(EvaluatePayloadPrediction,'/evaluate_reachable_pre_place_ik')
                continuous_client=node.create_client(EvaluatePayloadPrediction,'/evaluate_continuous_loaded_descent')
                retime_client=node.create_client(RetimeArmTrajectory,'/retime_arm_trajectory')
                require(prediction_client.wait_for_service(timeout_sec=3.) and retime_client.wait_for_service(timeout_sec=3.),
                        'isolated prediction or retiming service unavailable')
                results=projection_probe(call)
            elif bridge:
                retime_client=node.create_client(RetimeArmTrajectory,'/retime_arm_trajectory')
                require(retime_client.wait_for_service(timeout_sec=3.), 'isolated retime service unavailable')
                results['connection']=bridge_trial(scene,schedules,constraints,call,replace_snapshot)
            else:
                for label, trajectory in schedules.items():
                    request=request_for(trajectory,constraints)
                    response=call(request,label)
                    results[label]=response_evidence(request,response,scene_snapshot(scene))
                snapshot = deepcopy(scene)
                joints = snapshot.robot_state.joint_state
                values = list(joints.position)
                values[list(joints.name).index(ARM[0])] += .01
                joints.position = values
                response = call(request_for(schedules['reference'],constraints),'moved_start')
                require(not response.valid and 'does not match measured scene joints' in response.reason,
                        'spline service admitted the shifted starting joints')
                results['moved_start'] = dict(refused=True,reason=response.reason)
    finally:
        if server is not None and server.poll() is None:
            os.killpg(server.pid,signal.SIGINT)
            try:server.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid,signal.SIGKILL)
                server.wait(timeout=5.)
        node.destroy_node()
        rclpy.shutdown()
    require(server is not None and server.returncode==0, 'spline service did not stop cleanly')
    return results


def main():
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--result-sha256',required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--entry-capture',type=Path,help='replay a connection from a different captured held start')
    parser.add_argument('--entry-result-sha256')
    parser.add_argument('--domain-id',type=int,default=231,choices=range(200,233))
    args = parser.parse_args()
    capture,out = args.capture.resolve(),args.output_dir.resolve()
    require(capture.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(ROOT/'artifacts/runs'),
            'use ignored local capture and output directories')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):
        os.environ.pop(key,None)
    config,commit,admission,scene,constraints,source,reference,slower,pair = read_capture(capture,args.result_sha256)
    entry=None
    require(bool(args.entry_capture)==bool(args.entry_result_sha256), 'entry capture and result hash must be given together')
    if args.entry_capture:
        require(args.entry_capture.resolve().is_relative_to(ROOT/'artifacts/runs'), 'use an ignored local entry capture')
        scene,entry=read_entry(args.entry_capture.resolve(),args.entry_result_sha256,admission)
    binary = ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/payload_prediction_server'
    binary_sha = digest(binary)
    require(binary_sha==config['prediction_build_profile_before']['targets']['payload_prediction_server']['installed_sha256'],
            'installed spline service binary differs from capture')
    params = model_parameters(admission,config)
    out.mkdir(exist_ok=False)
    params_file = out/'server.yaml'
    params_file.write_text(yaml.safe_dump({'payload_prediction_server':{'ros__parameters':params}}))
    results = replay(out,binary,params_file,scene,constraints,dict(original=source,reference=reference,slower=slower),bridge=entry is not None)
    summary = dict(capture_commit=commit,result_sha256=args.result_sha256,world_sha256=admission['world_sha256'],
                   server_binary_sha256=binary_sha,pair=pair,observations=results,physical_trials_added=0,
                   live_scene_admission=False,stable_acceptance_completed=False)
    if entry is not None:summary['entry']=entry
    text = json.dumps(summary,indent=2,allow_nan=False)+'\n'
    (out/'result.json').write_text(text)
    print(text,end='')


if __name__=='__main__':
    try:main()
    except (ValueError,KeyError,OSError,TypeError,IndexError,subprocess.CalledProcessError) as error:
        print('REFUSED: '+str(error),file=sys.stderr)
        raise SystemExit(1)
