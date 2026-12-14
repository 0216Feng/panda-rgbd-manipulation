#!/usr/bin/env python3
"""One real non-manipulation RGB-D source for explicit static-world controls."""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time
import traceback

import run_gazebo_physics_benchmark as physics
from run_mtc_gazebo_smoke import stop_gazebo_service, stop_owned_group
import check_ros_graph_smoke as graph
from panda_manipulation.controlled_target_snapshot import POLICY, canonical_id, validate_snapshot
from panda_manipulation import sensor_runtime
from panda_manipulation import regression_scene
from panda_manipulation.capture_log import NativeCaptureLog, POLICY as LOG_POLICY, readback_errors as log_storage_errors
from panda_manipulation.gazebo_stop_ack import CLIENT_SHA_KEY, SUPERVISOR_SHA_KEY
from panda_manipulation.rgbd_bridge_partition import (
    ORDERED_RECOVERY_RGBD_EXIT, ORDERED_TYPED_RGBD_EXIT_POLICIES, ORDERED_WARMED_RGBD_EXIT, exit_runtime,
)

ROOT=physics.REPO_ROOT
EXCEPTION_POLICY='source_acquisition_exception_provenance_v1'
SOURCE_EXIT_OPTION='--source-bridge-exit-policy'
SOURCE_EXIT_RUNTIME_KEY='source_bridge_exit'


def acquisition_exception_record(error,operation,elapsed_s):
    return dict(policy=EXCEPTION_POLICY,operation=operation,
        exception_type=type(error).__module__+'.'+type(error).__qualname__,message=str(error),
        errno=getattr(error,'errno',None),
        filename=str(error.filename) if getattr(error,'filename',None) is not None else None,
        filename2=str(error.filename2) if getattr(error,'filename2',None) is not None else None,
        elapsed_s=elapsed_s,traceback=''.join(traceback.format_exception(type(error),error,error.__traceback__)),
        retries_added=0,scope='handled acquisition exception, not setup/shutdown/result-write coverage')


def source_exit_contract(runtime):
    if SOURCE_EXIT_RUNTIME_KEY not in runtime:
        return None
    value = runtime[SOURCE_EXIT_RUNTIME_KEY]
    task_exit = exit_runtime(runtime)
    if not task_exit or task_exit['policy'] not in ORDERED_TYPED_RGBD_EXIT_POLICIES or value != task_exit:
        raise ValueError('frozen source exit requires the same warmed client and bridge identities')
    return value


def shutdown_source_capture(process, environment, log, ordered_exit, errors):
    order = {}
    if ordered_exit is not None:
        from python_execution_lifecycle import stop_ordered_bridges

        policy = ordered_exit['policy']
        options = {'warmed_stop': True}
        if policy == ORDERED_RECOVERY_RGBD_EXIT:
            options['recovery'] = True
        service = stop_gazebo_service(environment, log, process.pid, **options)
        try:
            order = stop_ordered_bridges(log, process.pid, environment, service, policy, acquisition_expected=False)
        except (OSError, ValueError, KeyError, TypeError) as error:
            errors.append('source ordered exit: '+str(error))
    else:
        service = stop_gazebo_service(environment, log, process.pid)
    cleanup = stop_owned_group(process, 15)
    cleanup.update(order)
    cleanup['gazebo_stop_service'] = service
    return cleanup


def source_shutdown_errors(health, cleanup, *, ordered_exit=None, log=''):
    errors=[]
    if not health.get('verified'):errors.append('source launch shutdown health failed')
    stop=cleanup.get('gazebo_stop_service',{})
    if not stop.get('acknowledged'):errors.append('source SDK Stop was not acknowledged')
    if not stop.get('clean_exit_observed'):errors.append('source SDK did not exit within original cooperative deadline')
    if cleanup.get('residual_owned_group') is not False:errors.append('source owned group cleanup not verified')
    if ordered_exit is not None:
        from python_execution_lifecycle import replay_ordered_exit
        try:
            bridges = ('ordered_control_bridge', 'ordered_rgbd_bridge')
            for name in bridges:
                record = cleanup.get(name, {})
                if not isinstance(record, dict) or record.get('verified') is not True:
                    detail = record.get('error', 'missing verification receipt') if isinstance(record, dict) else 'bad receipt'
                    raise ValueError(f'{name} not verified: {detail}')
            if (stop.get(CLIENT_SHA_KEY) != ordered_exit[CLIENT_SHA_KEY]
                    or stop.get(SUPERVISOR_SHA_KEY) != ordered_exit.get(SUPERVISOR_SHA_KEY)
                    or any(cleanup[k]['identity']['executable_sha256'] != ordered_exit['bridge_sha256']
                           for k in bridges)):
                raise ValueError('source Stop client or bridge executable identity differs')
            if not replay_ordered_exit(ordered_exit['policy'], cleanup, log, acquisition_expected=False):
                raise ValueError('source bridge exit was not verified')
        except (OSError, ValueError, KeyError, TypeError) as error:
            errors.append('source ordered exit: '+str(error))
    return errors


def source_motion_errors(text):
    markers=('Received new action goal','gazebo_ready_pose','gazebo_gripper_smoke_test','pick_plan_pipeline','mtc_manipulation_smoke')
    return ['unexpected manipulation activity in source capture'] if any(value in text for value in markers) else []


def source_initialization_complete(text):
    started=re.findall(r'\[INFO\] \[spawner-\d+\]: process started with pid \[(\d+)\]',text)
    finished=re.findall(r'\[INFO\] \[spawner-\d+\]: process has finished cleanly \[pid (\d+)\]',text)
    return len(started)==len(set(started))==len(finished)==3 and set(started)==set(finished)


def capture_launch_command(world, *, ordered_exit, observe_start):
    argv=['ros2','launch','--noninteractive','panda_manipulation','capture_controlled_rgbd.launch.py',f'world:={world}']
    if ordered_exit:
        argv.append('separate_rgbd_bridge:=true')
    if observe_start:
        argv+=['enable_start_scene_admission:=true','finger_contact_profile:=flat_pad_v1']
    return argv


def planned_source_binding(frozen_plan,scene_id,commit):
    from panda_manipulation import random_regression, prospective_scene_regression, goal_scene_regression,native_refresh_diagnostic,native_refresh_stress_diagnostic,calibration_contact_probe,open_reverse_probe,private_loaded_probe,post_lift_probe,upright_grasp_probe,upright_seed_first_probe,upright_yaw90_probe,endpoint_survey_probe,wrist_endpoint_probe,consistent_endpoint_probe
    if not isinstance(frozen_plan,dict) or not isinstance(frozen_plan.get('body'),dict):
        raise ValueError('acquisition plan envelope malformed')
    supported={random_regression.POLICY:random_regression,prospective_scene_regression.POLICY:prospective_scene_regression,
        goal_scene_regression.POLICY:goal_scene_regression,native_refresh_diagnostic.POLICY:native_refresh_diagnostic,
        native_refresh_stress_diagnostic.POLICY:native_refresh_stress_diagnostic,
        calibration_contact_probe.POLICY:calibration_contact_probe,open_reverse_probe.POLICY:open_reverse_probe,
        private_loaded_probe.POLICY:private_loaded_probe,post_lift_probe.POLICY:post_lift_probe,
        upright_grasp_probe.POLICY:upright_grasp_probe,upright_seed_first_probe.POLICY:upright_seed_first_probe,
        upright_yaw90_probe.POLICY:upright_yaw90_probe,endpoint_survey_probe.POLICY:endpoint_survey_probe,
        wrist_endpoint_probe.POLICY:wrist_endpoint_probe,consistent_endpoint_probe.POLICY:consistent_endpoint_probe}
    from panda_manipulation import contact_endpoint_probe, lateral_endpoint_probe
    supported[contact_endpoint_probe.POLICY]=contact_endpoint_probe
    supported[lateral_endpoint_probe.POLICY]=lateral_endpoint_probe
    from panda_manipulation import stock_obstacle_qualification
    supported[stock_obstacle_qualification.POLICY]=stock_obstacle_qualification
    from panda_manipulation import connected_obstacle_qualification
    supported[connected_obstacle_qualification.POLICY]=connected_obstacle_qualification
    from panda_manipulation import pitched_obstacle_qualification
    supported[pitched_obstacle_qualification.POLICY]=pitched_obstacle_qualification
    from panda_manipulation import settled_obstacle_qualification
    supported[settled_obstacle_qualification.POLICY]=settled_obstacle_qualification
    synced=settled_obstacle_qualification.scene_registry
    supported[synced.POLICY]=synced
    bounded=settled_obstacle_qualification.envelope_registry
    supported[bounded.POLICY]=bounded
    origin=settled_obstacle_qualification.origin_registry
    supported[origin.POLICY]=origin
    held=settled_obstacle_qualification.held_registry
    supported[held.POLICY]=held
    from panda_manipulation.bounded_obstacle_qualification import (
        registry as bounded_hand,quintic_registry,eight_worker_registry,eight_worker_nominal_registry,
        pad_qualification_registry,pad_formal_registry)
    supported[bounded_hand.POLICY]=bounded_hand
    supported[quintic_registry.POLICY]=quintic_registry
    supported[eight_worker_registry.POLICY]=eight_worker_registry
    supported[eight_worker_nominal_registry.POLICY]=eight_worker_nominal_registry
    supported[pad_qualification_registry.POLICY]=pad_qualification_registry
    supported[pad_formal_registry.POLICY]=pad_formal_registry
    from panda_manipulation import moving_stop_regression
    supported[moving_stop_regression.POLICY]=moving_stop_regression
    supported[moving_stop_regression.EIGHT_POLICY]=moving_stop_regression.eight
    supported[moving_stop_regression.PAD_STOP_POLICY]=moving_stop_regression.pad
    supported[moving_stop_regression.PAD_FORMAL_STOP_POLICY]=moving_stop_regression.pad
    protocol=supported.get(frozen_plan['body'].get('policy'))
    if protocol is None:raise ValueError('unsupported acquisition plan policy')
    binding=protocol.source_capture_binding(frozen_plan,scene_id)
    if binding['source_commit']!=commit:raise ValueError('acquisition plan source differs from current commit')
    return binding


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--sensor-implementation',choices=['stock','serialized'],default='stock')
    parser.add_argument('--sensor-binding',choices=['search_path','absolute_sdf'],default=None)
    parser.add_argument('--regression-scene',default=None)
    parser.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    parser.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    parser.add_argument('--acquisition-plan-file',type=Path,default=None)
    parser.add_argument(SOURCE_EXIT_OPTION, choices=ORDERED_TYPED_RGBD_EXIT_POLICIES)
    parser.add_argument('--observe-flat-pad-start',metavar='URDF_SHA256',help='development only: bind a static flat-pad scene and measured start to the RGB-D sample')
    args=parser.parse_args()
    if args.observe_flat_pad_start and (not re.fullmatch('[0-9a-f]{64}',args.observe_flat_pad_start) or
            not args.regression_scene or args.acquisition_plan_file is not None):
        parser.error('development start observation requires a declared scene, a model digest and no formal plan')
    out=args.output_dir.resolve()
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):
        parser.error('choose a new ignored output directory')
    git=['git','-c',f'safe.directory={ROOT}']
    if subprocess.check_output(git+['status','--porcelain'],cwd=ROOT,text=True).strip():
        parser.error('commit the source before acquisition')
    commit=subprocess.check_output(git+['rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    try:
        acquisition_binding=None
        ordered_exit=None
        if args.source_bridge_exit_policy:
            if (not args.regression_scene or args.sensor_implementation!='serialized'
                    or args.sensor_binding!='absolute_sdf'):
                raise ValueError('ordered source exit requires a declared serialized RGB-D scene')
            from owned_gazebo_attach import CONTROL_BRIDGE
            from panda_manipulation.gazebo_stop_ack import client_digest, installed_client, supervisor_digest
            client = installed_client(recovery=True) if args.source_bridge_exit_policy==ORDERED_RECOVERY_RGBD_EXIT else installed_client()
            ordered_exit=dict(policy=args.source_bridge_exit_policy,
                bridge_sha256=hashlib.sha256(CONTROL_BRIDGE.read_bytes()).hexdigest(),
                **{CLIENT_SHA_KEY:client_digest(client)})
            if args.source_bridge_exit_policy==ORDERED_RECOVERY_RGBD_EXIT:
                ordered_exit[SUPERVISOR_SHA_KEY]=supervisor_digest()
        source_plan=(json.loads(args.acquisition_plan_file.read_text())
                     if args.acquisition_plan_file is not None else None)
        frozen_plan,pose_plan_id=regression_scene.resolve_target_pose_acquisition(
            source_plan,args.regression_scene,pacing=args.simulation_pacing_profile,
            target_pose=args.target_pose_acquisition_profile)
        if args.acquisition_plan_file is not None:
            acquisition_binding=planned_source_binding(frozen_plan,args.regression_scene,commit)
        if args.simulation_pacing_profile:
            from panda_manipulation.finger_contact_geometry import (
                PAD_QUALIFICATION_POLICY, PAD_FORMAL_POLICY, PAD_STOP_POLICY, PAD_FORMAL_STOP_POLICY,
            )
            if (acquisition_binding is None or acquisition_binding['policy'] not in (
                    PAD_QUALIFICATION_POLICY,PAD_FORMAL_POLICY,PAD_STOP_POLICY,PAD_FORMAL_STOP_POLICY)):
                raise ValueError('pacing is restricted to a registered pad acquisition')
        regression_scene.require_capture_options(args.regression_scene,args.sensor_implementation,args.sensor_binding)
        selection=sensor_runtime.select_sensor_library(ROOT,args.sensor_implementation)
        runtime_before=sensor_runtime.freeze_sensor_runtime(selection)
        base_world,scene_binding=regression_scene.prepare_world(physics.DEFAULT_WORLD_PATH.read_bytes(),
            args.regression_scene,pacing=args.simulation_pacing_profile,target_pose=args.target_pose_acquisition_profile)
        world_bytes,world_binding,binding=sensor_runtime.prepare_sensor_world(base_world,selection,args.sensor_binding)
    except (OSError,ValueError,KeyError,TypeError) as error:parser.error(str(error))
    out.mkdir(parents=True)
    (out/'world.sdf').write_bytes(world_bytes)
    world_hash=hashlib.sha256((out/'world.sdf').read_bytes()).hexdigest()
    manifest=physics.benchmark_source_manifest()
    for relative in ('scripts/capture_controlled_rgbd_snapshot.py','scripts/run_mtc_gazebo_smoke.py',
                     'scripts/run_mtc_plan_smoke.py','scripts/check_ros_graph_smoke.py'):
        manifest['files'][relative]=hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()
    combined=hashlib.sha256()
    for name,digest in sorted(manifest['files'].items()): combined.update(name.encode()+b'\0'+digest.encode()+b'\n')
    manifest.update(sha256=combined.hexdigest(),source_commit=commit)
    (out/'source_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    environment=sensor_runtime.sensor_environment(physics.isolated_trial_environment(0),selection)
    config=dict(policy='controlled_rgbd_sensor_capture_v1',source_commit=commit,source_sha256=manifest['sha256'],
        base_world_sha256=hashlib.sha256(base_world).hexdigest(),world_sha256=world_hash,world_binding=world_binding,
        sensor_binding=binding,sensor_selection=selection,sensor_runtime_before=runtime_before,
        acquisition_timeout_s=120,debugger_observer_interference=False,
        exception_provenance_policy=EXCEPTION_POLICY,
        capture_log_policy=LOG_POLICY,
        initialization_gate='three_owned_spawner_clean_exits_v1',
        regression_scene=scene_binding,
        source_scope='action-free RGB-D observations, not physical task or fresh detection replay',
        isolation={key:environment[key] for key in ('ROS_DOMAIN_ID','GZ_PARTITION')})
    if acquisition_binding is not None:config['acquisition_binding']=acquisition_binding
    if pose_plan_id is not None:config['target_pose_acquisition_plan_id']=pose_plan_id
    if ordered_exit is not None:config[SOURCE_EXIT_RUNTIME_KEY]=ordered_exit
    if args.observe_flat_pad_start:config['development_start_model']=args.observe_flat_pad_start
    (out/'experiment_config.json').write_text(json.dumps(config,indent=2,allow_nan=False)+'\n')
    os.environ.update({key:environment[key] for key in ('ROS_DOMAIN_ID','GZ_PARTITION')})
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node('controlled_rgbd_snapshot_collector',
        parameter_overrides=[Parameter('use_sim_time',value=True)])
    poses,diagnostics={},{}
    samples=[]
    errors=[]
    acquisition_exceptions=[]

    def pose(message):
        stamp=message.header.stamp.sec*1000000000+message.header.stamp.nanosec
        p,q=message.pose.position,message.pose.orientation
        poses[stamp]=dict(publication_header=dict(frame_id=message.header.frame_id,stamp_ns=stamp),
          pose=dict(frame_id=message.header.frame_id,position=dict(x=p.x,y=p.y,z=p.z),
                    orientation=dict(x=q.x,y=q.y,z=q.z,w=q.w)),received_monotonic_s=time.monotonic(),
          header_age_s=node.get_clock().now().nanoseconds*1e-9-stamp*1e-9)
        if len(poses)>100: poses.pop(next(iter(poses)))

    def diagnostic(message):
        try:
            value=json.loads(message.data)
            if value.get('state')=='DETECTED' and 'input_lineage' in value:
                diagnostics[value['input_lineage']['pose_publication_stamp_ns']]=value
                if len(diagnostics)>100: diagnostics.pop(next(iter(diagnostics)))
        except (ValueError,KeyError,TypeError): pass

    node.create_subscription(PoseStamped,'/detected_object_pose',pose,10)
    node.create_subscription(String,'/rgbd_target_detection',diagnostic,10)
    command=capture_launch_command(out/'world.sdf',ordered_exit=ordered_exit is not None,
                                   observe_start=bool(args.observe_flat_pad_start))
    start_client=None
    if args.observe_flat_pad_start:
        from std_srvs.srv import Trigger
        start_client=node.create_client(Trigger,'/shared_start_scene_admission')
    started=time.monotonic()
    cleanup={}
    publisher=[]
    snapshot=None
    sdk_sensor=None
    initialization_verified=False
    with NativeCaptureLog(out/'launch.log') as log:
        live_log=log.path
        process=subprocess.Popen(command,cwd=ROOT,env=environment,stdout=log.stream,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            used=set()
            operation='acquisition_loop'
            while time.monotonic()-started<120:
                operation='spin_once'
                rclpy.spin_once(node,timeout_sec=.1)
                operation='pair_original_observations'
                for stamp in sorted(set(poses)&set(diagnostics)):
                    if stamp in used: continue
                    used.add(stamp)
                    sample=deepcopy(poses[stamp]); sample['detection']=deepcopy(diagnostics[stamp])
                    if (sample['publication_header']['frame_id']=='panda_link0' and 0<=sample['header_age_s']<=.5
                            and all(math.isfinite(n) for n in sample['pose']['position'].values())):
                        samples.append(sample)
                        samples=samples[-10:]
                if len(samples)>=10:
                    operation='read_startup_log'
                    startup_log=live_log.read_text()
                    if source_initialization_complete(startup_log) and (start_client is None or start_client.service_is_ready()):
                        operation='query_pose_publishers'
                        publisher=[dict(node_name=p.node_name,node_namespace=p.node_namespace,topic_type=p.topic_type,
                                        endpoint_gid=bytes(p.endpoint_gid).hex())
                                   for p in node.get_publishers_info_by_topic('/detected_object_pose')]
                        break
                operation='poll_source_launch'
                if process.poll() is not None: break
            operation='read_final_initialization_log'
            initialization_verified=source_initialization_complete(live_log.read_text())
            if not initialization_verified:errors.append('source controller initialization did not finish cleanly')
            if len(publisher)!=1 or publisher[0]['node_name']!='rgbd_target_pose_estimator':
                errors.append('unique actual RGB-D pose publisher missing')
            operation='read_motion_log'
            motion_log=live_log.read_text()
            operation='construct_snapshot'
            body=dict(policy=POLICY,schema_version=1,source='captured_rgbd_markerless',source_commit=commit,
                      world_sha256=world_hash,samples=samples,selected_pose=samples[-1]['pose'] if samples else {},
                      publisher=publisher,fresh_detection_claimed=False,orientation_source='known_upright_box_prior',
                      manipulation_action_commanded=bool(source_motion_errors(motion_log)))
            if acquisition_binding is not None:body['acquisition_binding']=acquisition_binding
            snapshot=dict(snapshot_id=canonical_id(body),body=body)
            operation='validate_snapshot'
            try: validate_snapshot(snapshot)
            except (ValueError,KeyError,TypeError,IndexError) as error:
                errors.append(str(error))
                acquisition_exceptions.append(acquisition_exception_record(error,operation,time.monotonic()-started))
            operation='write_snapshot'
            (out/'snapshot.json').write_text(json.dumps(snapshot,indent=2,allow_nan=False)+'\n')
            if start_client is not None:
                from panda_manipulation.start_scene_admission import replay_readback
                from panda_manipulation.controlled_target_snapshot import static_joint_input_skews
                operation='observe_static_scene_and_start'
                future=start_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node,future,timeout_sec=3.)
                if not future.done() or future.result() is None:raise ValueError('static start observation timed out')
                ans=future.result();obs=json.loads(ans.message)
                (out/'start_admission.json').write_text(json.dumps(obs,indent=2,allow_nan=False)+'\n')
                if not ans.success:raise ValueError('start admission refused: '+str(obs.get('reason')))
                replay_readback(obs)
                static_joint_input_skews(obs['joint_state']['stamp_ns'],samples[-1])
                if obs['world_sha256']!=world_hash or obs['robot_description_sha256']!=args.observe_flat_pad_start:
                    raise ValueError('world or flat-pad model differs')
            operation='read_owned_sdk_sensor'
            sdk_sensor=sensor_runtime.read_owned_sdk_sensor(live_log,process.pid,environment,runtime_before)
            operation='write_owned_sdk_sensor'
            (out/'owned_sdk_sensor.json').write_text(json.dumps(sdk_sensor,indent=2,allow_nan=False)+'\n')
        except (OSError,ValueError,TypeError,KeyError,RuntimeError) as error:
            errors.append('source acquisition: '+str(error))
            acquisition_exceptions.append(acquisition_exception_record(error,operation,time.monotonic()-started))
        finally:
            cleanup=shutdown_source_capture(process,environment,live_log,ordered_exit,errors)
            log.confirm_writer_stopped(cleanup.get('residual_owned_group') is False)
            node.destroy_node(); rclpy.try_shutdown()
    try:
        final_log=log.read_path.read_bytes()
        final_text=final_log.decode('utf-8')
    except (OSError,UnicodeError) as error:
        errors.append('capture log unavailable after shutdown: '+str(error));final_log=b'';final_text=''
    errors.extend(log_storage_errors(log.report,final_log))
    health=graph.shutdown_report(final_text,cleanup['graceful_launch_exit'])
    shutdown_errors=source_shutdown_errors(health,cleanup,ordered_exit=ordered_exit,log=final_text)
    errors.extend(shutdown_errors)
    motion_errors=source_motion_errors(final_text)
    errors.extend(motion_errors)
    file_errors=sensor_runtime.runtime_file_errors(runtime_before)
    errors.extend('source runtime: '+value for value in file_errors)
    if sdk_sensor is None:errors.append('actual owned SDK sensor selection not verified')
    health.update(gazebo_stop_acknowledged=cleanup['gazebo_stop_service']['acknowledged'],
        gazebo_clean_exit_observed=cleanup['gazebo_stop_service']['clean_exit_observed'],
        verified=not shutdown_errors)
    (out/'cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
    result=dict(final_state='FAILED' if errors else 'SUCCESS',errors=errors,source_commit=commit,
                exception_provenance_policy=EXCEPTION_POLICY,acquisition_exceptions=acquisition_exceptions,
                capture_log=log.report,
                snapshot_id=snapshot['snapshot_id'] if snapshot else None,world_sha256=world_hash,source_snapshot=snapshot,
                base_world_sha256=config['base_world_sha256'],world_binding=world_binding,sensor_binding=binding,
                sensor_selection=selection,actual_sdk_sensor=sdk_sensor,sensor_runtime_before=runtime_before,
                sensor_files_unchanged=not file_errors,strict_shutdown_verified=not shutdown_errors,
                debugger_observer_interference=False,manipulation_action_commanded=bool(motion_errors),
                initialization_verified=initialization_verified,
                shutdown_health=health,elapsed_s=time.monotonic()-started,physical_task_trial=False)
    if acquisition_binding is not None:result['acquisition_binding']=acquisition_binding
    if ordered_exit is not None:result[SOURCE_EXIT_RUNTIME_KEY]=ordered_exit
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(final_state=result['final_state'],errors=errors,snapshot_id=result['snapshot_id'],
                          acquisition_exceptions=acquisition_exceptions),indent=2))
    return 1 if errors else 0


if __name__=='__main__': raise SystemExit(main())
