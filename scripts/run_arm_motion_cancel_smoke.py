#!/usr/bin/env python3
"""Owned moving-arm stop probe; task/physics stay FAILED even if audit passes."""
import argparse,hashlib,json,subprocess
from pathlib import Path
import run_gazebo_physics_benchmark as physics
from panda_manipulation.arm_stop_feedback import PROBE_SPEC,STOP_SPEC,REASON,probe_errors,stop_errors
from panda_manipulation.arm_stop_clock import POLICY as STOP_CLOCK_POLICY
from panda_manipulation.computation_budget import result_readback_errors
from panda_manipulation.shared_numeric_limits import readback_errors as numeric_errors
from panda_manipulation import regression_scene
from panda_manipulation.rgbd_bridge_partition import EXIT_OPTION,ORDERED_EXIT_POLICIES

ROOT=physics.REPO_ROOT


def verify_capture(pipeline,stop,row,config):
    errors=probe_errors(pipeline)+stop_errors(stop)+result_readback_errors(pipeline)+numeric_errors(pipeline,config)
    try:
        event=pipeline['arm_action_deadline_events'][0]
        if (stop['probe_errors']!=probe_errors(pipeline) or stop['errors']!=stop_errors(stop)
                or stop['cancellation_goal_uuid']!=event['goal_uuid'] or stop['command_start_positions']!=event['probe_start']['positions']
                or stop['pipeline_state']!=pipeline['final_state'] or stop['failure_reason']!=pipeline['failure_reason']
                or stop['final_state']!=('FAILED' if stop_errors(stop) else 'SUCCESS')):
            errors.append('independent arm stop report differs from owned task evidence')
        if (row['final_state']!='FAILED' or row['pipeline_state']!='FAILED'
                or row['reason']!='pick pipeline failed: ompl_to_pre_grasp: '+REASON):
            errors.append('original arm cancellation failure was promoted or replaced')
        if not row.get('lifecycle',{}).get('strict_shutdown_verified'):
            errors.append('complete launch shutdown health was not verified')
    except (KeyError,TypeError,IndexError,AttributeError) as error:errors.append('arm stop binding missing: '+str(error))
    return errors


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--controlled-target-snapshot-file',type=Path,required=True)
    parser.add_argument('--owned-execute-trajectory',action='store_true')
    parser.add_argument('--regression-scene')
    parser.add_argument('--simulation-pacing-profile',choices=[regression_scene.PACED_055])
    parser.add_argument('--target-pose-acquisition-profile',choices=[regression_scene.TARGET_POSE_100_HZ])
    parser.add_argument(EXIT_OPTION,choices=ORDERED_EXIT_POLICIES)
    parser.add_argument('--eight-worker-profile-clock',type=Path,
                        help='opt into bounded hand, quintic release and verified eight-worker SDK')
    parser.add_argument('--stop-pad-urdf-sha256',default='')
    args=parser.parse_args();out=args.output_dir.resolve()
    if args.target_pose_acquisition_profile and not args.simulation_pacing_profile:
        parser.error('target pose acquisition requires the paced flat-pad stop profile')
    if args.simulation_pacing_profile and not (
            args.regression_scene and args.owned_execute_trajectory and
            args.eight_worker_profile_clock and args.stop_pad_urdf_sha256):
        parser.error('pacing requires the guarded flat-pad stop profile')
    if out.exists() or not out.is_relative_to(ROOT/'artifacts/runs'):parser.error('choose a new ignored artifacts/runs output')
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    if subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip():parser.error('commit source before capture')
    from panda_manipulation.controlled_target_snapshot import load_snapshot
    snapshot=load_snapshot(str(args.controlled_target_snapshot_file))
    sensor_before=None
    world=physics.DEFAULT_WORLD_PATH.read_bytes()
    if args.regression_scene:
        from panda_manipulation import sensor_runtime
        if (args.regression_scene not in {row['scene_id'] for row in regression_scene.scenes('fixed')}
                or not args.owned_execute_trajectory):
            parser.error('declared stop requires a fixed nominal scene and owned execution')
        base,scene=regression_scene.prepare_world(world,args.regression_scene,
            pacing=args.simulation_pacing_profile,target_pose=args.target_pose_acquisition_profile)
        world,world_binding,binding,sensor_before=sensor_runtime.prepare_capture_sensor(ROOT,base,'serialized','absolute_sdf')
        regression_scene.require_task_input(args.regression_scene,snapshot,world,commit)
    worker=bool(args.eight_worker_profile_clock)
    if args.stop_pad_urdf_sha256:
        from panda_manipulation.finger_contact_geometry import require_pad_stop
        try:
            require_pad_stop(snapshot,args.stop_pad_urdf_sha256,scene=args.regression_scene,
                             guarded=bool(worker and args.regression_scene and args.owned_execute_trajectory))
        except ValueError as error:parser.error(str(error))
    clock_record=effort_inputs=bridge_partition=None
    if worker:
        if sensor_before is None:
            parser.error('eight-worker arm stop requires a declared fixed scene')
        import controller_clock_diagnostic as clock
        from ament_index_python.packages import get_package_share_directory
        from panda_manipulation.hand_effort_runtime import TaskEffortRuntime
        from panda_manipulation.rgbd_bridge_partition import partition
        clock_record=clock.freeze(args.eight_worker_profile_clock)
        effort_inputs=TaskEffortRuntime.load_inputs()
        bridge_partition=partition((Path(get_package_share_directory('panda_manipulation'))/
                                    'config/gazebo_bridge.yaml').read_bytes())[2]
    out.mkdir(parents=True);manifest=physics.benchmark_source_manifest()
    for name in ('run_arm_motion_cancel_smoke.py','python_execution_lifecycle.py','run_mtc_gazebo_smoke.py',
                 'run_mtc_plan_smoke.py','check_ros_graph_smoke.py'):
        manifest['files']['scripts/'+name]=hashlib.sha256((ROOT/'scripts'/name).read_bytes()).hexdigest()
    if worker:
        name='scripts/controller_clock_diagnostic.py'
        manifest['files'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    digest=hashlib.sha256()
    for name,value in sorted(manifest['files'].items()):digest.update(name.encode()+b'\0'+value.encode()+b'\n')
    manifest.update(sha256=digest.hexdigest(),source_commit=commit)
    def write(name,value):(out/name).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    write('source_manifest.json',manifest);(out/'world.sdf').write_bytes(world)
    config=dict(scope='single development actual-arm cancel probe, not formal fault cohort',source_commit=commit,
        source_sha256=manifest['sha256'],timeout_s=240.,numeric_limits_policy='shared_planning_numeric_limits_v1',
        arm_action_deadline_policy='owned_arm_action_deadlines_v1',controlled_target_snapshot=snapshot,
        probe_contract=PROBE_SPEC,stop_contract=STOP_SPEC,task_failure_promoted=False,
        stop_clock_alignment_policy=STOP_CLOCK_POLICY,
        expected_task_state='FAILED',expected_physics_state='FAILED',require_clean_shutdown=True,
        world_sha256=hashlib.sha256((out/'world.sdf').read_bytes()).hexdigest())
    config['owned_execute_trajectory']=args.owned_execute_trajectory
    if sensor_before is not None:
        config.update(sensor_implementation='serialized',sensor_binding=binding,sensor_world_binding=world_binding,
                      selected_sensor_runtime_before=sensor_before,regression_scene=scene,
                      base_world_sha256=hashlib.sha256(base).hexdigest())
    if worker:
        config.update(probe_arm_cancellation=True,sdk_render_worker_profile='llvmpipe_workers_8',
            gripper_execution_policy='shared_hand_effort_execution_v2',hand_release_waveform='quintic_release_v1',
            controller_clock_diagnostic=clock_record,bounded_hand_installed_inputs=effort_inputs,
            rgbd_bridge_partition=bridge_partition)
    if args.stop_pad_urdf_sha256:
        config.update(finger_contact_profile='flat_pad_v1',stop_pad_urdf_sha256=args.stop_pad_urdf_sha256,verify_workcell_fk=True)
    if args.control_bridge_exit_policy is not None:
        config['control_bridge_exit_policy']=args.control_bridge_exit_policy
    write('experiment_config.json',config)
    row=physics.run_trial(1,240.,out,world_path=out/'world.sdf',planner_id='RRTConnectkConfigDefault',perception_mode='rgbd',
        loaded_path_precheck=True,grasp_candidate_policy='shared_palm_v1',gripper_command_policy='shared_hand_goals_v1',
        gripper_execution_policy='shared_hand_effort_execution_v2' if worker else 'shared_hand_execution_v1',
        hand_release_waveform='quintic_release_v1' if worker else 'linear',
        payload_contact_policy='shared_payload_contacts_v1',
        payload_recovery_policy='shared_failed_lift_recovery_v1',task_geometry_policy='shared_nominal_geometry_v1',
        controlled_target_snapshot_file=str(args.controlled_target_snapshot_file),
        start_scene_admission_policy='shared_start_scene_admission_v1',grasp_selection_policy='upright_cost_bias_v1',
        arm_timing_policy='shared_arm_timing_v1',computation_budget_policy='shared_task_computation_budget_v1',
        numeric_limits_policy='shared_planning_numeric_limits_v1',arm_action_deadline_policy='owned_arm_action_deadlines_v1',
        require_clean_shutdown=True,probe_arm_cancellation=True,owned_execute_trajectory=args.owned_execute_trajectory,
        selected_sensor_runtime=sensor_before,separate_rgbd_bridge=worker,controller_clock_diagnostic=clock_record,
        bounded_hand_installed_inputs=effort_inputs,sdk_render_worker_profile='llvmpipe_workers_8' if worker else 'stock',
        stop_pad_urdf_sha256=args.stop_pad_urdf_sha256,verify_workcell_fk=bool(args.stop_pad_urdf_sha256),
        finger_contact_profile='flat_pad_v1' if args.stop_pad_urdf_sha256 else 'stock',
        control_bridge_exit_policy=args.control_bridge_exit_policy)
    statuses=[v for line in (out/'trial_001.log').read_text().splitlines() if (v:=physics.parse_pipeline_status(line)) is not None]
    pipeline=next((v for v in reversed(statuses) if v.get('final_state') in ('SUCCESS','FAILED')),{})
    stop=row.get('independent_arm_stop');errors=verify_capture(pipeline,stop,row,config)
    sensor=row.get('selected_sensor_runtime')
    if sensor_before is not None and (not sensor or not sensor.get('verified') or sensor.get('frozen_runtime')!=sensor_before):
        errors.append('paired stop SDK sensor receipt missing or differs')
    result=dict(final_state='FAILED' if errors else 'SUCCESS',errors=errors,pipeline_result=pipeline,physical_row=row,
        independent_arm_stop=stop,task_failure_promoted=False,formal_fault_acceptance_completed=False)
    if sensor_before is not None:result['selected_sensor_runtime']=sensor
    if args.stop_pad_urdf_sha256:
        from panda_manipulation.admission_model import verify_terminal
        try:
            result['fk_replay']=verify_terminal(pipeline,out/'world.sdf','flat_pad_v1')
        except (OSError,ValueError,KeyError,TypeError,ImportError,RuntimeError) as error:
            errors.append('stop planning model replay: '+str(error))
            result['final_state']='FAILED'
    if worker:
        from panda_manipulation.rgbd_bridge_partition import verify_log
        try:
            result['observed_rgbd_bridge_partition']=verify_log((out/'trial_001.log').read_text().splitlines(),bridge_partition)
        except (OSError,ValueError,KeyError,TypeError) as error:
            errors.append('eight-worker split bridge: '+str(error))
            result['final_state']='FAILED'
    write('result.json',result)
    print(json.dumps(dict(final_state=result['final_state'],errors=errors,task_state=pipeline.get('final_state'),
        physics_state=row['final_state'],independent_stop_state=(stop or {}).get('final_state'),
        strict_shutdown_verified=row.get('lifecycle',{}).get('strict_shutdown_verified'))))
    return bool(errors)


if __name__=='__main__':raise SystemExit(main())
