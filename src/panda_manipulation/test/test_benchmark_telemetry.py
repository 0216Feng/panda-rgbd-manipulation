"""Verify diagnostic launch wiring without starting ROS or Gazebo."""

import importlib.util
import argparse
from pathlib import Path

import pytest


def test_checkpoint_config_rejects_changed_parameters(runner, tmp_path):
    args = argparse.Namespace(csv=str(tmp_path / "results.csv"), resume=False,
                              grasp_pitch_offset_deg=-15, loaded_path_precheck=True)
    runner.guard_checkpoint_config(args)
    source = tmp_path / "results.csv.source.json"
    assert source.exists()
    source_data = runner.json.loads(source.read_text())
    assert len(source_data["sha256"]) == 64
    assert all(not Path(name).is_absolute() for name in source_data["files"])
    checkpoint = Path(args.csv)
    checkpoint.write_text("original results")
    with pytest.raises(ValueError, match="already exists"):
        runner.guard_checkpoint_config(args)
    args.resume = True
    runner.guard_checkpoint_config(args)
    args.grasp_pitch_offset_deg = -20
    with pytest.raises(ValueError, match="differs"):
        runner.guard_checkpoint_config(args)
    assert checkpoint.read_text() == "original results"


def test_legacy_checkpoint_requires_new_output(runner, tmp_path):
    checkpoint = tmp_path / "old.csv"
    checkpoint.write_text("historical results")
    args = argparse.Namespace(csv=str(checkpoint), resume=True)
    with pytest.raises(ValueError, match="missing"):
        runner.guard_checkpoint_config(args)
    assert checkpoint.read_text() == "historical results"


def test_resume_rejects_source_change(runner, monkeypatch, tmp_path):
    fingerprint = {"schema_version":1, "sha256":"a" * 64, "files":{"a.py":"b" * 64}}
    monkeypatch.setattr(runner, "benchmark_source_manifest", lambda:fingerprint)
    args = argparse.Namespace(csv=str(tmp_path / "results.csv"), resume=False, trials=1)
    runner.guard_checkpoint_config(args)
    Path(args.csv).write_text("results")
    args.resume = True
    fingerprint = {"schema_version":1, "sha256":"c" * 64, "files":{"a.py":"d" * 64}}
    with pytest.raises(ValueError, match="differs"):
        runner.guard_checkpoint_config(args)


def test_source_manifest_includes_cpp_runtime_and_build_definition(runner):
    files = runner.benchmark_source_manifest()["files"]
    assert "src/panda_manipulation_cpp/CMakeLists.txt" in files
    assert (
        "src/panda_manipulation_cpp/src/trajectory_metrics_node.cpp"
        in files
    )
    assert "src/panda_manipulation_cpp/srv/EvaluatePayloadPrediction.srv" in files
    assert "src/panda_manipulation_cpp/msg/ConditionedPlanReport.msg" in files


@pytest.mark.parametrize("message", [
    "Planning ompl_to_pre_grasp -> pre_grasp_pose with RRTConnectkConfigDefault.",
    "Executing gripper_open through /panda_hand_controller/follow_joint_trajectory.",
    "Executing return_home.",
])
def test_pipeline_activity_is_task_owned(runner, message):
    line = f"[pick_plan_pipeline-17] [INFO] [1.0] [gazebo_pick_pipeline]: {message}\n"
    assert runner.parse_pipeline_activity(line) == message
    assert runner.parse_pipeline_activity(line.replace(
        "[gazebo_pick_pipeline]:", "[move_group]:"
    )) is None


def test_startup_verdict_is_not_active_task_progress(runner):
    line = '[gazebo_pick_pipeline]: {"final_state": "WAITING"}'
    assert runner.parse_pipeline_activity(line) is None
    assert runner.parse_pipeline_activity(
        "[gazebo_pick_pipeline]: Waiting for /joint_states."
    ) is None


@pytest.mark.parametrize("action", ["controller action", "gripper action"])
def test_timeout_distinguishes_startup_from_execution(runner, action):
    stale = {"final_state": "WAITING", "failure_reason": f"{action} not available"}
    startup = runner.trial_timeout_reason(120.0, stale, None)
    assert startup.startswith("infrastructure startup timeout:")
    active = runner.trial_timeout_reason(120.0, stale, "Executing return_home.")
    assert active == (
        "trial timed out after 120s; last task activity: Executing return_home."
    )
    assert "not available" not in active


@pytest.mark.parametrize("state", ["SUCCESS", "FAILED"])
def test_pipeline_verdict_does_not_replace_physical_validation(runner, state):
    reason = runner.trial_timeout_reason(
        180.0, {"final_state": state, "failure_reason": "probe result"},
        "Executing return_home.",
    )
    assert f"pipeline reported {state}; physical validation missing" in reason
    assert reason.endswith("probe result")


def test_timeout_without_any_progress_remains_failure(runner):
    assert runner.trial_timeout_reason(120.0, None, None) == (
        "trial timed out after 120s"
    )


@pytest.fixture
def runner(monkeypatch):
    script = Path(__file__).resolve().parents[3] / "scripts/run_gazebo_physics_benchmark.py"
    spec = importlib.util.spec_from_file_location("physics_runner_telemetry_test", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "stop_gazebo_world", lambda _: None)
    return module


def capture_launch(runner, monkeypatch, log_dir, enabled, timeout_s=30.0, **options):
    captured = []

    class LaunchCaptured(Exception):
        pass

    def capture(command, **kwargs):
        captured.extend(command)
        raise LaunchCaptured()

    monkeypatch.setattr(runner.subprocess, "Popen", capture)
    with pytest.raises(LaunchCaptured):
        runner.run_trial(1, timeout_s, log_dir, 0.55, 0.0,
                         transfer_diagnostics=enabled, **options)
    return captured


def test_diagnostics_disabled_by_default(runner, monkeypatch, tmp_path):
    command = capture_launch(runner, monkeypatch, tmp_path, False)
    assert not any("transfer_diagnostics" in arg for arg in command)
    assert list(tmp_path.iterdir()) == []


def test_guarded_fixed_pad_lower_launcher_reaches_ros_without_relaxing_collision_checks(runner,monkeypatch,tmp_path):
    from contextlib import nullcontext
    from hashlib import sha256
    import controller_clock_diagnostic as clock
    from panda_manipulation import controlled_target_snapshot as snapshot, sensor_runtime

    world=sha256(runner.DEFAULT_WORLD_PATH.read_bytes()).hexdigest()
    monkeypatch.setattr(snapshot,'load_snapshot',lambda *args:dict(body=dict(world_sha256=world)))
    monkeypatch.setattr(sensor_runtime,'runtime_file_errors',lambda *args:[])
    monkeypatch.setattr(sensor_runtime,'sensor_environment',lambda env,*args:env)
    monkeypatch.setattr(clock,'isolated_child_environment',lambda env,*args:nullcontext(env))
    options=dict(require_clean_shutdown=True,owned_execute_trajectory=True,perception_mode='rgbd',
        selected_sensor_runtime={'selected_sensor':{}},controller_clock_diagnostic={'profile':'stub'},
        bounded_hand_installed_inputs={'inputs':'stub'},sdk_render_worker_profile='llvmpipe_workers_8',
        controlled_target_snapshot_file=str(tmp_path/'snapshot.json'),task_geometry_policy='shared_nominal_geometry_v1',
        start_scene_admission_policy='shared_start_scene_admission_v1',verify_workcell_fk=True,
        payload_contact_policy='shared_payload_contacts_v1',gripper_command_policy='shared_hand_goals_v1',
        gripper_execution_policy='shared_hand_effort_execution_v2',hand_release_waveform='quintic_release_v1',
        grasp_candidate_policy='shared_palm_v1',grasp_selection_policy='outside_complete_geometry_score_v1',
        placement_goal_xy=(.5,-.3),loaded_path_precheck=True,observe_home_feedback=True,
        outside_branch_proposals=True,physical_trace_path=str(tmp_path/'trace.json'),center_stock_pinch=True,
        model_palm_clearance=True,online_outside_connection=True,outside_shape_timing=True,
        outside_release_midpoints=True,stock_pitch_compensation=True,settled_transfer_handoff=True,
        require_scene_handoff=True,bound_transfer_derivatives=True,use_scene_origin=True,enable_held_dispatch=True,
        compact_held_read=True,batched_held_tail=True,held_gc_boundary=True,separate_rgbd_bridge=True,
        finger_contact_profile='flat_pad_v1')
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('unsafe scope launched'))
    for invalid,reason in [({},'stock correction'),({'fixed_pad_scene':'obstacle.positive_y_barrier.01'},'guarded nominal'),
                           ({'fixed_pad_scene':'fixed.nominal.01','batched_held_tail':False},'guarded nominal')]:
        with pytest.raises(ValueError,match=reason):
            runner.run_trial(1,240.,tmp_path,**dict(options,**invalid))
    command=capture_launch(runner,monkeypatch,tmp_path,False,timeout_s=240.,
                           **options,fixed_pad_scene='fixed.nominal.01')
    assert {'fixed_pad_diagnostic:=true','fixed_pad_scene:=fixed.nominal.01','finger_contact_profile:=flat_pad_v1',
            'enable_held_dispatch:=true','owned_execute_trajectory:=true'} <= set(command)
    assert 'cartesian_avoid_collisions:=false' not in command


@pytest.mark.parametrize('strict', [False, True])
def test_parent_only_shutdown_explicitly_requests_signal_forwarding(runner, monkeypatch, tmp_path, strict):
    command = capture_launch(runner, monkeypatch, tmp_path, False, require_clean_shutdown=strict)
    assert ('--noninteractive' in command) is strict
    if strict:
        assert command.count('--noninteractive') == 1
        assert command.index('--noninteractive') < command.index('panda_manipulation')


@pytest.mark.parametrize('policy',['unknown','python_owned_attachment_pose_calibration_v2'])
def test_full_pose_calibration_requires_explicit_controlled_context_before_launch(runner,monkeypatch,tmp_path,policy):
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('launched invalid pose calibration'))
    with pytest.raises(ValueError):
        runner.run_trial(1,30.,tmp_path,owned_attachment_calibration_policy=policy)


@pytest.mark.parametrize('execution_policy',['shared_hand_execution_v1','shared_hand_effort_execution_v2'])
def test_full_pose_calibration_option_reaches_the_pipeline_with_shared_execution(runner,monkeypatch,tmp_path,execution_policy):
    import hashlib
    import panda_manipulation.controlled_target_snapshot as snapshot
    monkeypatch.setattr(snapshot,'load_snapshot',lambda *args:dict(body=dict(world_sha256=hashlib.sha256(runner.DEFAULT_WORLD_PATH.read_bytes()).hexdigest())))
    command=capture_launch(runner,monkeypatch,tmp_path,False,require_clean_shutdown=True,
        payload_contact_policy='shared_payload_contacts_v1',task_geometry_policy='shared_nominal_geometry_v1',
        controlled_target_snapshot_file=str(tmp_path/'unit_snapshot.json'),start_scene_admission_policy='shared_start_scene_admission_v1',
        gripper_execution_policy=execution_policy,gripper_command_policy='shared_hand_goals_v1',
        grasp_candidate_policy='shared_palm_v1',loaded_path_precheck=True,observe_home_feedback=True,
        owned_attachment_calibration_policy='python_owned_attachment_pose_calibration_v2')
    assert 'owned_attachment_calibration_policy:=python_owned_attachment_pose_calibration_v2' in command
    assert f'gripper_execution_policy:={execution_policy}' in command


@pytest.mark.parametrize('enabled,margin,direct,settling,disturbance',[(False,'none',False,'none','none'),(True,'none',False,'none','none'),(True,'hand_payload_goal_margin_5mm_v1',False,'none','none'),(False,'none',True,'none','none'),(False,'none',True,'shared_payload_settling_reset_v2','none'),(False,'none',False,'shared_payload_settling_reset_v2','settling_x025n_050ms_v1')])
@pytest.mark.parametrize('execution_policy',['shared_hand_execution_v1','shared_hand_effort_execution_v2'])
def test_explicit_ompl_diagnostic_selects_existing_route_without_duplicate_arguments(runner,monkeypatch,tmp_path,enabled,margin,direct,settling,disturbance,execution_policy):
    import hashlib
    import panda_manipulation.controlled_target_snapshot as snapshot
    monkeypatch.setattr(snapshot,'load_snapshot',lambda *args:dict(body=dict(world_sha256=hashlib.sha256(runner.DEFAULT_WORLD_PATH.read_bytes()).hexdigest())))
    command=capture_launch(runner,monkeypatch,tmp_path,False,require_clean_shutdown=True,
        payload_contact_policy='shared_payload_contacts_v1',task_geometry_policy='shared_nominal_geometry_v1',
        controlled_target_snapshot_file=str(tmp_path/'unit_snapshot.json'),start_scene_admission_policy='shared_start_scene_admission_v1',
        gripper_execution_policy=execution_policy,gripper_command_policy='shared_hand_goals_v1',
        grasp_candidate_policy='shared_palm_v1',loaded_path_precheck=True,observe_home_feedback=True,
        owned_attachment_calibration_policy='python_owned_attachment_pose_calibration_v2',perception_mode='rgbd',
        numeric_limits_policy='shared_planning_numeric_limits_v1',computation_budget_policy='shared_task_computation_budget_v1',
        arm_timing_policy='shared_arm_timing_v1',owned_execute_trajectory=True,ompl_pre_place_diagnostic=enabled,
        loaded_placement_margin_policy=margin,timeout_s=240.,direct_place_diagnostic=direct,payload_settling_policy=settling,
        settling_disturbance_profile=disturbance,physical_trace_path=str(tmp_path/'trace.json') if disturbance!='none' else '')
    selected=[arg for arg in command if arg.startswith('use_cartesian_pre_place_transfer:=')]
    assert selected==[f"use_cartesian_pre_place_transfer:={'false' if enabled or direct else 'true'}"]
    assert ('direct_place_diagnostic:=true' in command) is direct
    assert (f'payload_settling_policy:={settling}' in command) is (settling!='none')
    assert (f'settling_disturbance_profile:={disturbance}' in command) is (disturbance!='none')
    assert command.count('use_ompl_for_place:=true')==1
    assert 'cartesian_avoid_collisions:=false' not in command
    assert (f'loaded_placement_margin_policy:={margin}' in command) is (margin!='none')


@pytest.mark.parametrize('policy',['unknown','hand_payload_goal_margin_5mm_v1'])
def test_margin_screening_cannot_start_as_an_undeclared_normal_trial(runner,monkeypatch,tmp_path,policy):
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('launched undeclared margin trial'))
    with pytest.raises(ValueError):runner.run_trial(1,30.,tmp_path,loaded_placement_margin_policy=policy)


@pytest.mark.parametrize('value',[True,1,'true'])
def test_ompl_route_diagnostic_rejects_unguarded_or_nonboolean_selection_before_launch(runner,monkeypatch,tmp_path,value):
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('launched invalid route diagnostic'))
    with pytest.raises(ValueError):runner.run_trial(1,30.,tmp_path,ompl_pre_place_diagnostic=value)


@pytest.mark.parametrize('value', [True,1,'true'])
def test_direct_diagnostic_rejects_unguarded_or_nonboolean_selection(runner,monkeypatch,tmp_path,value):
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('invalid diagnostic launched'))
    with pytest.raises(ValueError):runner.run_trial(1,30.,tmp_path,direct_place_diagnostic=value)


@pytest.mark.parametrize('profile',['unknown','settling_x025n_050ms_v1'])
def test_settling_fault_cannot_launch_without_explicit_guarded_execution(runner,monkeypatch,tmp_path,profile):
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('unguarded settling fault launched'))
    with pytest.raises(ValueError):runner.run_trial(1,30.,tmp_path,settling_disturbance_profile=profile)


def test_diagnostics_repeated_trial_has_unique_paths(runner, monkeypatch, tmp_path):
    commands = [capture_launch(runner, monkeypatch, tmp_path, True) for _ in range(2)]
    paths = []
    for command in commands:
        assert "enable_transfer_diagnostics:=true" in command
        csv = next(arg.split(":=", 1)[1] for arg in command
                   if arg.startswith("transfer_diagnostics_csv_path:="))
        summary = next(arg.split(":=", 1)[1] for arg in command
                       if arg.startswith("transfer_diagnostics_summary_path:="))
        assert Path(csv).parent.is_dir()
        assert Path(csv).parent == Path(summary).parent
        assert Path(csv).parent.parent == tmp_path.resolve()
        paths.append(csv)
    assert paths[0] != paths[1]


def test_loaded_path_switch_and_grasp_offset_are_forwarded(runner, monkeypatch, tmp_path):
    command = capture_launch(runner, monkeypatch, tmp_path, False,
                             loaded_path_precheck=True, grasp_height_offset=0.110,
                             grasp_pitch_offset_deg=10.0,
                             perception_mode="rgbd")
    effective = dict(arg.split(":=", 1) for arg in command if ":=" in arg)
    assert effective["enable_loaded_path_precheck"] == "true"
    assert effective["enable_place_endpoint_precheck"] == "true"
    assert effective["enable_grasp_candidate_prevalidation"] == "true"
    assert float(effective["grasp_height_offset"]) == 0.110
    assert float(effective["grasp_pitch_offset_deg"]) == 10.0


def test_clearance_gate_enables_candidate_prevalidation(runner, monkeypatch, tmp_path):
    command = capture_launch(runner, monkeypatch, tmp_path, False,
                             min_obstacle_clearance_m=.005)
    effective = dict(arg.split(":=", 1) for arg in command if ":=" in arg)
    assert effective["enable_grasp_candidate_prevalidation"] == "true"
    assert float(effective["grasp_candidate_min_obstacle_clearance_m"]) == .005


@pytest.mark.parametrize("margin", [-.001, float("nan"), float("inf")])
def test_invalid_clearance_gate_rejected_before_process_start(runner, monkeypatch, tmp_path, margin):
    monkeypatch.setattr(runner.subprocess, "Popen", lambda *args, **kwargs: pytest.fail("launched"))
    with pytest.raises(ValueError, match="finite and nonnegative"):
        runner.run_trial(1, 30., tmp_path, min_obstacle_clearance_m=margin)


@pytest.mark.parametrize("arguments", [
    ["--grasp-pitch-offset-deg", "10"],
    ["--grasp-pitch-offset-deg", "21", "--loaded-path-precheck"],
    ["--grasp-pitch-offset-deg", "nan", "--loaded-path-precheck"],
])
def test_pitch_requires_bounded_angle_and_complete_precheck(runner, monkeypatch, arguments):
    monkeypatch.setattr(runner.sys, "argv", ["benchmark"] + arguments)
    with pytest.raises(SystemExit) as exc:
        runner.main()
    assert exc.value.code == 2


@pytest.mark.parametrize("value", ["0", "-0.1", "nan", "inf"])
def test_invalid_grasp_offset_rejected_before_launch(runner, monkeypatch, value):
    monkeypatch.setattr(runner.sys, "argv", ["benchmark", "--grasp-height-offset", value])
    with pytest.raises(SystemExit) as exc:
        runner.main()
    assert exc.value.code == 2
