"""Tests for the MoveIt Task Constructor planning smoke."""

import hashlib
import importlib.util
import json
from pathlib import Path
import re

import pytest


ROOT = Path(__file__).resolve().parents[3]


def load_runner():
    """Load the standalone runner without requiring it to be a package."""
    path = ROOT / 'scripts' / 'run_mtc_plan_smoke.py'
    spec = importlib.util.spec_from_file_location(
        'mtc_plan_smoke_runner', path
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def success_payload(task_profile='single_goal', scene_profile='none'):
    """Represent a fully audited result from the native MTC node."""
    multistage = task_profile == 'multistage'
    stage_count = 3 if multistage else 1
    return {
        'final_state': 'SUCCESS',
        'planning_framework': 'moveit_task_constructor',
        'task_profile': task_profile,
        'scene_profile': scene_profile,
        'start_state_source': 'fixed_joint_positions',
        'solution_count': 1,
        'scene_object_count': 2 if scene_profile == 'barrier' else 0,
        'motion_stage_count': stage_count,
        'stage_names': (
            ['move to pre-grasp', 'transfer above place', 'return home']
            if multistage else ['move to joint goal']
        ),
        'elapsed_s': 0.2,
        'trajectory_validation_passed': True,
        'validated_motion_stage_count': stage_count,
        'validated_waypoint_count': 40,
        'validated_sample_count': 120,
        'validation_max_joint_step_rad': 0.01,
        'maximum_stage_gap_rad': 0.00001,
        'barrier_endpoint_clearance_m': 0.02,
        'minimum_clearance_m': 0.002,
        'direct_transition_collisions': [False, True, False],
        'blocked_direct_transition_count': 1,
        'execution_performed': False,
        'physical_execution_verified': False,
    }


def test_mtc_cpp_target_uses_fixed_state_and_never_executes():
    """Require deterministic planning-only behavior in the C++ node."""
    source = (
        ROOT / 'src' / 'panda_manipulation_cpp' / 'src' / 'mtc_plan_smoke.cpp'
    ).read_text(encoding='utf-8')
    cmake = (
        ROOT / 'src' / 'panda_manipulation_cpp' / 'CMakeLists.txt'
    ).read_text(encoding='utf-8')
    package = (
        ROOT / 'src' / 'panda_manipulation_cpp' / 'package.xml'
    ).read_text(encoding='utf-8')

    assert 'mtc::stages::FixedState' in source
    assert 'moveit_msgs::msg::CollisionObject' in source
    assert 'direct_transition_collides' in source
    assert 'automatically_declare_parameters_from_overrides(true)' in source
    assert '"execution_performed\\\":false"' in source
    assert '.execute(' not in source
    assert 'add_executable(mtc_plan_smoke' in cmake
    assert 'moveit_task_constructor_core' in cmake
    assert '<depend>moveit_task_constructor_core</depend>' in package


def test_mtc_launch_is_headless_by_default_and_shuts_down_on_result():
    """Keep automation headless and bounded without control processes."""
    launch = (
        ROOT
        / 'src'
        / 'panda_manipulation'
        / 'launch'
        / 'mtc_plan_smoke.launch.py'
    ).read_text(encoding='utf-8')
    assert "'use_rviz',\n                default_value='false'" in launch
    assert 'OnProcessExit' in launch
    assert "Shutdown(reason='MTC smoke completed')" in launch
    assert 'strict_ompl_response_parameters(moveit_config.to_dict())' in launch
    assert '] = 0.001' not in launch
    assert "executable='move_group'" not in launch
    assert "executable='ros2_control_node'" not in launch


def measured_start_payload():
    return {
        'start_state_source': 'joint_states',
        'measured_start_verified': True,
        'initial_joint_names': [f'panda_joint{i}' for i in range(1, 8)] +
        ['panda_finger_joint1', 'panda_finger_joint2'],
        'initial_joint_positions': [0.1, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.04, 0.04],
        'measured_joint_positions': [0.1, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.04, 0.04],
        'maximum_bounds_adjustment': 0.0,
        'maximum_bounds_adjustment_limit': 1e-6,
        'initial_joint_velocities': [0.0] * 9,
        'joint_state_max_age_s': 0.5,
        'initial_header_age_s': 0.01,
        'initial_receipt_age_s': 0.001,
    }


def test_measured_start_readback_does_not_require_home_or_closed_fingers():
    runner = load_runner()
    payload = measured_start_payload()
    assert not runner.initial_joint_state_errors(payload, 'joint_states')
    assert runner.initial_joint_state_errors(payload)
    command = runner.build_command(
        'RRTConnectkConfigDefault', 'manipulation', 'baseline', False, 0.1,
        start_state_source='joint_states', use_sim_time=True,
    )
    assert 'start_state_source:=joint_states' in command
    assert 'use_sim_time:=true' in command


@pytest.mark.parametrize('key,value', [
    ('start_state_source', 'fixed_joint_positions'),
    ('measured_start_verified', False),
    ('measured_start_verified', 1),
    ('initial_joint_names', []),
    ('initial_joint_positions', [0.0] * 8),
    ('initial_joint_positions', [float('nan')] * 9),
    ('measured_joint_positions', []),
    ('measured_joint_positions', [float('nan')] * 9),
    ('measured_joint_positions', [0.0] * 9),
    ('maximum_bounds_adjustment', 0.01),
    ('maximum_bounds_adjustment', float('nan')),
    ('maximum_bounds_adjustment_limit', 0.01),
    ('initial_joint_velocities', []),
    ('initial_joint_velocities', [float('inf')] * 9),
    ('initial_joint_velocities', [0.03] * 7 + [0.0] * 2),
    ('initial_joint_velocities', [0.0] * 7 + [0.003] * 2),
    ('initial_joint_positions', [0.0] * 7 + [0.04, 0.03]),
    ('joint_state_max_age_s', float('nan')),
    ('joint_state_max_age_s', 0.0),
    ('joint_state_max_age_s', 1.1),
    ('initial_header_age_s', -0.01),
    ('initial_header_age_s', 0.51),
    ('initial_header_age_s', float('nan')),
    ('initial_receipt_age_s', 0.51),
])
def test_measured_start_rejects_invalid_or_unproven_feedback(key, value):
    payload = measured_start_payload()
    payload[key] = value
    assert load_runner().initial_joint_state_errors(payload, 'joint_states')


def test_measured_start_native_has_no_fallback_to_home():
    source = (ROOT / 'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert 'measured_joint_positions_ = measured.positions' in source
    assert 'initial.setVariablePositions(initial_joint_names_, bounded)' in source
    assert 'measured start rejected:' in source
    assert 'receipt_age <= max_age' in source
    assert 'initial.satisfiesBounds()' in source
    assert 'scene->checkCollision(initial_request, initial_collisions, initial)' in source
    launch = (ROOT / 'src/panda_manipulation/launch/mtc_plan_smoke.launch.py').read_text()
    assert 'measured-state smoke uses the existing robot visualization' in launch


def test_measured_start_permits_only_reported_tiny_bounds_correction():
    payload = measured_start_payload()
    payload['measured_joint_positions'][7:] = [0.040000001, 0.040000001]
    payload['maximum_bounds_adjustment'] = 1e-9
    assert not load_runner().initial_joint_state_errors(payload, 'joint_states')


def test_runner_extracts_and_validates_planning_only_result():
    """Reject execution or malformed outcome claims."""
    runner = load_runner()
    payload = success_payload()
    output = '[node] ' + json.dumps(payload, separators=(',', ':')) + '\n'
    parsed = runner.extract_result(output)
    assert parsed == payload
    assert runner.result_errors(parsed) == []

    parsed['execution_performed'] = True
    assert 'execution_performed' in runner.result_errors(parsed)[0]


def test_runner_requires_all_multistage_motion_stages():
    """Require a complete three-stage result for the MTC progression smoke."""
    runner = load_runner()
    payload = success_payload('multistage')
    assert runner.result_errors(payload, 'multistage') == []
    payload['motion_stage_count'] = 2
    assert 'motion_stage_count' in runner.result_errors(
        payload, 'multistage'
    )[-1]


def test_runner_requires_a_blocked_direct_path_in_barrier_scene():
    """Reject decorative obstacles that do not challenge a direct motion."""
    runner = load_runner()
    payload = success_payload('multistage', 'barrier')
    assert runner.result_errors(payload, 'multistage', 'barrier') == []
    payload['blocked_direct_transition_count'] = 0
    assert any('barrier must block' in error for error in runner.result_errors(
        payload, 'multistage', 'barrier'
    ))


@pytest.mark.parametrize('key,value', [
    ('trajectory_validation_passed', False),
    ('validated_motion_stage_count', 2),
    ('validated_sample_count', 0),
    ('validation_max_joint_step_rad', 0.02),
    ('maximum_stage_gap_rad', 0.002),
    ('barrier_endpoint_clearance_m', 0.005),
    ('minimum_clearance_m', 0.0),
    ('minimum_clearance_m', float('nan')),
    ('direct_transition_collisions', [True, False, False]),
    ('stage_names', [
        'return home', 'transfer above place', 'move to pre-grasp'
    ]),
])
def test_runner_rejects_incomplete_or_invalid_trajectory_audit(key, value):
    """Do not accept planner success when independent audit checks fail."""
    runner = load_runner()
    payload = success_payload('multistage', 'barrier')
    payload[key] = value
    assert runner.result_errors(payload, 'multistage', 'barrier')


@pytest.mark.parametrize('home_in_repo', (False, True))
def test_runner_sanitizes_machine_paths(monkeypatch, tmp_path, home_in_repo):
    """Keep both path labels when the test home contains or is contained by the repo."""
    runner = load_runner()
    repo, home = ((tmp_path / 'repo', tmp_path / 'repo' / 'isolated_home') if home_in_repo
                  else (tmp_path / 'home' / 'repo', tmp_path / 'home'))
    monkeypatch.setattr(runner, 'REPO_ROOT', repo)
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: home))
    output = f'{repo}/file\n{home}/.ros/log\n'
    sanitized = runner.sanitize_output(output)
    assert str(repo) not in sanitized
    assert str(home) not in sanitized
    assert '<repo>/file' in sanitized
    assert '<home>/.ros/log' in sanitized


def test_runner_source_manifest_is_relative_and_complete():
    """Bind evidence to all executable MTC source files."""
    runner = load_runner()
    manifest = runner.source_manifest()
    assert len(manifest['sha256']) == 64
    assert set(manifest['files']) == {
        path.as_posix() for path in runner.SOURCE_FILES
    }
    assert all(not Path(path).is_absolute() for path in manifest['files'])
    assert runner.RUNTIME_PACKAGES == (
        'moveit_core',
        'moveit_resources_panda_moveit_config',
        'moveit_task_constructor_core',
        'moveit_resources_panda_description',
        'geometric_shapes',
    )


def manipulation_payload():
    """Represent the complete audited planning-only manipulation contract."""
    runner = load_runner()
    payload = success_payload('manipulation', 'baseline')
    payload.update({
        'scene_object_count': 3,
        'motion_stage_count': 10,
        'validated_motion_stage_count': 10,
        'cartesian_motion_stage_count': 4,
        'gripper_motion_stage_count': 3,
        'attached_payload_motion_stage_count': 4,
        'stage_names': runner.MANIPULATION_MOTIONS,
        'payload_scene_events': ['attach payload', 'detach payload'],
        'validation_max_finger_step_m': 0.001,
        'gripper_open_position_m': 0.035,
        'planned_payload_lift_m': 0.10,
        'planned_placement_error_m': 0.001,
        'planned_home_error_rad': 0.00001,
    })
    return payload


def test_current_native_fixed_state_requires_actual_nine_joint_readback():
    runner = load_runner()
    payload = {
        'initial_joint_names': [f'panda_joint{i}' for i in range(1, 8)] +
                               ['panda_finger_joint1', 'panda_finger_joint2'],
        'initial_joint_positions': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.024, 0.024],
    }
    assert runner.initial_joint_state_errors(payload) == []
    assert runner.initial_joint_state_errors({})
    payload['initial_joint_positions'][-1] = 0.04
    assert runner.initial_joint_state_errors(payload)


def test_native_manipulation_has_real_mtc_stage_and_payload_semantics():
    """Require real stages with execution disabled by default and explicitly gated."""
    source = (
        ROOT / 'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp'
    ).read_text(encoding='utf-8')
    for stage in (
        'GenerateGraspPose', 'GeneratePlacePose', 'ComputeIK',
        'CartesianPath', 'JointInterpolationPlanner', 'ModifyPlanningScene',
    ):
        assert stage in source
    assert 'attachObject(payload, tool)' in source
    assert 'detachObject(payload, tool)' in source
    assert 'scene.isStateColliding(sample)' in source
    assert 'getVariableDefaultPositions("open", open_values)' in source
    assert 'dense Cartesian path deviates' in source
    assert '{"target_pose", "ik_frame"}' in source
    assert '.execute(' not in source
    assert 'declare_parameter("execute_task", false)' in source
    assert 'MTC execution requires simulated time' in source
    assert 'goal.controller_names = {"panda_arm_controller"}' in source
    assert 'physical_finger_trajectory(trajectory.joint_trajectory)' in source
    assert 'target moved beyond 5 mm before execution' in source
    execute_start = source.index('void execute_solution(')
    execute_prefix = source[execute_start:source.index('if (native_recovery_attempt_ == 0)', execute_start)]
    assert re.search(
        r'wait_for_active_controllers\(stock_pitch_\s*\?\s*panda_manipulation_cpp::ControllerGate::predispatch\s*:\s*'
        r'panda_manipulation_cpp::ControllerGate::usual\);',
        execute_prefix,
    )
    readiness = (ROOT / 'src/panda_manipulation_cpp/include/panda_manipulation_cpp/controller_readiness.hpp').read_text()
    assert 'panda_manipulation_cpp::wait_for_controller_readiness(client' in source
    assert 'controller.state == "active"' in readiness
    assert 'verify_motion_end(segment->trajectory()->getLastWayPoint())' in source
    assert 'timing.computeTimeStamps(timed, 0.15, 0.15)' in source
    assert 'audit_motion(*segment, *segment->start()->scene(), &timed)' in source
    launch = (
        ROOT / 'src/panda_manipulation/launch/mtc_plan_smoke.launch.py'
    ).read_text(encoding='utf-8')
    assert (
        'from panda_manipulation.scene_manager import DEFAULT_SCENE' in launch
    )
    assert "'mtc_manipulation_smoke' if '" in launch


def test_runner_accepts_complete_manipulation_audit():
    """Accept full task semantics only with an independent trajectory audit."""
    assert load_runner().result_errors(
        manipulation_payload(), 'manipulation', 'baseline',
    ) == []


@pytest.mark.parametrize('key,value', [
    ('cartesian_motion_stage_count', 3),
    ('gripper_motion_stage_count', 2),
    ('attached_payload_motion_stage_count', 0),
    ('payload_scene_events', ['attach payload']),
    ('trajectory_validation_passed', False),
    ('execution_performed', True),
    ('physical_execution_verified', True),
    ('solution_count', '1'),
    ('solution_count', None),
    ('solution_count', True),
    ('validated_sample_count', 10),
    ('planned_payload_lift_m', 0.01),
    ('planned_payload_lift_m', float('nan')),
    ('planned_placement_error_m', 0.02),
    ('planned_home_error_rad', 0.01),
    ('validation_max_finger_step_m', 0.01),
    ('gripper_open_position_m', 0.024),
    ('gripper_open_position_m', 0.041),
])
def test_runner_rejects_partial_manipulation_semantics(key, value):
    """Fail closed for partial, simulated-contact or malformed results."""
    payload = manipulation_payload()
    payload[key] = value
    assert load_runner().result_errors(payload, 'manipulation', 'baseline')


def test_manipulation_requires_the_shared_baseline_scene():
    """Do not accept a full task claim with an unaudited scene profile."""
    payload = manipulation_payload()
    payload['scene_profile'] = 'none'
    assert load_runner().result_errors(payload, 'manipulation', 'none')


@pytest.mark.parametrize('flag,value', [
    ('--timeout-s', 'nan'), ('--timeout-s', 'inf'),
    ('--hold-after-result-s', 'nan'), ('--hold-after-result-s', 'inf'),
])
def test_runner_rejects_nonfinite_runtime_bounds(flag, value):
    """Reject unbounded values before ROS startup or evidence creation."""
    with pytest.raises(SystemExit) as error:
        load_runner().main([flag, value])
    assert error.value.code == 2


@pytest.mark.parametrize('name', [
    'manipulation_01', 'manipulation_02', 'manipulation_03',
    'single_goal', 'barrier',
])
def test_frozen_manipulation_cohort_retains_audits_and_source_binding(name):
    """Keep complete results, regressions and scrubbed logs source-bound."""
    evidence = (
        ROOT / 'artifacts/baselines/m2_mtc_manipulation_plan_smoke_20260927'
    )
    run = evidence / name
    assert {path.name for path in run.iterdir()} == {
        'result.json', 'experiment_config.json', 'source_manifest.json',
        'run.events.txt',
    }
    result = json.loads((run / 'result.json').read_text())
    config = json.loads((run / 'experiment_config.json').read_text())
    manifest = json.loads((run / 'source_manifest.json').read_text())
    first_manifest = json.loads(
        (evidence / 'manipulation_01/source_manifest.json').read_text()
    )
    assert manifest == first_manifest
    assert len(manifest['files']) == 8
    combined = hashlib.sha256()
    for path, digest in sorted(manifest['files'].items()):
        assert len(digest) == 64
        combined.update(path.encode('utf-8') + b'\0')
        combined.update(digest.encode('ascii') + b'\n')
    assert combined.hexdigest() == manifest['sha256']
    assert config['source_sha256'] == manifest['sha256']
    assert config['planner_id'] == result['planner_id']
    assert load_runner().result_errors(
        result, config['task_profile'], config['scene_profile'],
    ) == []
    log = (run / 'run.events.txt').read_text(encoding='utf-8')
    assert 'geometric::RRTConnect' in log
    for path in ('/home/', '/mnt/c/Users', 'C:\\Users'):
        assert path not in log
    for path in (ROOT / 'docs/experiments.md', ROOT / 'docs/experiments.zh-CN.md'):
        assert evidence.name in path.read_text(encoding='utf-8')


def world_payload():
    """Represent geometry consumed by the world-mounted manipulation task."""
    from panda_manipulation.planning_world import collision_world_scene

    geometry = collision_world_scene(
        ROOT / 'src/panda_manipulation/worlds/panda_table.sdf',
        ROOT / 'src/panda_manipulation/urdf/panda_gz.urdf.xacro',
    )
    payload = manipulation_payload()
    payload.update({
        'scene_profile': 'gazebo_world',
        'scene_object_count': 10,
        'robot_model_frame': 'world',
        'scene_geometry': geometry,
        'geometry_validation_passed': True,
        'plane_probe_count': 4,
        'planned_final_payload_tilt_rad': 0.0,
        'direct_transfer_blocked': False,
        'direct_transfer_sample_count': 100,
        'direct_transfer_collision_pairs': [],
    })
    return payload, geometry


def test_runner_accepts_world_geometry_without_claiming_blockage():
    """A full collision-aware task need not have a blocked direct transfer."""
    payload, geometry = world_payload()
    assert load_runner().result_errors(
        payload, 'manipulation', 'gazebo_world', geometry,
    ) == []


@pytest.mark.parametrize('key,value', [
    ('scene_geometry', {}),
    ('scene_object_count', True),
    ('scene_object_count', 3),
    ('robot_model_frame', 'panda_link0'),
    ('geometry_validation_passed', False),
    ('plane_probe_count', 0),
    ('plane_probe_count', 4.0),
    ('planned_final_payload_tilt_rad', 0.1),
    ('direct_transfer_collision_pairs', ['obstacle - panda_hand']),
    ('direct_transfer_blocked', None),
    ('direct_transfer_blocked', 1),
    ('direct_transfer_sample_count', True),
    ('direct_transfer_sample_count', 0),
])
def test_runner_rejects_missing_world_parity_or_audit(key, value):
    """Do not accept decorative geometry or missing diagnostic evidence."""
    payload, geometry = world_payload()
    payload[key] = value
    assert load_runner().result_errors(
        payload, 'manipulation', 'gazebo_world', geometry,
    )


def test_runner_requires_independent_frozen_geometry():
    """Never validate parity only against geometry claimed by the node."""
    payload, _ = world_payload()
    assert load_runner().result_errors(
        payload, 'manipulation', 'gazebo_world',
    )


def test_world_command_forwards_frozen_world_and_challenge_destination():
    """Use a shared SDF and physical challenge place goal in native launch."""
    command = load_runner().build_command(
        'RRTConnectkConfigDefault', 'manipulation', 'gazebo_world', False,
        0.1, ROOT / 'world.sdf', 'center_tall_barrier',
    )
    assert f'world:={(ROOT / "world.sdf").resolve()}' in command
    assert 'place_x:=0.50' in command
    assert 'place_y:=-0.30' in command
    assert 'scene_profile:=gazebo_world' in command
    command = load_runner().build_command(
        'RRTConnectkConfigDefault', 'manipulation', 'gazebo_world', False,
        0.1, ROOT / 'world.sdf', 'center_tall_barrier', [0.45, -0.08, 0.041],
    )
    assert 'place_x:=0.45' in command
    assert 'place_y:=-0.08' in command
    assert 'place_y:=-0.30' not in command


def test_world_evidence_freezes_sdf_and_preserves_original(
    tmp_path, monkeypatch,
):
    """Bind final challenge geometry to a copy, retaining source hashes."""
    runner = load_runner()
    monkeypatch.setattr(runner, 'runtime_package_versions', lambda: {})
    source = ROOT / 'src/panda_manipulation/worlds/panda_table.sdf'
    original = source.read_bytes()
    output = tmp_path / 'world-run'
    manifest, path = runner.prepare_output(
        output, 'RRTConnectkConfigDefault', 'manipulation', 'gazebo_world',
        False, 0.1, source, 'positive_y_barrier',
    )
    config = json.loads((path / 'experiment_config.json').read_text())
    assert source.read_bytes() == original
    assert config['input_world_sha256'] == hashlib.sha256(original).hexdigest()
    assert config['world_sha256'] == hashlib.sha256(
        (path / 'world.sdf').read_bytes()
    ).hexdigest()
    assert config['world_sha256'] != config['input_world_sha256']
    assert config['source_sha256'] == manifest['sha256']
    assert config['place_position'] == [0.50, -0.30, 0.041]
    boxes = {box['id']: box for box in config['scene_geometry']['boxes']}
    assert boxes['target_cube']['pose_xyz'] == [0.54, -0.10, 0.04]
    assert boxes['obstacle_block']['size'] == [0.12, 0.20, 0.34]
    with pytest.raises(ValueError, match='not empty'):
        runner.prepare_output(
            output, 'RRTConnectkConfigDefault', 'manipulation',
            'gazebo_world', False, 0.1,
        )


@pytest.mark.parametrize('arguments', [
    ['--task-profile', 'manipulation', '--scene-profile', 'gazebo_world'],
    ['--world-path', 'test.sdf'],
    ['--challenge-scenario', 'center_tall_barrier'],
    ['--scene-profile', 'gazebo_world', '--output-dir', 'test-run'],
    ['--place-position', '0.45', '-0.08', '0.041'],
    ['--task-profile', 'manipulation', '--scene-profile', 'gazebo_world',
     '--output-dir', 'test-run', '--place-position', 'nan', '0', '0'],
])
def test_runner_rejects_unbound_world_options(arguments):
    """Reject invalid scene combinations before any process or file writes."""
    with pytest.raises(SystemExit) as error:
        load_runner().main(arguments)
    assert error.value.code == 2


def test_model_input_contract_rejects_missing_or_changed_assets():
    """Verify the sidecar signature against the label supplied to MTC."""
    runner = load_runner()
    inputs = {
        'schema_version': 1,
        'collision_urdf_sha256': '1' * 64,
        'planning_configuration_sha256': '2' * 64,
        'collision_mesh_files': {
            'package://moveit_resources_panda_description/f.stl': '3' * 64,
        },
    }
    inputs['sha256'] = hashlib.sha256(json.dumps(
        inputs, sort_keys=True, allow_nan=False,
    ).encode('utf-8')).hexdigest()
    payload = {'collision_model_input_sha256': inputs['sha256']}
    assert runner.model_input_errors(payload, inputs) == []
    assert runner.model_input_errors({}, inputs)
    changed = dict(inputs, schema_version=True)
    assert runner.model_input_errors(payload, changed)
    changed = dict(inputs, collision_mesh_files={})
    assert runner.model_input_errors(payload, changed)
    changed = dict(inputs, collision_urdf_sha256='4' * 64)
    assert runner.model_input_errors(payload, changed)
    changed = dict(inputs, collision_urdf_sha256=float('nan'))
    assert runner.model_input_errors(payload, changed)


@pytest.mark.parametrize('name', [
    'center_01', 'center_02', 'center_03',
    'positive_01', 'positive_02', 'positive_03',
    'negative_01', 'negative_02', 'negative_03',
    'rgbd_baseline_goal', 'invalid_default_goal',
    'legacy_baseline', 'single_goal', 'barrier',
])
def test_frozen_world_cohort_binds_geometry_models_and_expected_failures(
    name,
):
    """Retain every same-source attempt, including the unsafe place goal."""
    evidence = ROOT / 'artifacts/baselines/m2_mtc_gazebo_geometry_20260927'
    summary = json.loads((evidence / 'cohort_summary.json').read_text())
    assert summary['scope'] == 'planning_only_static_sdf_geometry'
    assert summary['all_gates_passed'] is True
    assert len(summary['rows']) == 14
    row = next(row for row in summary['rows'] if row['run'] == name)
    run = evidence / name
    config = json.loads((run / 'experiment_config.json').read_text())
    result = json.loads((run / 'result.json').read_text())
    manifest = json.loads((run / 'source_manifest.json').read_text())
    first = json.loads(
        (evidence / 'center_01/source_manifest.json').read_text()
    )
    assert manifest == first
    assert len(manifest['files']) == 13
    combined = hashlib.sha256()
    for path, digest in sorted(manifest['files'].items()):
        combined.update(path.encode('utf-8') + b'\0')
        combined.update(digest.encode('ascii') + b'\n')
    assert combined.hexdigest() == manifest['sha256']
    assert config['source_sha256'] == summary['source_sha256']
    assert manifest['sha256'] == summary['source_sha256']
    assert row['verified'] is True
    assert row['final_state'] == result['final_state']
    assert row['elapsed_s'] == result['elapsed_s']
    assert result['execution_performed'] is False
    assert result['physical_execution_verified'] is False
    files = {
        'result.json', 'experiment_config.json', 'source_manifest.json',
        'run.events.txt',
    }
    world = config['scene_profile'] == 'gazebo_world'
    if world:
        from panda_manipulation.planning_world import collision_world_scene

        files.update({'world.sdf', 'model_inputs.json'})
        world_sha = hashlib.sha256(
            (run / 'world.sdf').read_bytes()
        ).hexdigest()
        assert world_sha == config['world_sha256']
        expected = collision_world_scene(
            run / 'world.sdf',
            ROOT / 'src/panda_manipulation/urdf/panda_gz.urdf.xacro',
        )
        assert config['scene_geometry'] == expected
        assert result['scene_geometry'] == expected
        assert result['geometry_validation_passed'] is True
        assert result['plane_probe_count'] == 4
        inputs = json.loads((run / 'model_inputs.json').read_text())
        assert len(inputs['collision_mesh_files']) == 10
        assert load_runner().model_input_errors(result, inputs) == []
    assert {path.name for path in run.iterdir()} == files
    if name == 'invalid_default_goal':
        assert row['expected_success'] is False
        assert result['final_state'] == 'FAILED'
        assert 'place IK' in result['reason']
        assert 'static_auxiliary_obstacle - target_cube' in result['reason']
        assert config['place_position'] == [0.45, -0.16, 0.041]
    else:
        assert row['expected_success'] is True
        assert load_runner().result_errors(
            result, config['task_profile'], config['scene_profile'],
            config.get('scene_geometry'),
        ) == []
        if world:
            assert result['direct_transfer_blocked'] is False
            assert result['direct_transfer_collision_pairs'] == []
            assert config['grasp_pitch_families_deg'] == [
                0.0, -20.0, 20.0, -35.0, 35.0,
            ]
            assert config['grasp_yaw_sample_count'] == 8
    log = (run / 'run.events.txt').read_text(encoding='utf-8')
    for local in ('/home/', '/mnt/c/Users', 'C:\\Users'):
        assert local not in log
    for path in (ROOT / 'docs/experiments.md', ROOT / 'docs/experiments.zh-CN.md'):
        assert evidence.name in path.read_text(encoding='utf-8')
