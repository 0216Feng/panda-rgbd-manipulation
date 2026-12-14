"""Independent physical evidence remains mandatory for opt-in MTC execution."""
import copy
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest


def test_native_fixed_pad_launch_requires_registered_scene_hold_and_exact_peer(tmp_path):
    runner=load_runner()
    options=dict(peer_flat_pad_urdf_sha256='1'*64,native_services=True,verify_execution_scene=True,
        controlled_target_snapshot_file='/tmp/snapshot.json',observe_transfer_rotation=True,owned_execute_trajectory=True,
        placement_goal_xy=(.5,-.3),start_scene_admission_policy='shared_start_scene_admission_v1',verify_workcell_fk=True,
        native_center_stock_pinch=True,native_postplan_hold=True,stock_pitch_compensation=True,
        native_model_palm_clearance=True,native_release_midpoints=True,separate_rgbd_bridge=True,
        sdk_render_worker_profile='llvmpipe_workers_8',execution_policy='shared_hand_effort_execution_v2',
        hand_release_waveform='quintic_release_v1')
    with pytest.raises(ValueError):runner.launch_command(tmp_path,**options)
    for invalid in ({'native_postplan_hold':False},{'peer_flat_pad_urdf_sha256':'invalid'},
                    {'fixed_pad_scene':'obstacle.center_tall_barrier.01'},{'probe_arm_cancellation':True}):
        modified=dict(options,fixed_pad_scene='fixed.nominal.01')
        modified.update(invalid)
        with pytest.raises(ValueError):
            runner.launch_command(tmp_path,**modified)
    cmd=runner.launch_command(tmp_path,fixed_pad_scene='fixed.nominal.01',**options)
    assert {'fixed_pad_scene:=fixed.nominal.01','peer_flat_pad_urdf_sha256:='+'1'*64,
            'native_postplan_hold:=true'}<=set(cmd)


def test_native_pad_stop_prefix_does_not_enable_grasp_or_home_observers(tmp_path):
    runner=load_runner()
    params=dict(peer_flat_pad_urdf_sha256='1'*64,native_services=True,verify_execution_scene=True,
        controlled_target_snapshot_file='/tmp/snapshot.json',owned_execute_trajectory=True,
        start_scene_admission_policy='shared_start_scene_admission_v1',verify_workcell_fk=True,
        probe_arm_cancellation=True,separate_rgbd_bridge=True,sdk_render_worker_profile='llvmpipe_workers_8',
        execution_policy='shared_hand_effort_execution_v2',hand_release_waveform='quintic_release_v1')
    with pytest.raises(ValueError):runner.launch_command(tmp_path,**params)
    cmd=runner.launch_command(tmp_path,**params,pad_stop=True)
    assert 'native_arm_cancel_probe:=true' in cmd
    assert 'verify_workcell_fk:=true' in cmd and 'peer_flat_pad_urdf_sha256:='+'1'*64 in cmd
    assert not any(arg.startswith(('observe_payload_rotation:=','native_postplan_hold:=','fixed_pad_scene:=')) for arg in cmd)

ROOT = Path(__file__).resolve().parents[3]


def load_runner():
    sys.path.insert(0, str(ROOT / 'scripts'))
    spec = importlib.util.spec_from_file_location('mtc_gazebo_smoke', ROOT / 'scripts/run_mtc_gazebo_smoke.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_peer_model_override_never_changes_default_and_requires_ownership(tmp_path):
    runner=load_runner();digest='a'*64
    assert not any(a.startswith('peer_flat_pad_urdf_sha256:=') for a in runner.launch_command(tmp_path))
    with pytest.raises(ValueError):runner.launch_command(tmp_path,peer_flat_pad_urdf_sha256=digest)
    args=dict(native_services=True,owned_execute_trajectory=True,verify_execution_scene=True,observe_transfer_rotation=True,
              controlled_target_snapshot_file='/test/snapshot.json',placement_goal_xy=[.5,-.3],
              start_scene_admission_policy='shared_start_scene_admission_v1')
    assert 'peer_flat_pad_urdf_sha256:='+digest in runner.launch_command(tmp_path,peer_flat_pad_urdf_sha256=digest,**args)
    with pytest.raises(ValueError):runner.launch_command(tmp_path,peer_flat_pad_urdf_sha256='wrong',**args)


def evidence():
    runner = load_runner()
    positions = runner.HOME + [0.04, 0.04]
    result = {
        'final_state': 'SUCCESS', 'execute_task_requested': True,
        'execution_performed': True, 'physical_execution_verified': False,
        'execution_backend': 'moveit_arm_dual_finger_controller_adapter',
        'start_state_source': 'joint_states', 'measured_start_verified': True,
        'target_pose_source': 'detected_object_pose', 'detected_center_verified': True,
        'trajectory_validation_passed': True, 'geometry_validation_passed': True,
        'executed_home_verified': True, 'executed_stage_names': runner.planning.MANIPULATION_MOTIONS,
        'execution_validated_arm_stages': 7,
        'initial_joint_names': [f'panda_joint{i}' for i in range(1, 8)] + ['panda_finger_joint1', 'panda_finger_joint2'],
        'initial_joint_positions': positions, 'measured_joint_positions': positions,
        'initial_joint_velocities': [0.0] * 9, 'maximum_bounds_adjustment': 0.0,
        'maximum_bounds_adjustment_limit': 1e-6, 'joint_state_max_age_s': 0.5,
        'initial_header_age_s': 0.1, 'initial_receipt_age_s': 0.1,
        'execution_events': [{'event': 'controller_command', 'stage': stage}
                             for stage in runner.planning.MANIPULATION_MOTIONS],
    }
    validation = {'final_state': 'SUCCESS', 'lift_delta_m': 0.1, 'place_error_m': 0.01,
                  'final_tilt_deg': 0.1, 'initial_pose': [0.52, 0.0, 0.76], 'final_pose': [0.45, -0.08, 0.76]}
    samples = [{'position': [0.52, 0.0, z], 'orientation': [0.0, 0.0, 0.0, 1.0]} for z in (0.76, 0.86)]
    result['execution_events'].append({'event': 'controllers_active_verified'})
    result['execution_events'].extend({'event': 'measured_endpoint', 'stage': stage, 'positions': positions}
                                      for stage in runner.planning.MANIPULATION_MOTIONS)
    return runner, result, validation, samples, positions


def test_accepts_complete_independent_evidence():
    runner, result, validation, samples, positions = evidence()
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1) == []


def test_normal_execution_accepts_explicit_clear_cancellation_evidence():
    runner, result, validation, samples, positions = evidence()
    result.update(controller_stop_unconfirmed=False, controller_cancellations=[],
                  cancellation_acknowledged=False, cancellation_terminal_confirmed=False)
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1) == []


@pytest.mark.parametrize('key,value', [
    ('controller_stop_unconfirmed', True), ('controller_stop_unconfirmed', 0),
    ('controller_cancellations', [{}]), ('controller_cancellations', None),
    ('cancellation_acknowledged', True), ('cancellation_terminal_confirmed', True),
])
def test_normal_physical_success_cannot_hide_cancellation(key, value):
    runner, result, validation, samples, positions = evidence()
    result.update(controller_stop_unconfirmed=False, controller_cancellations=[],
                  cancellation_acknowledged=False, cancellation_terminal_confirmed=False)
    result[key] = value
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1)


def test_normal_execution_rejects_partial_cancellation_schema():
    runner, result, validation, samples, positions = evidence()
    result['controller_stop_unconfirmed'] = False
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1)


def test_launch_files_are_valid_python():
    for filename in ('mtc_plan_smoke.launch.py', 'mtc_gazebo_execution.launch.py'):
        path = ROOT / 'src/panda_manipulation/launch' / filename
        compile(path.read_text(), str(path), 'exec')


@pytest.mark.parametrize('key,value', [
    ('execution_performed', False), ('physical_execution_verified', True),
    ('executed_home_verified', False), ('executed_stage_names', []), ('execution_events', []),
    ('detected_center_verified', False), ('measured_start_verified', False),
])
def test_rejects_incomplete_or_self_certified_execution(key, value):
    runner, result, validation, samples, positions = evidence()
    result[key] = value
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1)


@pytest.mark.parametrize('key,value', [
    ('lift_delta_m', 0.01), ('place_error_m', 0.09), ('final_tilt_deg', 25),
    ('lift_delta_m', math.nan), ('place_error_m', '0.01'), ('final_state', 'FAILED'),
])
def test_rejects_unsafe_physical_metrics(key, value):
    runner, result, validation, samples, positions = evidence()
    validation[key] = value
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1)


def test_rejects_stale_or_nonfinite_feedback_and_bad_home():
    runner, result, validation, samples, positions = evidence()
    assert runner.execution_errors(result, validation, samples, 1.0, positions, 0.1)
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 1.0)
    bad = copy.deepcopy(samples)
    bad[1]['position'][2] = math.nan
    assert runner.execution_errors(result, validation, bad, 0.1, positions, 0.1)
    positions[0] = 0.1
    assert runner.execution_errors(result, validation, samples, 0.1, positions, 0.1)


@pytest.mark.parametrize('escalate,exit_code', [(False, 0), (True, 0), (False, 1)])
def test_cleanup_signals_parent_once_before_owned_group_escalation(monkeypatch, escalate, exit_code):
    runner = load_runner()
    sent, groups, waits = [], [], []
    process = SimpleNamespace(pid=123, returncode=None, send_signal=sent.append)
    process.poll = lambda: process.returncode

    def wait(timeout):
        waits.append(timeout)
        if escalate and len(waits) == 1:
            raise runner.subprocess.TimeoutExpired('ros2 launch', timeout)
        process.returncode = exit_code

    process.wait = wait
    monkeypatch.setattr(runner, 'owned_group_alive', lambda _: True)
    monkeypatch.setattr(runner, 'wait_owned_group_exit', lambda *_: True)
    monkeypatch.setattr(runner.os, 'killpg', lambda pid, sig: groups.append((pid, sig)))
    result = runner.stop_owned_group(process)
    assert sent == [runner.signal.SIGINT]
    assert groups == ([(123, runner.signal.SIGTERM)] if escalate else [])
    assert result['graceful_launch_exit'] is (not escalate and exit_code == 0)
    assert result['residual_owned_group'] is False


def test_cleanup_refuses_to_certify_residual_live_group(monkeypatch):
    runner = load_runner()
    groups = []
    process = SimpleNamespace(pid=123, returncode=0, poll=lambda: 0, wait=lambda **_: 0)
    monkeypatch.setattr(runner, 'owned_group_alive', lambda _: True)
    monkeypatch.setattr(runner, 'wait_owned_group_exit', lambda *_: False)
    monkeypatch.setattr(runner.os, 'killpg', lambda pid, sig: groups.append((pid, sig)))
    with pytest.raises(RuntimeError, match='still live'):
        runner.stop_owned_group(process)
    assert groups == [(123, runner.signal.SIGTERM), (123, runner.signal.SIGKILL)]


@pytest.mark.parametrize('listing,expected', [
    ('123 Z\n321 S\n', False), ('123 Sl\n321 Z\n', True), ('321 S\n', False),
])
def test_owned_group_check_ignores_zombies_and_unrelated_processes(monkeypatch, listing, expected):
    runner = load_runner()
    monkeypatch.setattr(runner.subprocess, 'run', lambda *_, **__: SimpleNamespace(stdout=listing))
    assert runner.owned_group_alive(SimpleNamespace(pid=123)) is expected


@pytest.mark.parametrize('debug', [False, True])
def test_debugger_is_opt_in_and_preserves_child_failure(debug):
    runner = load_runner()
    command = runner.launch_command(Path('/tmp/evidence with spaces'), debug)
    assert command[:2] == ['ros2', 'launch']
    assert command.count('--noninteractive') == 1
    assert command.index('--noninteractive') < command.index('panda_manipulation')
    assert 'world:=/tmp/evidence with spaces/world.sdf' in command
    assert ('--launch-prefix' in command) is debug
    assert ('sigterm_timeout:=30' in command) is debug
    if debug:
        prefix = command[command.index('--launch-prefix') + 1]
        assert '--return-child-result' in prefix
        assert command[command.index('--launch-prefix-filter') + 1] == 'move_group'


@pytest.mark.parametrize('enabled', [False, True])
def test_native_services_require_explicit_opt_in(enabled):
    runner = load_runner()
    command = runner.launch_command(Path('/tmp/evidence'), native_services=enabled)
    assert ('gazebo_server_backend:=native' in command) is enabled
    assert ('move_group_lifecycle_fix:=true' in command) is enabled


@pytest.mark.parametrize('code,response,expected', [
    (0, 'data: true\n', True), (0, 'data: false\n', False), (1, 'data: true\n', False),
    (0, '', False), (0, 'noise\ndata: true\n', False),
])
def test_cooperative_stop_requires_unambiguous_ack_in_owned_partition(monkeypatch, tmp_path, code, response, expected):
    runner = load_runner()
    log = tmp_path / 'launch.log'
    log.write_text('[INFO] [gzserver-1]: process has finished cleanly [pid 1]\n')
    environment = {'GZ_PARTITION': 'owned-test-partition'}
    calls = []

    def run(command, **kwargs):
        calls.append((command, kwargs))
        return SimpleNamespace(returncode=code, stdout=response, stderr='')

    monkeypatch.setattr(runner.subprocess, 'run', run)
    report = runner.stop_gazebo_service(environment, log)
    assert report['acknowledged'] is expected
    assert report['clean_exit_observed'] is expected
    assert calls[0][1]['env'] is environment
    assert calls[0][0][-2:] == ['--req', 'stop: true']
    assert calls[0][1]['timeout'] == 5


def test_cooperative_stop_timeout_is_recorded_not_certified(monkeypatch, tmp_path):
    runner = load_runner()

    def timeout(*_, **__):
        raise runner.subprocess.TimeoutExpired('gz service', 5)

    monkeypatch.setattr(runner.subprocess, 'run', timeout)
    report = runner.stop_gazebo_service({'GZ_PARTITION': 'owned'}, tmp_path / 'missing.log')
    assert report['acknowledged'] is False
    assert 'timed out' in report['error']
