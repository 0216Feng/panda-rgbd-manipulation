from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.native_hand_cancel import REASON, NativeHandStopObserver, probe_errors, capture_errors
from panda_manipulation.hand_stop_feedback import PROBE_SPEC
from panda_manipulation.hand_cancellation import POLICY as CANCEL_POLICY
from panda_manipulation.shared_hand_execution import SPEC, POLICY, command, audit_samples, ARM_JOINTS, JOINTS
from test_home_feedback import HOME


def native():
    start = HOME + [.04, .04]
    audit = dict(event='hand_path_audit', stage='open gripper', measured_positions=start[:],
                 target=.035, samples=audit_samples(start, .035), collision_policy_modified=False)
    audit['validated_samples'] = len(audit['samples'])
    entry = dict(event='controller_command', stage='open gripper', execution_policy=POLICY,
                 measured_positions=start[:], measured_velocities=[0.] * 9,
                 header_age_s=.01, receipt_age_s=.01, **command(start[-2:], .035))
    record = dict(policy=CANCEL_POLICY, requested=True, stage='open gripper', original_reason=REASON,
                  action_name='/panda_hand_controller/follow_joint_trajectory', goal_uuid=list(range(16)),
                  ack_goal_uuids=[list(range(16))], ack_return_code=0, acknowledged=True,
                  terminal_goal_uuid=list(range(16)), terminal_status=5, terminal_error_code=0,
                  ack_wait_s=5., terminal_wait_s=5., ack_elapsed_s=.01, terminal_elapsed_s=.02,
                  transport_errors=[], errors=[], verified=True, physical_stop_verified=False)
    return dict(final_state='FAILED', reason=REASON, failure_reason=REASON,
                native_hand_cancel_probe=True, native_hand_cancel_probe_contract=deepcopy(PROBE_SPEC),
                native_hand_cancel_probe_observation=dict(start_fingers=[.04, .04],
                    positions=HOME + [.039, .039], velocities=[0.] * 7 + [-.003, -.003],
                    displacement_m=[.04-.039, .04-.039], header_age_s=.01, receipt_age_s=.01, elapsed_s=.5),
                execute_task_requested=True, execution_performed=True, physical_execution_verified=False,
                controller_stop_unconfirmed=False, cancellation_acknowledged=True, cancellation_terminal_confirmed=True,
                gripper_execution_policy=POLICY, shared_hand_execution_contract=deepcopy(SPEC),
                gripper_command_policy='shared_hand_goals_v1', gripper_goal_positions_m=[.035, .024, .035],
                grasp_candidate_policy='shared_palm_v1', execution_backend='moveit_arm_dual_finger_controller_adapter',
                start_state_source='joint_states', measured_start_verified=True,
                target_pose_source='detected_object_pose', detected_center_verified=True,
                trajectory_validation_passed=True, geometry_validation_passed=True, scene_profile='gazebo_world',
                execution_stage='open gripper', executed_stage_names=[], execution_validated_arm_stages=0,
                executed_home_verified=False, controller_cancellations=[record],
                execution_events=[dict(event='controllers_active_verified'),
                    dict(event='scene_applied', payload_attached=False), audit, entry,
                    dict(event='hand_controller_result', stage='open gripper', action_status=5,
                         error_code=0, success=False, action_failure_promoted=False)])


def observed(data=None):
    observer = NativeHandStopObserver()
    observer.on_result(native() if data is None else data, 10.)
    for i in range(6):
        stamp = 1000000000 + i * 150000000
        message = NS(name=ARM_JOINTS + JOINTS, position=HOME + [.039, .039], velocity=[0.] * 9,
                     header=NS(stamp=NS(sec=stamp // 1000000000, nanosec=stamp % 1000000000)))
        observer.on_joint(message, 10. + .15 * i, stamp * 1e-9 + .01)
    return observer


def physical():
    return dict(final_state='FAILED', pipeline_state='FAILED', reason='pick pipeline failed: ' + REASON)


def test_probe_verifies_raw_native_events_without_promoting_task_or_inventing_commands():
    data = native()
    report = observed(data).tick(11.)
    assert probe_errors(data) == capture_errors(data, report, physical()) == []
    assert report['final_state'] == 'SUCCESS' and report['pipeline_state'] == 'FAILED'
    assert report['execution_modified'] is False and report['observer_source'] == 'native_ros_read_only'
    assert 'gripper_command_history' not in data
    json.dumps(report, allow_nan=False)


@pytest.mark.parametrize('path,value', [
    ('final_state', 'SUCCESS'), ('execution_performed', False), ('controller_stop_unconfirmed', True),
    ('native_hand_cancel_probe', False), ('executed_home_verified', True), ('execution_validated_arm_stages', 1),
    ('executed_stage_names', ['approach']), ('failure_reason', 'another failure'),
    ('gripper_goal_positions_m', [.04, .024, .04]), ('measured_start_verified', False),
    ('trajectory_validation_passed', False), ('shared_hand_execution_contract.hand_goal_retries', 1),
    ('native_hand_cancel_probe_contract.minimum_motion_m', 0.),
    ('controller_cancellations.0.ack_goal_uuids', [[0] * 16]),
    ('controller_cancellations.0.terminal_goal_uuid', [0] * 16),
    ('controller_cancellations.0.terminal_status', 4), ('controller_cancellations.0.terminal_error_code', None),
    ('controller_cancellations.0.ack_elapsed_s', 5.001), ('controller_cancellations.0.transport_errors', ['failure']),
    ('controller_cancellations.0.physical_stop_verified', True),
    ('execution_events.1.payload_attached', True), ('execution_events.2.samples', []),
    ('execution_events.2.validated_samples', 0), ('execution_events.2.collision_policy_modified', True),
    ('execution_events.3.goal_time_tolerance_s', 5.), ('execution_events.3.header_age_s', .501),
    ('execution_events.3.measured_velocities', [.03] + [0.] * 8),
    ('execution_events.4.success', True), ('execution_events.4.action_failure_promoted', True),
    ('native_hand_cancel_probe_observation.start_fingers', [.039, .039]),
    ('native_hand_cancel_probe_observation.displacement_m', [.001, .001]),
    ('native_hand_cancel_probe_observation.elapsed_s', 2.001),
    ('native_hand_cancel_probe_observation.receipt_age_s', .501),
])
def test_native_fault_evidence_rejects_tampering(path, value):
    data = native()
    parent = data
    parts = path.split('.')
    for name in parts[:-1]:
        parent = parent[int(name)] if isinstance(parent, list) else parent[name]
    parent[parts[-1]] = value
    assert probe_errors(data)


@pytest.mark.parametrize('kind', ['retry', 'arm_command', 'completed', 'endpoint', 'order', 'missing_active', 'one_finger'])
def test_probe_rejects_continued_motion_or_missing_actual_trigger(kind):
    data = native()
    events = data['execution_events']
    if kind in ('retry', 'arm_command'):
        extra = deepcopy(events[3])
        if kind == 'arm_command':
            extra['stage'] = 'approach'
        events.append(extra)
    elif kind in ('completed', 'endpoint'):
        events.append(dict(event='motion_completed' if kind == 'completed' else 'measured_endpoint'))
    elif kind == 'order':
        events[2], events[3] = events[3], events[2]
    elif kind == 'missing_active':
        events.pop(0)
    else:
        trigger = data['native_hand_cancel_probe_observation']
        trigger['positions'][-1] = .04
        trigger['displacement_m'][-1] = 0.
    assert probe_errors(data)


@pytest.mark.parametrize('kind', ['uuid', 'source', 'reason', 'state', 'start', 'shadow_errors', 'moving', 'drift', 'stale'])
def test_independent_feedback_is_raw_bound_and_keeps_shared_stationarity_gates(kind):
    data, report = native(), observed().finish(11.)
    if kind == 'uuid':
        report['cancellation_goal_uuid'] = [0] * 16
    elif kind == 'source':
        report['observer_source'] = 'controller'
    elif kind == 'reason':
        report['failure_reason'] = 'another failure'
    elif kind == 'state':
        report['pipeline_state'] = 'SUCCESS'
    elif kind == 'start':
        report['command_start_fingers'] = [.041, .041]
    elif kind == 'shadow_errors':
        report['probe_errors'] = ['hidden failure']
    elif kind == 'moving':
        report['samples'][-1]['velocities'][8] = .0021
    elif kind == 'drift':
        report['samples'][-1]['positions'][7] -= .00011
    else:
        report['latest_receipt_age_s'] = .501
    assert capture_errors(data, report, physical())


def test_freezes_first_terminal_and_independent_window_and_never_accepts_missing_feedback():
    observer = observed()
    observer.on_result(dict(final_state='SUCCESS'), 10.9)
    report = observer.tick(11.)
    assert report == observer.finish(12.) and report['pipeline_state'] == 'FAILED'
    assert capture_errors(native(), NativeHandStopObserver().finish(11.), physical())
    assert capture_errors(native(), report, dict(final_state='SUCCESS', pipeline_state='SUCCESS'))


def test_probe_is_opt_in_and_cannot_be_admitted_with_home_observer_or_legacy_policies():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    import run_mtc_gazebo_smoke as runner
    out = Path('/tmp/native-cancel')
    assert not any('native_hand_cancel_probe' in v for v in runner.launch_command(out))
    assert 'native_hand_cancel_probe:=true' in runner.launch_command(out, probe_hand_cancellation=True)
    for flags in ([], ['--native-services', '--require-clean-shutdown', '--observe-home-feedback']):
        with pytest.raises(SystemExit) as error:
            runner.main(['--output-dir', str(out), '--probe-hand-cancellation'] + flags)
        assert error.value.code == 2


def test_stale_installed_native_executable_is_rejected_before_capture(tmp_path, monkeypatch):
    import hashlib
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from run_mtc_gazebo_smoke import bind_native_build_binary
    import run_mtc_gazebo_smoke as runner
    binary = tmp_path / 'build/panda_manipulation_cpp/mtc_manipulation_smoke'
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'fresh build with rpath')
    installed = tmp_path / 'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/mtc_manipulation_smoke'
    installed.parent.mkdir(parents=True)
    installed.write_bytes(b'old install')
    def normalize(args, **kwargs):
        assert args[0] == 'cmake' and args[2] == '-P' and kwargs['check'] and kwargs['timeout'] == 5
        assert args[3] == str(tmp_path / 'scripts/normalize_native_install.cmake')
        Path(args[1].removeprefix('-DBINARY=')).write_bytes(b'fresh build')
    monkeypatch.setattr(runner.subprocess, 'run', normalize)
    profile = dict(targets=dict(mtc_manipulation_smoke=dict(installed_sha256=hashlib.sha256(b'old install').hexdigest())))
    with pytest.raises(ValueError, match='differs from installed'):
        bind_native_build_binary(profile, tmp_path)
    target = profile['targets']['mtc_manipulation_smoke']
    target['installed_sha256'] = hashlib.sha256(b'fresh build').hexdigest()
    with pytest.raises(ValueError, match='differs from installed'):
        bind_native_build_binary(profile, tmp_path)
    installed.write_bytes(b'fresh build')
    bound = bind_native_build_binary(profile, tmp_path)['targets']['mtc_manipulation_smoke']
    assert bound['normalized_build_sha256'] == target['installed_sha256']
    assert bound['build_binary_sha256'] == hashlib.sha256(binary.read_bytes()).hexdigest()
    assert bound['build_install_normalization'] == 'cmake_rpath_remove_v1'
    assert binary.read_bytes() == b'fresh build with rpath'


@pytest.mark.parametrize('case', ('matching','foreign','stale_profile','missing'))
def test_native_symlink_install_requires_exact_build_target_and_current_hash(tmp_path,monkeypatch,case):
    import hashlib
    import run_mtc_gazebo_smoke as runner
    name='mtc_manipulation_smoke'
    binary=tmp_path/'build/panda_manipulation_cpp'/name
    binary.parent.mkdir(parents=True);binary.write_bytes(b'build with runpath')
    installed=tmp_path/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp'/name
    installed.parent.mkdir(parents=True)
    target=binary
    if case=='foreign':
        target=tmp_path/'foreign';target.write_bytes(binary.read_bytes())
    elif case=='missing':target=tmp_path/'missing'
    installed.symlink_to(target)
    expected=hashlib.sha256(binary.read_bytes()).hexdigest()
    profile=dict(targets={name:dict(installed_sha256='0'*64 if case=='stale_profile' else expected)})
    monkeypatch.setattr(runner.subprocess,'run',lambda *a,**kw:pytest.fail('symlink identity must not normalize a copy'))
    if case=='missing':
        with pytest.raises(FileNotFoundError):runner.bind_native_build_binary(profile,tmp_path)
    elif case!='matching':
        with pytest.raises(ValueError):runner.bind_native_build_binary(profile,tmp_path)
    else:
        result=runner.bind_native_build_binary(profile,tmp_path)['targets'][name]
        assert result['build_install_normalization']=='resolved_build_symlink_v1'
        assert result['build_symlink_target']==f'build/panda_manipulation_cpp/{name}'
        assert result['build_binary_sha256']==result['normalized_build_sha256']==expected
        assert installed.is_symlink() and binary.read_bytes()==b'build with runpath'


def test_failed_binary_normalization_cannot_be_ignored(tmp_path, monkeypatch):
    import subprocess
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    import run_mtc_gazebo_smoke as runner
    binary = tmp_path / 'build/panda_manipulation_cpp/mtc_manipulation_smoke'
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b'build')
    def failed(*args, **kwargs):
        raise subprocess.CalledProcessError(1, 'cmake')
    monkeypatch.setattr(runner.subprocess, 'run', failed)
    with pytest.raises(subprocess.CalledProcessError):
        runner.bind_native_build_binary(dict(targets=dict(mtc_manipulation_smoke=dict(installed_sha256='0' * 64))), tmp_path)
