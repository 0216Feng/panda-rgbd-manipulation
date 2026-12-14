"""Synthetic raw-evidence tests do not count as a physical recovery trial."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from archived_inputs import original as private_fixture
import yaml

from panda_manipulation.native_lift_probe import (
    POLICY, SPEC, MOTIONS, FAILED_MOTIONS, FAILURE, JOINT_NAMES, STOP_SPEC,
    readback_errors, stationarity_errors, RollbackStationarityObserver, hand_stages,
    projected_world_pose, PROJECTION_POLICY,
)
from panda_manipulation.payload_recovery import admitted_scene_pose
from panda_manipulation.shared_payload_contact import phase_acm, NATIVE_COMMAND_PHASES
from test_payload_recovery import evidence
from test_shared_payload_contact import scene

ROOT = Path(__file__).resolve().parents[3]


def sample(sequence, received, z=.76):
    return dict(sequence=sequence, received_monotonic_s=received, pose=dict(
        frame_id='world', position=dict(x=.52, y=0., z=z), orientation=dict(x=0., y=0., z=0., w=1.)))


def result(failed=False):
    commands = FAILED_MOTIONS if failed else MOTIONS
    first, current = sample(1, 99.), sample(2, 99.69, .76 if failed else .79)
    value = dict(native_lift_probe_policy=POLICY, native_lift_probe_contract=deepcopy(SPEC),
                 final_state='FAILED' if failed else 'SUCCESS', execute_task_requested=True,
                 execution_performed=True, physical_execution_verified=False,
                 controller_stop_unconfirmed=False, controller_cancellations=[],
                 payload_contact_policy='shared_payload_contacts_v1', verify_execution_scene=True,
                 executed_stage_names=list(commands), stage_names=list(MOTIONS), executed_home_verified=not failed,
                 execution_events=[dict(event='controller_command', stage=s) for s in commands],
                 native_preclose_drift=dict(reference=deepcopy(first['pose']), sample=deepcopy(first),
                                           checked_monotonic_s=99.01, drift_m=0., valid=True),
                 native_payload_probe_observations=[dict(initial_sample=first, current_sample=current,
                     started_monotonic_s=99.01, motion_completed_monotonic_s=99.19,
                     evaluated_monotonic_s=99.70, minimum_lift_m=.015,
                     delta_m=current['pose']['position']['z']-first['pose']['position']['z'], success=not failed)],
                 native_recovery_rollback=None)
    value['execution_events'] = []
    phases = dict(NATIVE_COMMAND_PHASES, cartesian_grasp_probe='ATTACHED_LIFT', gripper_recovery_open='ATTACHED_LIFT')
    for stage in commands:
        text = yaml.safe_dump(scene(phases[stage]))
        value['execution_events'] += [dict(event='execution_scene_readback', stage=stage, checkpoint='before_command',
            payload_contact_phase=phases[stage], expected_yaml=text, observed_yaml=text),
            dict(event='controller_command', stage=stage)]
        if stage not in hand_stages(value):
            value['execution_events'].append(dict(event='arm_controller_result', stage=stage, action_status=4, error_code=1))
        value['execution_events'].append(dict(event='measured_endpoint', stage=stage, positions=[0.]*7+[.035, .035]))
    if not failed:
        return value
    admission = evidence()
    source = scene('ATTACHED_LIFT')
    desired = deepcopy(source)
    obj = desired['robot_state']['attached_collision_objects'][0]['object']
    canonical = admitted_scene_pose(admission)
    obj['header']['frame_id'] = 'world'
    obj['pose'] = {k: canonical[k] for k in ('position', 'orientation')}
    desired['world']['collision_objects'] = [deepcopy(obj)]
    desired['robot_state']['attached_collision_objects'] = []
    desired['allowed_collision_matrix'] = phase_acm(source['allowed_collision_matrix'], 'READY_WORLD')
    text = yaml.safe_dump(desired)
    value.update(failure_reason=FAILURE, execution_stage='native recovery rollback', native_recovery_rollback=dict(
        state='ROLLED_BACK', verified=True, reapproach_implemented=False, source_components=1023, source_wall_s=.01,
        admission=admission, before_apply=deepcopy(admission), after_apply=deepcopy(admission),
        source_yaml=yaml.safe_dump(source), expected_yaml=text, readback_sequence=1))
    value['execution_events'] += [dict(event='hand_controller_result', stage='gripper_recovery_open', action_status=4, error_code=0),
        dict(event='execution_scene_readback', sequence=1, stage='native recovery rollback', checkpoint='after_apply',
             match=True, errors=[], payload_contact_phase='READY_WORLD', expected_yaml=text, observed_yaml=text)]
    return value


def stationary():
    return dict(spec=deepcopy(STOP_SPEC), joint_names=list(JOINT_NAMES), execution_modified=False,
                terminal_state='FAILED', reason=FAILURE, elapsed_s=1.1, latest_receipt_age_s=.01,
                samples=[dict(stamp_ns=1000000000+i*110000000, elapsed_s=i*.11, header_age_s=.01,
                              positions=[0.]*7+[.035, .035], velocities=[0.]*9) for i in range(10)])


def test_native_and_python_typed_contracts_are_exact():
    text = (ROOT/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/native_lift_probe.hpp').read_text()
    start = text.index('return R"(')+len('return R"(')
    actual = json.loads(text[start:text.index(')";', start)])
    assert actual == SPEC and all(type(actual[k]) is type(v) for k, v in SPEC.items())
    assert SPEC['maximum_attempts'] == 0 and SPEC['native_runtime_recovery_completed'] is False


@pytest.mark.parametrize('failed', [False, True])
def test_complete_raw_probe_and_scoped_rollback(failed):
    data = result(failed)
    assert readback_errors(data, failed=failed) == []
    assert hand_stages(data) == ['open gripper', 'close gripper', 'gripper_recovery_open' if failed else 'release gripper']
    assert readback_errors(data, failed=not failed)


@pytest.mark.parametrize('damage', ['policy', 'spec_type', 'promoted', 'command_order', 'missing_probe',
    'duplicate_probe', 'stale_pose', 'sequence', 'frame', 'raw_delta', 'settle', 'preclose_drift',
    'drift_age', 'drift_bool', 'contract_missing', 'home', 'cancellation', 'arm_status', 'endpoint', 'guard_phase'])
def test_normal_native_probe_does_not_trust_success_labels(damage):
    data = result()
    probe = data['native_payload_probe_observations'][0]
    if damage == 'policy': data['native_lift_probe_policy'] = 'relaxed'
    elif damage == 'spec_type': data['native_lift_probe_contract']['maximum_attempts'] = False
    elif damage == 'promoted': data['physical_execution_verified'] = True
    elif damage == 'command_order': data['execution_events'].reverse()
    elif damage == 'missing_probe': data['native_payload_probe_observations'] = []
    elif damage == 'duplicate_probe': data['native_payload_probe_observations'].append(deepcopy(probe))
    elif damage == 'stale_pose': probe['current_sample']['received_monotonic_s'] = 99.4
    elif damage == 'sequence': probe['current_sample']['sequence'] = 1
    elif damage == 'frame': probe['current_sample']['pose']['frame_id'] = 'panda_hand'
    elif damage == 'raw_delta': probe['delta_m'] = .015
    elif damage == 'settle': probe['motion_completed_monotonic_s'] = 99.3
    elif damage == 'preclose_drift': data['native_preclose_drift']['sample']['pose']['position']['x'] += .003
    elif damage == 'drift_age': data['native_preclose_drift']['checked_monotonic_s'] = 99.2
    elif damage == 'drift_bool': data['native_preclose_drift']['drift_m'] = False
    elif damage == 'contract_missing': data.pop('native_lift_probe_contract')
    elif damage == 'home': data['executed_home_verified'] = False
    elif damage == 'cancellation': data['controller_cancellations'] = ['owned']
    elif damage == 'arm_status': next(e for e in data['execution_events'] if e['event'] == 'arm_controller_result')['action_status'] = 6
    elif damage == 'endpoint': next(e for e in data['execution_events'] if e['event'] == 'measured_endpoint')['positions'] = []
    elif damage == 'guard_phase': data['execution_events'][0]['payload_contact_phase'] = 'APPROACH_WORLD'
    assert readback_errors(data)


@pytest.mark.parametrize('damage', ['task_promoted', 'continued', 'open_failure', 'release_changed', 'contact',
    'stale', 'wrong_pose', 'geometry', 'source', 'deadline', 'source_type', 'ack_only', 'sequence', 'readback',
    'false_match', 'open_status', 'reapproach', 'reason'])
def test_failed_probe_requires_strict_open_admission_and_verified_world_rollback(damage):
    data = result(True)
    rollback = data['native_recovery_rollback']
    if damage == 'task_promoted': data['final_state'] = 'SUCCESS'
    elif damage == 'continued': data['executed_stage_names'].append('return home')
    elif damage == 'open_failure': rollback['admission']['open_result']['error_code'] = -5
    elif damage == 'release_changed': rollback['after_apply']['opened_monotonic_s'] += .01
    elif damage == 'contact': rollback['admission']['released_contacts']['left'] = ['target_cube']
    elif damage == 'stale': rollback['after_apply']['admitted_monotonic_s'] = 100.8
    elif damage in ('wrong_pose', 'geometry'):
        changed = yaml.safe_load(rollback['expected_yaml'])
        obj = changed['world']['collision_objects'][0]
        if damage == 'wrong_pose': obj['pose']['position']['x'] += .01
        else: obj['primitives'][0]['dimensions'][0] += .01
        rollback['expected_yaml'] = yaml.safe_dump(changed)
    elif damage == 'source': rollback['source_components'] = 1
    elif damage == 'deadline': rollback['source_wall_s'] = 2.051
    elif damage == 'source_type': rollback['source_components'] = 1023.
    elif damage == 'ack_only': data['execution_events'].pop()
    elif damage == 'sequence': rollback['readback_sequence'] = 2
    elif damage == 'readback': data['execution_events'][-1]['observed_yaml'] = '{}'
    elif damage == 'false_match': data['execution_events'][-1]['match'] = False
    elif damage == 'open_status': data['execution_events'][-2]['action_status'] = 6
    elif damage == 'reapproach': rollback['reapproach_implemented'] = True
    elif damage == 'reason': data['failure_reason'] = 'SUCCESS'
    assert readback_errors(data, failed=True)


@pytest.mark.parametrize('damage', [None, 'names', 'spec_type', 'moving_arm', 'moving_finger', 'drift_arm',
    'drift_finger', 'stamp', 'header', 'age', 'short', 'count', 'nan', 'bool', 'reason', 'modified'])
def test_independent_postrollback_stationarity_is_source_bound_and_fail_closed(damage):
    data = stationary()
    if damage == 'names': data['joint_names'].reverse()
    elif damage == 'spec_type': data['spec']['window_s'] = True
    elif damage == 'moving_arm': data['samples'][-1]['velocities'][0] = .021
    elif damage == 'moving_finger': data['samples'][-1]['velocities'][-1] = .003
    elif damage == 'drift_arm': data['samples'][-1]['positions'][0] = .002
    elif damage == 'drift_finger': data['samples'][-1]['positions'][-1] += .0002
    elif damage == 'stamp': data['samples'][-1]['stamp_ns'] = data['samples'][-2]['stamp_ns']
    elif damage == 'header': data['samples'][-1]['header_age_s'] = .51
    elif damage == 'age': data['latest_receipt_age_s'] = .51
    elif damage == 'short': data['elapsed_s'] = .9
    elif damage == 'count': data['samples'] = data['samples'][:7]
    elif damage == 'nan': data['samples'][-1]['positions'][0] = float('nan')
    elif damage == 'bool': data['samples'][-1]['positions'][0] = False
    elif damage == 'reason': data['reason'] = 'other run'
    elif damage == 'modified': data['execution_modified'] = True
    assert bool(stationarity_errors(data, result(True))) is (damage is not None)


@pytest.mark.parametrize('bad', [False, True])
def test_observer_retains_bad_feedback_without_invalid_json_or_command_side_effects(bad):
    observer = RollbackStationarityObserver()
    observer.on_result(result(True), 100.)
    for i in range(10):
        now = 100.+i*.11
        message = SimpleNamespace(name=list(JOINT_NAMES), position=[0.]*7+[.035, .035], velocity=[0.]*9,
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=i*110000000)))
        if bad and i == 9: message.position[0] = float('nan')
        observer.on_joint(message, now, 1.+i*.11+.01)
    report = observer.tick(101.1)
    json.dumps(report, allow_nan=False)
    assert report['execution_modified'] is False
    assert report['final_state'] == ('FAILED' if bad else 'SUCCESS')
    assert observer.tick(101.2) is report


def test_launch_uses_declared_real_disturbance_profiles_and_opt_in_default():
    text = (ROOT/'src/panda_manipulation/launch/mtc_gazebo_execution.launch.py').read_text()
    assert "OpaqueFunction(function=native_probe_disturbance)" in text
    assert "spec = disturbance_spec(profile)" in text
    assert "name='failed_lift_disturbance_injector'" in text
    assert "'native_probe_force_profile', default_value='none'" in text
    assert "'native_lift_probe_policy': LaunchConfiguration('native_lift_probe_policy')" in text


def represented_result():
    data = result(True)
    rollback = data['native_recovery_rollback']
    rollback['representation'] = dict(policy=PROJECTION_POLICY, canonical_pose=admitted_scene_pose(rollback['admission']),
                                      projected_pose=projected_world_pose(rollback['admission']))
    return data


@pytest.mark.parametrize('damage', [None, 'policy', 'canonical', 'projected', 'actual', 'gate'])
def test_explicit_projection_proof_is_exact_not_a_relaxed_pose_comparison(damage):
    data = represented_result()
    proof = data['native_recovery_rollback']['representation']
    if damage == 'policy': proof['policy'] = 'relaxed'
    elif damage == 'canonical': proof['canonical_pose']['orientation']['z'] = 1e-19
    elif damage == 'projected': proof['projected_pose']['orientation']['z'] = 1e-19
    elif damage == 'actual':
        rollback = data['native_recovery_rollback']
        raw = yaml.safe_load(rollback['expected_yaml'])
        raw['world']['collision_objects'][0]['pose']['orientation']['z'] = 1e-19
        rollback['expected_yaml'] = yaml.safe_dump(raw)
    elif damage == 'gate': data['native_recovery_rollback']['admission']['open_result']['action_failure_promoted'] = True
    assert bool(readback_errors(data, failed=True)) is (damage is not None)


@pytest.mark.parametrize('case', ['force8', 'force16'])
def test_library_projection_explains_old_representation_but_never_regrades_old_capture(case):
    path = private_fixture('native_lift_probe_20261005')/case
    data = json.loads((path/'logged_terminal.json').read_text())
    rollback = data['native_recovery_rollback']
    projected = projected_world_pose(rollback['admission'])
    actual = yaml.safe_load(rollback['expected_yaml'])['world']['collision_objects'][0]['pose']
    assert actual == {k: projected[k] for k in ('position', 'orientation')}
    assert readback_errors(data, failed=True) == [
        'native physical probe/rollback evidence: native rollback object does not exactly bind admitted scene pose']
    assert json.loads((path/'result.json').read_text())['final_state'] == 'FAILED'


@pytest.mark.parametrize('failure', ['timeout', 'missing', 'malformed', 'promoted', 'translation', 'large'])
def test_projection_oracle_transport_or_scope_failure_is_not_ignored(monkeypatch, failure):
    import panda_manipulation.native_lift_probe as module
    output = dict(valid=True, errors=[], scope='native_recovery_admission_component_v1', controller_command=False,
                  scene_write=False, native_runtime_recovery_completed=False, world_pose_projection_policy=PROJECTION_POLICY,
                  canonical_scene_pose=admitted_scene_pose(evidence()), projected_world_scene_pose=admitted_scene_pose(evidence()))
    if failure == 'promoted': output['scene_write'] = True
    if failure == 'translation': output['projected_world_scene_pose']['position']['x'] += 1e-19+1e-15
    def fake(*args, **kwargs):
        assert kwargs['timeout'] == 5 and kwargs['capture_output'] and kwargs['text']
        if failure == 'timeout': raise module.subprocess.TimeoutExpired('audit', 5)
        if failure == 'missing': raise FileNotFoundError('audit')
        text = '{' if failure == 'malformed' else ' '*500001 if failure == 'large' else json.dumps(output)
        return SimpleNamespace(returncode=0, stdout=text)
    monkeypatch.setattr(module.subprocess, 'run', fake)
    with pytest.raises(ValueError): projected_world_pose(evidence())


def test_native_child_exit_is_pid_bound_before_parent_shutdown(tmp_path, monkeypatch):
    import sys
    sys.path.insert(0, str(ROOT/'scripts'))
    import run_mtc_gazebo_smoke as runner
    log = tmp_path/'launch.log'
    log.write_text('[INFO] [mtc_manipulation_smoke-15]: process started with pid [694]\n'
                   '[INFO] [mtc_manipulation_smoke-15]: process has finished cleanly [pid 694]\n')
    report = runner.wait_native_terminal_exit(log, .1)
    assert report['observed_clean_exit'] and report['started_pid'] == report['exit_pid'] == 694
    log.write_text('[INFO] [mtc_manipulation_smoke-15]: process started with pid [694]\n'
                   '[INFO] [mtc_manipulation_smoke-15]: process has finished cleanly [pid 999]\n')
    assert runner.wait_native_terminal_exit(log, .01)['observed_clean_exit'] is False
    log.write_text('[INFO] [mtc_manipulation_smoke-15]: process started with pid [694]\n'
                   '[ERROR] [mtc_manipulation_smoke-15]: process has died [pid 694, exit code -2]\n')
    assert runner.wait_native_terminal_exit(log, .1)['reason'] == 'owned native task exited with an error'


def test_collector_uses_sim_clock_and_capture_binds_the_projection_executable():
    import ast
    text = (ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()
    calls = [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Attribute) and n.func.attr == 'create_node']
    assert len(calls) == 1
    params = next(k.value for k in calls[0].keywords if k.arg == 'parameter_overrides')
    assert isinstance(params, ast.List)
    assert ast.literal_eval(params.elts[0].args[0]) == 'use_sim_time'
    assert ast.literal_eval(params.elts[0].keywords[0].value) is True
    assert "targets = ('mtc_manipulation_smoke', 'recovery_admission_audit')" in text
