from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

from panda_manipulation.terminal_quiescence import ACCEPTED, POLICY, REQUEST_FILENAME, TerminalQuiescence, observers_ready, request_path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from python_execution_lifecycle import terminal_quiescence_identity, verify_task_quiescence
from run_fixed_regression import grade_capture
from run_gazebo_physics_benchmark import run_trial


def test_gate_never_exits_before_idle_success_and_acks_once():
    gate = TerminalQuiescence()
    assert gate.request(idle=True) is None
    assert gate.observe('FAILED', 'failed terminal', idle=True) is None
    assert gate.observe('SUCCESS', 'motion still open', idle=False) is None
    assert gate.request(idle=False) is None
    digest = gate.observe('SUCCESS', 'owned terminal', idle=True)
    assert digest == sha256(b'owned terminal').hexdigest()
    assert gate.request(idle=False) is None
    assert gate.request(idle=True) == digest
    assert gate.requested
    assert gate.request(idle=True) is None
    with pytest.raises(ValueError, match='duplicate'):
        gate.observe('SUCCESS', 'second terminal', idle=True)


def test_local_gate_reads_only_after_idle_success_and_checks_exact_digest(tmp_path):
    path = tmp_path / REQUEST_FILENAME
    gate = TerminalQuiescence()
    path.write_text('not JSON')
    assert gate.read_request(path, idle=True) is None
    digest = gate.observe('SUCCESS', '{}', idle=True)
    assert gate.read_request(path, idle=False) is None
    path.write_text(json.dumps(dict(policy=POLICY, terminal_sha256='not-the-terminal')))
    with pytest.raises(ValueError, match='does not match'):
        gate.read_request(path, idle=True)
    assert not gate.requested
    path.write_text(json.dumps(dict(policy=POLICY, terminal_sha256=digest)))
    assert gate.read_request(path, idle=True) == digest
    assert gate.read_request(path, idle=True) is None


def test_request_path_requires_an_absolute_nonsymlink_named_file(tmp_path):
    path = tmp_path / REQUEST_FILENAME
    assert request_path(str(path)) == path
    with pytest.raises(ValueError, match='private absolute'):
        request_path(REQUEST_FILENAME)
    with pytest.raises(ValueError, match='private absolute'):
        request_path(str(tmp_path / 'arbitrary.json'))
    path.symlink_to(tmp_path / 'other')
    with pytest.raises(ValueError, match='private absolute'):
        request_path(str(path))


def test_collector_needs_all_independent_success_records():
    source = dict(final_state='SUCCESS')
    physical = dict(source, pipeline_state='SUCCESS')
    base = dict(physical=physical, perception=source, home=source, result_complete=True)
    assert observers_ready(**base)
    for key in ('physical', 'perception', 'home'):
        assert not observers_ready(**dict(base, **{key: None}))
        assert not observers_ready(**dict(base, **{key: dict(final_state='FAILED')}))
    assert not observers_ready(**dict(base, physical=dict(physical, pipeline_state='FAILED')))
    assert not observers_ready(**dict(base, result_complete=False))


def readiness_log(state='SUCCESS'):
    text = json.dumps(dict(final_state=state))
    digest = sha256(text.encode()).hexdigest()
    start = '[INFO] [pick_plan_pipeline-22]: process started with pid [123]\n'
    logger = '[pick_plan_pipeline-22] [INFO] [5.000000] [gazebo_pick_pipeline]: '
    return start, logger + text + '\n', logger + 'terminal quiescence ready: ' + digest + '\n', digest


def test_readiness_ties_digest_to_the_owned_success_log_and_order():
    start, terminal, marker, digest = readiness_log()
    assert terminal_quiescence_identity(start+terminal+marker) == dict(
        label='pick_plan_pipeline-22', pid=123, terminal_sha256=digest)
    fail_start, fail_terminal, fail_marker, _ = readiness_log('FAILED')
    for wrong in (start+marker, terminal+start+marker, start+marker+terminal,
                  start+terminal+marker+marker, start+terminal+'[INFO] extra\n'+marker.replace('-22', '-20'),
                  fail_start+fail_terminal+fail_marker, start+terminal.replace('SUCCESS', 'FAILED')+marker):
        with pytest.raises(ValueError):
            terminal_quiescence_identity(wrong)


def recorded_exit(path):
    start, terminal, marker, digest = readiness_log()
    ack = marker.replace('terminal quiescence ready: ', ACCEPTED)
    clean = '[INFO] [pick_plan_pipeline-22]: process has finished cleanly [pid 123]\n'
    raw_request = json.dumps(dict(policy=POLICY, terminal_sha256=digest)).encode()
    (path / REQUEST_FILENAME).write_bytes(raw_request)
    prefix = start + terminal + marker
    proof = dict(policy=POLICY, requested=True, verified=True,
                 identity=terminal_quiescence_identity(prefix), request_file=REQUEST_FILENAME,
                 request_sha256=sha256(raw_request).hexdigest(), requested_monotonic_s=1.,
                 acknowledged_monotonic_s=1.1, exit_observed_monotonic_s=1.3,
                 sdk_stop_started_monotonic_s=1.4, acknowledgement=ack.rstrip(), terminal=clean.rstrip())
    return prefix, ack, clean, proof


@pytest.mark.parametrize('defect', [
    None, 'different_terminal', 'different_pid', 'foreign_ack', 'duplicate', 'wrong_order',
    'late', 'nonfinite', 'missing_file', 'changed_request', 'failed_health',
])
def test_replay_links_one_owned_exit_to_exact_request_and_sdk_stop(tmp_path, defect):
    prefix, ack, clean, proof = recorded_exit(tmp_path)
    task, health, log = dict(final_state='SUCCESS'), dict(terminal_quiescence_verified=True), prefix+ack+clean
    if defect == 'different_terminal':
        task['failures'] = []
    elif defect == 'different_pid':
        log = prefix + ack + clean.replace('[pid 123]', '[pid 321]')
    elif defect == 'foreign_ack':
        log = prefix + ack.replace('pick_plan_pipeline-22', 'pick_plan_pipeline-88') + clean
    elif defect == 'duplicate':
        log = prefix + ack + ack + clean
    elif defect == 'wrong_order':
        log = prefix + clean + ack
    elif defect == 'late':
        proof['sdk_stop_started_monotonic_s'] = 1.2
    elif defect == 'nonfinite':
        proof['exit_observed_monotonic_s'] = float('nan')
    elif defect == 'missing_file':
        (tmp_path / REQUEST_FILENAME).unlink()
    elif defect == 'changed_request':
        (tmp_path / REQUEST_FILENAME).write_text('{}')
    elif defect == 'failed_health':
        health['terminal_quiescence_verified'] = False
    if defect is None:
        verify_task_quiescence(tmp_path, dict(terminal_quiescence=proof), health, log,
                               terminal=task, expect_request=True)
    else:
        with pytest.raises(ValueError):
            verify_task_quiescence(tmp_path, dict(terminal_quiescence=proof), health, log,
                                   terminal=task, expect_request=True)


def test_failed_or_incomplete_observers_never_get_an_early_exit_request(tmp_path):
    _, failed, _, _ = readiness_log('FAILED')
    skip = dict(policy=POLICY, requested=False, verified=False, sdk_stop_started_monotonic_s=1.,
                error='independent successful terminal observers not verified')
    health = dict(terminal_quiescence_verified=False)
    verify_task_quiescence(tmp_path, dict(terminal_quiescence=skip), health, failed,
                           terminal=dict(final_state='FAILED'), expect_request=False)
    (tmp_path / REQUEST_FILENAME).write_text('{}')
    with pytest.raises(ValueError, match='request was not allowed'):
        verify_task_quiescence(tmp_path, dict(terminal_quiescence=skip), health, failed,
                               terminal=dict(final_state='FAILED'), expect_request=False)


def test_unregistered_including_moving_stop_refuses_quiescence_evidence(tmp_path):
    verify_task_quiescence(tmp_path, {}, {}, '', terminal={}, expect_request=None)
    with pytest.raises(ValueError, match='unregistered'):
        verify_task_quiescence(tmp_path, {}, {}, ACCEPTED, terminal={}, expect_request=None)


def test_diagnostic_does_not_fill_original_formal_or_qualification_slots(tmp_path):
    (tmp_path / 'result.json').write_text('{}')
    (tmp_path / 'experiment_config.json').write_text(json.dumps(dict(terminal_quiescence_diagnostic=POLICY)))
    verdict = grade_capture(tmp_path, 'python', '0'*40, None)
    assert not verdict['passed'] and not verdict['integrity_verified']
    assert any('diagnostic cannot fill qualification or formal slots' in error for error in verdict['errors'])


def test_opt_in_refused_before_any_launch_if_guarded_profile_absent(tmp_path):
    with pytest.raises(ValueError, match='guarded full task'):
        run_trial(1, 240., tmp_path, terminal_quiescence_diagnostic=True)
    assert not list(tmp_path.iterdir())
