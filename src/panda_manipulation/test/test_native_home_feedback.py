"""Native and Python home gates use the same independent measured window."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest

from panda_manipulation.home_feedback import HomeFeedback, home_feedback_errors, verify_home_feedback
from test_home_feedback import joints, measured, terminal
from test_mtc_gazebo_smoke import load_runner

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from archive_shared_grasp_checks import native_home_sidecar_errors


def native_terminal(**changes):
    payload = dict(final_state='SUCCESS', execute_task_requested=True, execution_performed=True)
    payload.update(changes)
    return payload


def observed():
    runner = load_runner()
    observer = runner.NativeHomeObserver()
    observer.on_result(native_terminal(), 10.)
    for i in range(5):
        observer.on_joint(joints(i + 1), 10. + .15 * i)
    return runner, observer


def test_same_measured_inputs_produce_identical_framework_home_reports():
    runner, observer = observed()
    report = observer.tick(11.)
    assert report == measured().result(11.)
    assert runner.native_home_errors(report, native_terminal()) == []
    assert report['final_state'] == 'SUCCESS'


def test_freezes_home_window_before_late_physical_validation_without_extra_sampling():
    _, observer = observed()
    report = deepcopy(observer.tick(11.))
    observer.on_joint(joints(20, positions=[1.] * 9), 20.)
    observer.on_result(native_terminal(final_state='FAILED'), 20.)
    assert observer.tick(20.) == report
    assert observer.finish(30.) == report
    assert len(report['samples']) == 5


def test_waiting_and_initial_joint_state_cannot_substitute_terminal_home():
    runner = load_runner()
    observer = runner.NativeHomeObserver()
    observer.on_joint(joints(), 1.)
    observer.on_result(native_terminal(final_state='WAITING'), 2.)
    assert observer.tick(3.) is None
    observer.on_result(native_terminal(), 10.)
    report = observer.tick(11.)
    assert report['samples'] == [] and report['final_state'] == 'FAILED'
    assert runner.native_home_errors(report, native_terminal())


@pytest.mark.parametrize('change', [
    dict(execute_task_requested=False), dict(execute_task_requested=1),
    dict(execution_performed=False), dict(execution_performed=1), dict(final_state='FAILED'),
])
def test_native_plan_only_claim_or_failed_execution_cannot_pass(change):
    runner = load_runner()
    observer = runner.NativeHomeObserver()
    payload = native_terminal(**change)
    observer.on_result(payload, 10.)
    for i in range(5):
        observer.on_joint(joints(i + 1), 10. + .15 * i)
    report = observer.tick(11.)
    assert report['final_state'] == 'FAILED'
    assert runner.native_home_errors(report, payload)


@pytest.mark.parametrize('kind', ['single', 'stamp', 'position', 'stale', 'invalid', 'short', 'late'])
def test_native_rejects_the_same_bad_window_as_python(kind):
    runner, observer = observed()
    if kind == 'single':
        observer.audit.samples = observer.audit.samples[-1:]
    elif kind == 'stamp':
        for sample in observer.audit.samples:
            sample['stamp_ns'] = 1
    elif kind == 'position':
        observer.audit.samples[-1]['positions'][0] = .031
    elif kind == 'stale':
        observer.audit.latest_received_at = 10.1
    elif kind == 'invalid':
        observer.on_joint(joints(6, positions=[float('nan')] * 9), 10.75)
    now = 10.8 if kind == 'short' else 12.1 if kind == 'late' else 11.
    report = observer.finish(now)
    assert report['final_state'] == 'FAILED'
    assert runner.native_home_errors(report, native_terminal())


@pytest.mark.parametrize('key,value', [
    ('home_tolerance_rad', .05), ('minimum_samples', 1), ('minimum_span_s', 0.),
    ('observation_window_s', .1), ('maximum_observation_s', 10.),
    ('maximum_receipt_age_s', 1.), ('execution_modified', True),
    ('initial_home_substituted', True), ('expected_home', [0.] * 7),
    ('joint_names', []), ('pipeline_state', 'FAILED'), ('physical_execution_requested', 1),
])
def test_shared_contract_cannot_be_relaxed_or_rebound(key, value):
    runner, observer = observed()
    report = observer.tick(11.)
    report[key] = value
    with pytest.raises(ValueError, match='scope or numeric gates'):
        verify_home_feedback(report, terminal())
    assert runner.native_home_errors(report, native_terminal())


def test_false_success_cannot_be_archived_even_with_native_home_claim():
    runner, observer = observed()
    report = observer.tick(11.)
    report['samples'][-1]['positions'][0] = .1
    native = native_terminal(executed_home_verified=True)
    assert 'reclassified' in runner.native_home_errors(report, native)[0]


@pytest.mark.parametrize('change', [
    dict(observation_elapsed_s=None), dict(samples=None), dict(samples=[None]),
    dict(samples=[{'valid': True}] * 3),
])
def test_malformed_home_capture_fails_closed_instead_of_crashing(change):
    report = measured().result(11.)
    report.update(change)
    assert home_feedback_errors(report)


def test_independent_report_is_bound_to_native_physical_execution_request():
    runner, observer = observed()
    report = observer.tick(11.)
    assert runner.native_home_errors(report, native_terminal(execution_performed=False))


def test_unstarted_observation_finishes_as_failure_without_initial_home_fallback():
    runner = load_runner()
    observer = runner.NativeHomeObserver()
    report = observer.finish(100.)
    assert report['final_state'] == 'FAILED' and report['samples'] == []
    assert runner.native_home_errors(report, {})


def sidecar(tmp_path):
    report = measured().result(11.)
    (tmp_path / 'home_feedback.json').write_text(json.dumps(report), encoding='utf-8')
    return dict(independent_home_feedback=deepcopy(report)), dict(observe_home_feedback=True)


def test_native_archive_recomputes_same_independent_sidecar(tmp_path):
    stored, config = sidecar(tmp_path)
    assert native_home_sidecar_errors(tmp_path, stored, native_terminal(), config) == []


@pytest.mark.parametrize('key', ['samples', 'final_state'])
def test_native_archive_sidecar_and_result_must_agree(tmp_path, key):
    stored, config = sidecar(tmp_path)
    stored['independent_home_feedback'][key] = [] if key == 'samples' else 'FAILED'
    with pytest.raises(ValueError, match='differs from independent sidecar'):
        native_home_sidecar_errors(tmp_path, stored, native_terminal(), config)


@pytest.mark.parametrize('flag', [False, 1, None])
def test_native_archive_cannot_drop_or_mistype_requested_window(tmp_path, flag):
    stored, config = sidecar(tmp_path)
    config['observe_home_feedback'] = flag
    with pytest.raises(ValueError):
        native_home_sidecar_errors(tmp_path, stored, native_terminal(), config)


def test_missing_native_sidecar_is_not_replaced_by_internal_home_claim(tmp_path):
    with pytest.raises(FileNotFoundError):
        native_home_sidecar_errors(tmp_path, {}, native_terminal(executed_home_verified=True),
                                   dict(observe_home_feedback=True))


def test_legacy_capture_retains_its_original_single_sample_scope(tmp_path):
    assert native_home_sidecar_errors(tmp_path, {}, native_terminal(), {}) == []
