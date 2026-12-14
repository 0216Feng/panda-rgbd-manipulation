"""The paired study retains failures and cannot claim success from partial data."""

from copy import deepcopy
from contextlib import nullcontext
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('conditioning_ablation', ROOT / 'scripts/run_conditioning_ablation.py')
study = importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def protocol():
    return json.loads(study.DEFAULT_PROTOCOL.read_text())


def rows():
    result = []
    for trial in study.trial_matrix(protocol()):
        result.append(dict(task_id=trial['task']['id'], seed=trial['seed'], planner=trial['planner'],
                           mode=trial['mode'], plan_passed=True, quality_clearance_passed=True,
                           worker_timeout=False, native_fault=False, evidence_errors=[],
                           **{key: .9 if trial['mode'] == 'objective' else 1 for key in study.METRICS}))
    return result


def test_matrix_has_90_unique_paired_trials_and_balanced_mode_order():
    matrix = study.trial_matrix(protocol())
    assert len(matrix) == 90
    keys = {(t['task']['id'], t['planner'], t['mode'], t['seed']) for t in matrix}
    assert len(keys) == 90
    starts = [matrix[i]['mode'] for i in range(0, 90, 3)]
    assert {mode: starts.count(mode) for mode in protocol()['modes']} == {
        'upstream': 10, 'control': 10, 'objective': 10,
    }


@pytest.mark.parametrize('key,value', [('planning_budget_s', 10), ('seeds', [42]),
                                     ('modes', ['objective']), ('minimum_quality_clearance_m', 0)])
def test_changed_protocol_requires_a_revision(key, value):
    changed = protocol()
    changed[key] = value
    with pytest.raises(ValueError):
        study.validate_protocol(changed)


def test_trial_command_preserves_explicit_comparison_parameters(tmp_path):
    trial = study.trial_matrix(protocol())[0]
    command = study.trial_command(trial, tmp_path, protocol())
    assert command[command.index('--planner-objective') + 1] == 'path_length'
    assert command[command.index('--joint-fixture') + 1] == 'baseline'
    assert command[command.index('--scene-profile') + 1] == 'none'
    assert '--planner-goal-bias' in command
    assert '--mode' in command


def test_mounted_git_status_allowance_does_not_change_planner_deadlines(monkeypatch):
    calls = []

    def command(args, **kwargs):
        calls.append((args[-1], kwargs['timeout']))
        return ''

    monkeypatch.setattr(study.subprocess, 'check_output', command)
    study.git('status', '--porcelain')
    study.git('rev-parse', 'HEAD')
    assert calls == [('--porcelain', 120), ('HEAD', 20)]
    assert protocol()['worker_timeout_s'] == 100. and protocol()['trial_timeout_s'] == 40.


def test_complete_positive_data_is_descriptive_only():
    summary = study.summarize(rows(), protocol(), complete=True)
    assert summary['dataset_valid'] and summary['complete']
    assert all(c['successful_pairs'] == 30 and c['descriptive_target_met'] for c in summary['comparisons'])
    assert not summary['general_performance_improvement_demonstrated']
    assert not summary['physical_execution_verified']
    assert not summary['stable_acceptance_completed']


@pytest.mark.parametrize('partial', [True, False])
def test_failures_remain_in_denominators_and_are_not_improvement(partial):
    failed = rows()
    for row in failed:
        if row['mode'] == 'objective':
            row['plan_passed'] = False
            row['quality_clearance_passed'] = False
            for key in study.METRICS:
                row[key] = None
    if partial:
        failed = failed[:-1]
    summary = study.summarize(failed, protocol(), complete=True)
    assert summary['complete'] is not partial
    assert not any(c['descriptive_target_met'] for c in summary['comparisons'])
    assert all(c['successful_pairs'] == 0 and c['median_relative_cost_reduction'] is None
               for c in summary['comparisons'])
    for group in summary['groups']:
        if group['mode'] == 'objective':
            assert group['success_rate'] == 0
            assert group['metric_means_success_only']['conditioning_integrated_cost'] is None


@pytest.mark.parametrize('fault', ['evidence_errors', 'worker_timeout', 'native_fault'])
def test_evidence_or_runtime_fault_prevents_descriptive_target(fault):
    changed = rows()
    changed[0][fault] = ['source changed'] if fault == 'evidence_errors' else True
    summary = study.summarize(changed, protocol(), complete=True)
    assert not summary['dataset_valid']
    assert not any(c['descriptive_target_met'] for c in summary['comparisons'])


def test_duplicate_rows_cannot_replace_missing_trial():
    changed = rows()
    changed[-1] = deepcopy(changed[0])
    assert not study.summarize(changed, protocol(), complete=True)['complete']


def test_missing_or_nonobject_capture_is_an_evidence_fault(tmp_path):
    assert study.load_capture(tmp_path / 'missing.json')[1]
    path = tmp_path / 'wrong.json'
    path.write_text('[]')
    assert study.load_capture(path)[1]


@pytest.mark.parametrize('values', [None, [], [None], [True], [float('inf')], [-1]])
def test_missing_pipeline_timing_is_not_a_zero_duration(values):
    assert study.pipeline_time({'planner_interface_wall_time_s': values}) is None


def test_pipeline_time_keeps_failed_attempt_durations():
    assert study.pipeline_time({'planner_interface_wall_time_s': [3.1, 3.2]}) == pytest.approx(6.3)


def resume_fixture(monkeypatch):
    spec = protocol()
    snapshot = dict(protocol=spec, matrix=study.trial_matrix(spec), selected_trials=2, development_subset=True,
                    run_id='a' * 32, visibility={})
    launched = []
    monkeypatch.setattr(study, 'study_lease', lambda *_: nullcontext())
    monkeypatch.setattr(study, 'ownership_scope', lambda *_: nullcontext())
    monkeypatch.setattr(study, 'PauseSignals', lambda: nullcontext(SimpleNamespace(mode=None)))
    monkeypatch.setattr(study, 'visibility_proof', lambda *_: {})
    monkeypatch.setattr(study, 'owned_processes', lambda *_: [])

    def run(command, directory, log, tag, timeout):
        launched.append((directory.name, tag))
        directory.mkdir()
        (directory / 'result.json').write_text('{"original":true}')
        log.write_text('worker finished')
        return dict(worker_exit=1, worker_timeout=False, forced_cleanup=False, interrupted=False, trial_wall_time_s=.1)

    def reports(output, snapshot, receipts):
        return [dict(row, reason='retained failure', plan_passed=False) for row in rows()[:len(receipts)]]

    monkeypatch.setattr(study, 'run_owned_trial', run)
    monkeypatch.setattr(study, 'study_rows', reports)
    return snapshot, launched


def test_resume_keeps_completed_failure_and_rebuilds_derived_csv(tmp_path, monkeypatch):
    snapshot, launched = resume_fixture(monkeypatch)
    study.execute_study(tmp_path, snapshot, batch_size=1)
    first = tmp_path / 'slots/001.terminal.json'
    immutable = first.read_bytes()
    (tmp_path / 'measurements.csv').write_text('interrupted derivative')
    study.execute_study(tmp_path, snapshot, batch_size=1)
    assert launched == [('trial_001', snapshot['run_id']), ('trial_002', snapshot['run_id'])]
    assert first.read_bytes() == immutable and study.read(first)['worker_exit'] == 1
    assert 'interrupted derivative' not in (tmp_path / 'measurements.csv').read_text()
    assert study.read(tmp_path / 'progress.json')['unrun'] == 0


def test_resume_rejects_tampered_capture_before_new_dispatch(tmp_path, monkeypatch):
    snapshot, launched = resume_fixture(monkeypatch)
    study.execute_study(tmp_path, snapshot, batch_size=1)
    (tmp_path / 'trial_001/result.json').write_text('{}')
    with pytest.raises(ValueError, match='captured files differ'):
        study.execute_study(tmp_path, snapshot, batch_size=1)
    assert launched == [('trial_001', snapshot['run_id'])]


def test_started_without_terminal_is_retained_without_relaunch(tmp_path, monkeypatch):
    snapshot, launched = resume_fixture(monkeypatch)
    directory, log, start, terminal = study.slot_paths(tmp_path, 1)
    study.atomic(start, study.slot_start(snapshot, 1))
    directory.mkdir()
    log.write_text('unknown end state')
    study.execute_study(tmp_path, snapshot, batch_size=1)
    record = study.read(terminal)
    assert record['interrupted'] is True and record['worker_exit'] == -1
    assert record['trial_wall_time_s'] is None and log.read_text() == 'unknown end state'
    assert launched == [('trial_002', snapshot['run_id'])]


def test_resume_refuses_live_owners_and_evidence_without_start(tmp_path, monkeypatch):
    snapshot, launched = resume_fixture(monkeypatch)
    monkeypatch.setattr(study, 'owned_processes', lambda *_: [{'pid': 42}])
    with pytest.raises(ValueError, match='still owns live processes'):
        study.execute_study(tmp_path, snapshot, batch_size=1)
    monkeypatch.setattr(study, 'owned_processes', lambda *_: [])
    (tmp_path / 'trial_001').mkdir()
    with pytest.raises(ValueError, match='without a start record'):
        study.execute_study(tmp_path, snapshot, batch_size=1)
    assert not launched


def binding_fixture():
    trial = study.trial_matrix(protocol())[0]
    sources = set(study.SOURCES) | {p.as_posix() for p in study.SOURCE_FILES}
    snapshot = dict(source_commit='a' * 40, source_sha256={name: 'b' * 64 for name in sources})
    fixture = study.joint_fixture('baseline')
    settings = dict(planner_id='PRMkConfigDefault', ompl_seed='42', joint_fixture='baseline',
                    task_profile='multistage', scene_profile='none', planner_objective='path_length',
                    planner_range='0.0', planner_goal_bias='-1.0', planner_log_level='info',
                    planner_timeout_s='3.0', task_timeout_s='14.0', conditioned_ompl='false',
                    conditioning_objective='false', conditioning_hard_constraints='false',
                    conditioning_min_joint_margin='0.02')
    manifest = dict(source_commit=snapshot['source_commit'], dirty_source=False,
                    source_sha256=snapshot['source_sha256'].copy(), joint_positions=fixture,
                    joint_fixture='baseline', mode='upstream', seed=42,
                    command=[f'{name}:={value}' for name, value in settings.items()],
                    installed_sha256={name: 'c' * 64 for name in
                                      ('mtc_plan_smoke', 'conditioned_ompl_planner', 'report_python_interface')},
                    runtime_package_versions={'moveit_core': '2.12.4'})
    result = dict(task_result=deepcopy(fixture),
                  model_inputs=dict(collision_urdf_sha256='d' * 64, collision_mesh_files={'mesh': 'e' * 64}))
    return trial, manifest, result, snapshot


def test_matching_effective_binding_inputs():
    trial, manifest, result, snapshot = binding_fixture()
    assert study.binding_errors(trial, manifest, result, snapshot, protocol()) == []


@pytest.mark.parametrize('change', ['commit', 'dirty', 'source', 'inventory', 'positions',
                                  'mode', 'seed', 'command', 'installed', 'model'])
def test_changed_effective_binding_is_a_fault(change):
    trial, manifest, result, snapshot = binding_fixture()
    if change == 'commit':
        manifest['source_commit'] = 'f' * 40
    elif change == 'dirty':
        manifest['dirty_source'] = True
    elif change == 'source':
        manifest['source_sha256'][study.SOURCES[0]] = 'f' * 64
    elif change == 'inventory':
        manifest['source_sha256'].pop(study.SOURCES[0])
    elif change == 'positions':
        result['task_result']['goal_positions'][0] += .1
    elif change in ('mode', 'seed'):
        manifest[change] = 'objective' if change == 'mode' else 71
    elif change == 'command':
        manifest['command'].append('planner_timeout_s:=3.0')
    elif change == 'installed':
        manifest['installed_sha256'].pop('mtc_plan_smoke')
    elif change == 'model':
        result['model_inputs'] = {}
    assert study.binding_errors(trial, manifest, result, snapshot, protocol())


@pytest.mark.parametrize('successes,attempts,expected', [
    (3, 3, (.4385029682, 1)), (0, 3, (0, .5614970318)), (1, 2, (.0945312057, .9054687943)),
])
def test_small_sample_score_interval_is_bounded_and_not_zero_width(successes, attempts, expected):
    assert study.wilson95(successes, attempts) == pytest.approx(expected)


def test_missing_sample_has_no_interval_or_fake_zero_variance():
    assert study.wilson95(0, 0) is None
    summary = study.summarize(rows()[:1], protocol(), complete=False)
    group = next(g for g in summary['groups'] if g['attempts'])
    assert group['metric_sample_stddev_success_only']['conditioning_integrated_cost'] is None
    assert group['metric_counts_success_only']['conditioning_integrated_cost'] == 1


@pytest.mark.parametrize('successes,attempts', [(-1, 2), (3, 2), (1, -1), (True, 2)])
def test_score_interval_rejects_invalid_counts(successes, attempts):
    with pytest.raises(ValueError):
        study.wilson95(successes, attempts)
