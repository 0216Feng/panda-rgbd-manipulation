"""Archive integrity is separate from an incomplete diagnostic data contract."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('range_archive', ROOT / 'scripts/archive_conditioning_barrier_range.py')
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)


def observation(mode='objective', positive=False):
    baseline = ROOT / 'artifacts/baselines/m2_conditioning_single_copy_v1_20261003/capture'
    index = 4 if positive else 7
    result = json.loads((baseline / f'trial_{index:03d}/result.json').read_text())
    manifest = json.loads((baseline / f'trial_{index:03d}/manifest.json').read_text())
    build = json.loads((baseline / 'study_manifest.json').read_text())['build_profile']
    protocol = json.loads((ROOT / archive.PROTOCOL_PATH).read_text())
    trial = dict(planner=protocol['planner'], mode=mode, range=0.0)
    if mode == 'upstream':
        result['reports'] = []
    else:
        for report in result['reports']:
            report.update(single_copy_evaluation=False, single_copy_computations=0,
                          single_copy_parity_checks=0, single_copy_parity_failures=0)
    task = result['task_result']
    if positive:
        task['scene_profile'] = 'barrier'
        task['minimum_clearance_m'] = 0.000036
    log = 'Info: ' + json.dumps(task, separators=(',', ':')) + '\n'
    if mode != 'upstream':
        log += 'Debug: Planner range detected to be 6.712660\n'
        for success in task['planner_interface_call_success']:
            log += ('Info: panda_arm/panda_arm[RRTstarkConfigDefault]: Created 103 new states. '
                    'Checked 5356 rewire options. ' + ('10' if success else '0') +
                    ' goal states in tree. Final solution cost ' + ('1.928' if success else 'inf') + '\n')
    try:
        stats, callbacks = archive.measurements(result, log, mode, 0)
        errors = []
    except ValueError as error:
        stats, callbacks, errors = [], [], [str(error)]
    passed = result['passed'] and not errors
    row = dict(build_profile_before=deepcopy(build), build_profile_after=deepcopy(build),
               evidence_errors=errors, plan_passed=passed, quality_clearance_passed=False,
               native_fault=False, worker_timeout=False, worker_exit=0 if result['passed'] else 1,
               contract_errors=result['errors'], reason=task['reason'], native_search=stats, callbacks=callbacks,
               trajectory_metrics={key: task.get(key) if passed else None for key in archive.METRICS})
    return trial, row, result, log, manifest, build, protocol


def test_failed_custom_task_with_observed_search_work_is_preserved():
    archive.verify_row(*observation())


@pytest.mark.parametrize('positive', [False, True])
def test_missing_upstream_counters_keep_task_outcome_and_incomplete_observation_separate(positive):
    trial, row, result, log, manifest, build, protocol = observation('upstream', positive)
    assert result['passed'] is positive
    assert row['plan_passed'] is False and row['evidence_errors'] == [archive.MISSING_UPSTREAM]
    archive.verify_row(trial, row, result, log, manifest, build, protocol)


@pytest.mark.parametrize('change', [
    'waive_fault', 'accept_missing', 'quality', 'calls', 'callbacks', 'metric', 'outcome',
    'native_payload', 'native_fault', 'timeout', 'worker', 'binary', 'build', 'reason', 'reports',
    'partial_native_stats', 'missing_custom_stats', 'nonfinite_pipeline_time',
])
def test_tampering_or_other_unexplained_coverage_faults_are_rejected(change):
    use_upstream = change in {'waive_fault', 'accept_missing', 'quality', 'reports', 'partial_native_stats'}
    trial, row, result, log, manifest, build, protocol = observation('upstream' if use_upstream else 'objective')
    if change == 'waive_fault':
        row['evidence_errors'] = []
    elif change == 'accept_missing':
        row['plan_passed'] = True
    elif change == 'quality':
        row['quality_clearance_passed'] = True
    elif change == 'calls':
        row['native_search'][0]['reported_new_states'] += 1
    elif change == 'callbacks':
        row['callbacks'][0]['metric_evaluations'] += 1
    elif change == 'metric':
        row['trajectory_metrics']['minimum_clearance_m'] = 0.01
    elif change == 'outcome':
        result['passed'] = True
    elif change == 'native_payload':
        log = log.replace('"reason":', '"edited_reason":')
    elif change == 'native_fault':
        row['native_fault'] = True
    elif change == 'timeout':
        row['worker_timeout'] = True
    elif change == 'worker':
        row['worker_exit'] = 0
    elif change == 'binary':
        manifest['installed_sha256']['mtc_plan_smoke'] = '0' * 64
    elif change == 'build':
        row['build_profile_after']['build_type'] = 'Debug'
    elif change == 'reason':
        row['reason'] = 'SUCCESS'
    elif change == 'reports':
        result['reports'] = [dict(fabricated=True)]
    elif change == 'partial_native_stats':
        log += 'Final solution cost inf\n'
    elif change == 'missing_custom_stats':
        log = log.split('\n')[0] + '\n'
        row['native_search'], row['callbacks'], row['evidence_errors'] = [], [], [archive.MISSING_UPSTREAM]
    else:
        result['task_result']['planner_interface_wall_time_s'][0] = float('inf')
        log = 'Info: ' + json.dumps(result['task_result'], separators=(',', ':')) + '\n'
    with pytest.raises(ValueError):
        archive.verify_row(trial, row, result, log, manifest, build, protocol)


def test_verify_only_reports_integrity_without_claiming_missing_coverage_is_valid(monkeypatch, capsys, tmp_path):
    monkeypatch.setattr(sys, 'argv', ['archive', '--study', str(tmp_path), '--verify-only'])
    monkeypatch.setattr(archive, 'verify', lambda path: ({}, [None] * 18, dict(
        dataset_valid=False, evidence_faults=6, descriptive_range_target_met=False), [None] * 499))
    archive.main()
    output = json.loads(capsys.readouterr().out)
    assert output['artifact_integrity_verified'] and output['source_bindings_verified'] == 499
    assert not output['dataset_valid'] and output['evidence_faults'] == 6
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('args', [[], ['--verify-only', '--output', 'should-not-write']])
def test_cli_requires_unambiguous_archive_or_verify_mode(monkeypatch, args):
    monkeypatch.setattr(sys, 'argv', ['archive', '--study', 'fixture', *args])
    with pytest.raises(SystemExit) as error:
        archive.main()
    assert error.value.code == 2
