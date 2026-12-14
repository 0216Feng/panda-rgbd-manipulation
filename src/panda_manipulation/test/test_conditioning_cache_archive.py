"""Native cache evidence cannot be edited into a successful optimization."""

from copy import deepcopy
import importlib.util
import hashlib
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('cache_archive', ROOT / 'scripts/archive_conditioning_cache_ablation.py')
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)
EVIDENCE = ROOT / 'artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/capture'


def observation(index=2):
    snapshot = json.loads((EVIDENCE / 'study_manifest.json').read_text())
    row = json.loads((EVIDENCE / 'measurements.json').read_text())[index - 1]
    trial = archive.matrix(snapshot['protocol'])[index - 1]
    directory = EVIDENCE / f'trial_{index:03d}'
    result = json.loads((directory / 'result.json').read_text())
    # Docker excludes raw logs; actual launch logs are checked by the archive CLI.
    log_fixture = json.dumps(result['task_result'], separators=(',', ':'))
    return trial, row, result, log_fixture


@pytest.mark.parametrize('index', range(1, 13))
def test_all_captured_payload_fixtures_verify(index):
    trial, row, result, log = observation(index)
    archive.verify_observation(trial, row, result, log, trial['capacity'])


def test_payload_fixture_does_not_read_docker_excluded_logs(monkeypatch):
    original = Path.read_text

    def read_without_log(path, *args, **kwargs):
        assert path.suffix != '.log'
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', read_without_log)
    trial, row, result, log = observation()
    archive.verify_observation(trial, row, result, log, trial['capacity'])


@pytest.mark.parametrize('change', [
    'outcome', 'callback_time', 'callback_count', 'task_payload', 'parity',
    'planner', 'physical_claim', 'execution', 'trajectory_metric', 'evidence_fault',
    'status', 'nonfinite_time', 'lifecycle', 'missing_report', 'metric_inventory',
])
def test_native_or_derived_tampering_is_rejected(change):
    trial, row, result, log = observation()
    if change == 'outcome':
        row['plan_passed'] = False
    elif change == 'callback_time':
        row['callbacks'][0]['metric_mean_us'] *= .5
    elif change == 'callback_count':
        row['callbacks'][0]['metric_cache_hits'] += 1
    elif change == 'task_payload':
        result['task_result']['reason'] = 'edited'
    elif change == 'parity':
        result['reports'][0]['metric_cache_parity_failures'] = 1
    elif change == 'planner':
        result['reports'][0]['planner_id'] = 'PRMkConfigDefault'
    elif change == 'physical_claim':
        result['task_result']['physical_execution_verified'] = True
    elif change == 'execution':
        result['task_result']['execution_performed'] = True
    elif change == 'trajectory_metric':
        row['trajectory_metrics']['conditioning_integrated_cost'] = 0
    elif change == 'evidence_fault':
        row['evidence_errors'] = ['missing source']
    elif change == 'status':
        result['task_result']['planner_interface_call_success'][0] = False
    elif change == 'nonfinite_time':
        result['task_result']['planner_interface_wall_time_s'][0] = float('nan')
    elif change == 'lifecycle':
        log += '\nSegmentation fault\n'
    elif change == 'metric_inventory':
        row['trajectory_metrics'].pop('conditioning_integrated_cost')
    else:
        result['reports'].pop()
    with pytest.raises(ValueError):
        archive.verify_observation(trial, row, result, log, trial['capacity'])


def test_archived_negative_target_keeps_fixed_denominators_and_missing_calls():
    snapshot = json.loads((EVIDENCE / 'study_manifest.json').read_text())
    rows = json.loads((EVIDENCE / 'measurements.json').read_text())
    measured = archive.summarize(rows, snapshot['protocol'])
    assert measured == json.loads((EVIDENCE / 'summary.json').read_text())
    assert measured['dataset_valid'] and not measured['descriptive_diagnostic_target_met']
    assert [group['plans_passed'] for group in measured['groups']] == [1, 1]
    assert [group['attempts'] for group in measured['groups']] == [6, 6]
    assert len(measured['matched_call_durations']) == 15
    assert measured['median_metric_duration_reduction'] < 0
    assert not measured['physical_execution_verified'] and not measured['stable_acceptance_completed']


def test_failed_trajectory_metrics_remain_missing_not_zero():
    trial, row, result, log = observation(3)
    assert not row['plan_passed'] and all(value is None for value in row['trajectory_metrics'].values())
    changed = deepcopy(row)
    changed['trajectory_metrics']['conditioning_integrated_cost'] = 0
    with pytest.raises(ValueError, match='trajectory metric differs'):
        archive.verify_observation(trial, changed, result, log, trial['capacity'])


def test_archive_binding_and_report_counts_include_all_attempts():
    metadata = json.loads((EVIDENCE.parent / 'archive_manifest.json').read_text())
    bindings = json.loads((EVIDENCE.parent / 'source_bindings.json').read_text())
    assert len(bindings) == metadata['source_bindings_verified'] == 329
    assert len({(r['attempt'], r['path']) for r in bindings}) == 329
    assert len({r['commit'] for r in bindings}) == 1
    assert metadata['completed_trials'] == 12 and metadata['audited_plans'] == 2
    assert metadata['typed_pipeline_reports'] == 30
    assert metadata['dataset_valid'] and not metadata['descriptive_diagnostic_target_met']
    assert not metadata['physical_execution_verified'] and not metadata['stable_acceptance_completed']


def test_plot_hashes_match_normalized_archive_and_current_tool():
    figures = EVIDENCE.parent / 'figures'
    metadata = json.loads((figures / 'plot_manifest.json').read_text())
    assert metadata['plotted_trials'] == 12 and metadata['matched_call_pairs'] == 15
    assert metadata['dataset_valid']
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    assert metadata['plotting_script_sha256'] == sha(ROOT / 'scripts/plot_conditioning_cache_ablation.py')
    for name, expected in metadata['source_sha256'].items():
        assert sha(EVIDENCE / name) == expected
    assert set(metadata['figure_sha256']) == {'outcomes.png', 'outcomes.svg', 'matched_timing.png', 'matched_timing.svg'}
    for name, expected in metadata['figure_sha256'].items():
        assert sha(figures / name) == expected
