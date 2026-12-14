"""Archived paired-copy evidence must not hide failures or invent improvement."""

import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('single_copy_archive', ROOT / 'scripts/archive_conditioning_single_copy.py')
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)
BASE = ROOT / 'artifacts/baselines/m2_conditioning_single_copy_v1_20261003'


def observation(index=2):
    snapshot = archive.read_json(BASE / 'capture/study_manifest.json')
    row = archive.read_json(BASE / 'capture/measurements.json')[index - 1]
    trial = archive.matrix(snapshot['protocol'])[index - 1]
    directory = BASE / f'capture/trial_{index:03d}'
    result, manifest = (archive.read_json(directory / name) for name in ('result.json', 'manifest.json'))
    # Native logs are independently reverified by the CLI; Docker omits .log files.
    return trial, row, result, json.dumps(result['task_result'], separators=(',', ':')), manifest, snapshot['build_profile']


@pytest.mark.parametrize('index', range(1, 13))
def test_every_success_and_failed_native_payload_fixture_is_retained(index):
    archive.verify_row(*observation(index))


@pytest.mark.parametrize('change', [
    'outcome', 'callback_time', 'callback_counter', 'copy_mode', 'parity_failures',
    'parity_stride', 'metric_cache', 'physical_claim', 'execution', 'task_reason',
    'native_fault', 'missing_stage', 'trajectory_metric', 'build_type', 'build_before',
    'installed_binary', 'fast_math', 'optimization_override', 'schema_bool', 'wrong_compile_source',
])
def test_modified_measurements_modes_or_build_evidence_fail_closed(change):
    trial, row, result, log, manifest, build = observation()
    if change == 'outcome':
        row['plan_passed'] = False
    elif change == 'callback_time':
        row['callbacks'][0]['metric_mean_us'] *= .5
    elif change == 'callback_counter':
        row['callbacks'][0]['single_copy_parity_checks'] += 1
    elif change == 'copy_mode':
        result['reports'][0]['single_copy_evaluation'] = False
    elif change == 'parity_failures':
        result['reports'][0]['single_copy_parity_failures'] = 1
    elif change == 'parity_stride':
        result['reports'][0]['single_copy_parity_checks'] += 1
    elif change == 'metric_cache':
        result['reports'][0]['metric_cache_capacity'] = 8192
    elif change == 'physical_claim':
        result['task_result']['physical_execution_verified'] = True
    elif change == 'execution':
        result['task_result']['execution_performed'] = True
    elif change == 'task_reason':
        result['task_result']['reason'] = 'edited'
    elif change == 'native_fault':
        log += '\nSegmentation fault\n'
    elif change == 'missing_stage':
        result['reports'].pop()
    elif change == 'trajectory_metric':
        row['trajectory_metrics']['conditioning_integrated_cost'] = 0
    elif change == 'build_type':
        build['build_type'] = ''
    elif change == 'build_before':
        row['build_profile_before']['cache_sha256'] = 'a' * 64
    elif change == 'installed_binary':
        manifest['installed_sha256']['conditioned_ompl_planner'] = 'a' * 64
    elif change == 'fast_math':
        build['targets']['conditioned_ompl_planner']['arguments'].append('-ffast-math')
    elif change == 'optimization_override':
        build['targets']['conditioned_ompl_planner']['arguments'].append('-O0')
    elif change == 'schema_bool':
        build['schema_version'] = True
    else:
        args = build['targets']['conditioned_ompl_planner']['arguments']
        args[args.index('-c') + 1] = 'ROOT/src/wrong.cpp'
    with pytest.raises(ValueError):
        archive.verify_row(trial, row, result, log, manifest, build)


def test_payload_fixture_has_no_docker_excluded_log_dependency(monkeypatch):
    original = Path.read_text

    def without_logs(path, *args, **kwargs):
        assert path.suffix != '.log'
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', without_logs)
    archive.verify_row(*observation())


def test_timing_target_does_not_turn_barrier_failures_into_physical_success():
    snapshot = archive.read_json(BASE / 'capture/study_manifest.json')
    rows = archive.read_json(BASE / 'capture/measurements.json')
    measured = archive.summarize(rows, snapshot['protocol'])
    assert measured == archive.read_json(BASE / 'capture/summary.json')
    assert measured['complete'] and measured['dataset_valid'] and measured['descriptive_diagnostic_target_met']
    assert len(measured['matched_call_durations']) == 15
    assert measured['median_metric_duration_reduction'] == pytest.approx(.06905893386587603)
    assert [g['plans_passed'] for g in measured['groups']] == [3, 3]
    assert all(not r['plan_passed'] and not r['quality_clearance_passed'] for r in rows if r['task_id'].endswith('barrier'))
    assert measured['groups'][1]['parity_checks'] == 106550 and measured['groups'][1]['parity_failures'] == 0
    assert not measured['general_performance_improvement_demonstrated']
    assert not measured['physical_execution_verified'] and not measured['stable_acceptance_completed']


def test_failed_tasks_cannot_acquire_zero_filled_trajectory_metrics():
    data = observation(7)
    assert not data[1]['plan_passed'] and all(v is None for v in data[1]['trajectory_metrics'].values())
    data[1]['trajectory_metrics']['conditioning_integrated_cost'] = 0
    with pytest.raises(ValueError, match='trajectory metric differs'):
        archive.verify_row(*data)


def test_all_attempt_bindings_and_plot_hashes_are_present():
    metadata = archive.read_json(BASE / 'archive_manifest.json')
    bindings = archive.read_json(BASE / 'source_bindings.json')
    assert len(bindings) == metadata['source_bindings_verified'] == 342
    assert len({(r['attempt'], r['path']) for r in bindings}) == 342
    assert metadata['completed_trials'] == 12 and metadata['audited_plans'] == 6
    assert metadata['typed_pipeline_reports'] == 30
    plots = archive.read_json(BASE / 'figures/plot_manifest.json')
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    assert plots['plotted_trials'] == 12 and plots['matched_call_pairs'] == 15
    assert sha(ROOT / 'scripts/plot_conditioning_single_copy.py') == plots['plotting_script_sha256']
    for name, expected in plots['source_sha256'].items():
        assert sha(BASE / 'capture' / name) == expected
    assert set(plots['figure_sha256']) == {'outcomes.png', 'outcomes.svg', 'matched_timing.png', 'matched_timing.svg'}
    for name, expected in plots['figure_sha256'].items():
        assert sha(BASE / 'figures' / name) == expected
