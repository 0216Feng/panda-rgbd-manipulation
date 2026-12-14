"""Returned-edge agreement cannot hide native task or common-validation failure."""

from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import archive_conditioning_reference as archive


def observation(index=14):
    capture = ROOT / 'artifacts/baselines/m2_conditioning_reference_v1_20261003/capture'
    snapshot = json.loads((capture / 'study_manifest.json').read_text())
    row = json.loads((capture / 'measurements.json').read_text())[index - 1]
    directory = capture / row['capture_directory']
    result = json.loads((directory / 'result.json').read_text())
    manifest = json.loads((directory / 'manifest.json').read_text())
    trial = snapshot['matrix'][index - 1]
    log = 'Info: ' + json.dumps(result['task_result'], separators=(',', ':')) + '\n'
    return trial, row, result, log, manifest, deepcopy(snapshot['build_profile']), snapshot['protocol']


@pytest.mark.parametrize('index', [1, 2, 7, 8, 13, 14, 15, 16, 17, 18])
def test_native_outcomes_remain_separate_from_reference_agreement(index):
    archive.verify_row(*observation(index))


def test_downstream_rejection_is_not_a_reference_or_task_success():
    trial, row, result, log, manifest, build, protocol = observation()
    assert all(report['reference_audit_passed'] for report in result['reports'])
    assert result['task_result']['planner_interface_call_success'] == [True, True, True]
    assert result['task_result']['trajectory_validation_passed'] is False
    assert row['plan_passed'] is False
    assert all(value is None for value in row['trajectory_metrics'].values())
    archive.verify_row(trial, row, result, log, manifest, build, protocol)


@pytest.mark.parametrize('change', [
    'mode', 'schema', 'samples', 'error', 'reports', 'quality', 'metric', 'build',
    'worker', 'outcome', 'native_payload', 'reason', 'timeout', 'planner',
    'native_calls', 'reference_disabled', 'failed_edges', 'physics',
])
def test_report_or_native_evidence_tampering_is_rejected(change):
    trial, row, result, log, manifest, build, protocol = observation()
    if change == 'mode':
        result['reports'][0]['adaptive_cost_integration'] = False
    elif change == 'schema':
        result['reports'][0]['reference_schema_version'] = 0
    elif change == 'samples':
        result['reports'][0]['reference_density_samples'] = 50001
    elif change == 'error':
        result['reports'][0]['reference_max_adaptive_fine_relative_error'] = .002
    elif change == 'reports':
        row['reports'] = []
    elif change == 'quality':
        row['quality_clearance_passed'] = True
    elif change == 'metric':
        row['trajectory_metrics']['conditioning_integrated_cost'] = 0
    elif change == 'build':
        row['build_profile_after']['build_type'] = 'Debug'
    elif change == 'worker':
        row['worker_exit'] = 0
    elif change == 'outcome':
        result['passed'] = True
    elif change == 'native_payload':
        log = log.replace('"reason":', '"edited_reason":')
    elif change == 'reason':
        row['reason'] = 'SUCCESS'
    elif change == 'timeout':
        row['worker_timeout'] = True
    elif change == 'planner':
        result['reports'][0]['planner_id'] = 'RRTstarkConfigDefault'
    elif change == 'native_calls':
        result['task_result']['planner_interface_call_success'] = [False, True, True]
        log = 'Info: ' + json.dumps(result['task_result']) + '\n'
    elif change == 'reference_disabled':
        result['reports'][0]['reference_audit_enabled'] = False
    elif change == 'failed_edges':
        result['reports'][0]['reference_failed_edges'] = 1
    else:
        result['task_result']['physical_execution_verified'] = True
        log = 'Info: ' + json.dumps(result['task_result']) + '\n'
    with pytest.raises(ValueError):
        archive.verify_row(trial, row, result, log, manifest, build, protocol)


def test_empty_world_clearance_cannot_be_imputed_as_zero():
    args = list(observation(1))
    args[2]['task_result']['minimum_clearance_m'] = 0
    args[1]['trajectory_metrics']['minimum_clearance_m'] = 0
    args[3] = args[3].replace('"minimum_clearance_m":null', '"minimum_clearance_m":0')
    with pytest.raises(ValueError, match='empty-world clearance'):
        archive.verify_row(*args)


def test_frozen_archive_keeps_all_attempts_and_no_release_claim():
    base = ROOT / 'artifacts/baselines/m2_conditioning_reference_v1_20261003'
    summary = json.loads((base / 'capture/summary.json').read_text())
    manifest = json.loads((base / 'archive_manifest.json').read_text())
    bindings = json.loads((base / 'source_bindings.json').read_text())
    assert summary['completed_trials'] == 18
    assert summary['typed_reports'] == 48
    assert sum(group['plans_passed'] for group in summary['groups']) == 11
    assert summary['positive_reference_reports'] == 42
    assert summary['positive_reference_edges'] == 2620
    assert summary['reference_failed_edges'] == 0
    assert len(bindings) == manifest['source_bindings_verified'] == 537
    assert manifest['descriptive_reference_target_met'] is True
    for field in ('mathematical_true_error_verified', 'candidate_ready', 'full_task_verified',
                  'physical_execution_verified', 'stable_acceptance_completed',
                  'general_performance_improvement_demonstrated'):
        assert summary[field] is manifest[field] is False
