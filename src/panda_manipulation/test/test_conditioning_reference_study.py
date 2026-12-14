"""Reference agreement cannot replace native failures or full-task release gates."""

import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_conditioning_reference as study
from test_conditioning_reference import report as reference_report


def protocol():
    return json.loads(study.PROTOCOL.read_text())


def rows():
    report = reference_report()
    return [dict(task_id=t['task']['id'], seed=t['seed'], adaptive=t['adaptive'],
                 evidence_errors=[], worker_timeout=False, native_fault=False,
                 plan_passed=True, quality_clearance_passed=False,
                 reports=[{**report, 'reference_checked_edges': 4} for _ in range(3)])
            for t in study.matrix(protocol())]


def test_complete_matrix_keeps_blocked_rrtstar_and_feasible_prm_cells():
    matrix = study.matrix(protocol())
    assert len(matrix) == 18
    assert {r['task']['id'] for r in matrix} == {'free_rrtstar', 'barrier_rrtstar', 'barrier_prm'}
    assert {r['planner'] for r in matrix} == {'RRTstarkConfigDefault', 'PRMkConfigDefault'}
    for a, b in zip(matrix[::2], matrix[1::2]):
        assert a['task'] == b['task'] and a['seed'] == b['seed']
        assert a['adaptive'] is not b['adaptive']
    assert protocol()['planning_budget_s'] == 3.0
    assert protocol()['minimum_quality_clearance_m'] == .005
    assert protocol()['maximum_coarse_fine_relative_error'] == .0001
    assert protocol()['maximum_adaptive_fine_relative_error'] == .001


def test_grid_coverage_target_cannot_claim_true_error_or_candidate_readiness():
    summary = study.summarize(rows(), protocol())
    assert summary['complete'] and summary['dataset_valid']
    assert summary['descriptive_reference_target_met']
    assert summary['positive_reference_reports'] == 54
    assert summary['positive_reference_edges'] == 216
    for key in ('mathematical_true_error_verified', 'candidate_ready', 'full_task_verified',
                'physical_execution_verified', 'stable_acceptance_completed',
                'general_performance_improvement_demonstrated'):
        assert summary[key] is False


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'worker_timeout', 'native_fault', 'evidence_errors'])
def test_missing_faulted_or_untrusted_evidence_cannot_pass_coverage(fault):
    data = rows()
    if fault == 'missing':
        data.pop()
    elif fault == 'duplicate':
        data[-1] = data[0]
    elif fault == 'evidence_errors':
        data[0][fault] = ['invalid reference schema']
        data[0]['reports'] = [{}]
    else:
        data[0][fault] = True
    summary = study.summarize(data, protocol())
    assert not summary['dataset_valid'] and not summary['descriptive_reference_target_met']


def test_native_planning_failures_remain_valid_negative_reference_evidence():
    data = rows()
    for row in data:
        row['plan_passed'] = False
        row['reports'] = []
    summary = study.summarize(data, protocol())
    assert summary['dataset_valid'] and not summary['descriptive_reference_target_met']
    assert summary['positive_reference_reports'] == 0
    assert summary['maximum_positive_adaptive_fine_relative_error'] is None


def test_observed_reference_rejection_fails_target_without_invalidating_evidence():
    data = rows()
    data[0]['plan_passed'] = False
    data[0]['reports'][0].update(success=False, reference_audit_passed=False, reference_failed_edges=1)
    summary = study.summarize(data, protocol())
    assert summary['dataset_valid']
    assert summary['reference_failed_edges'] == 1
    assert not summary['descriptive_reference_target_met']


def native_fixture():
    path = ROOT / 'artifacts/baselines/m2_conditioning_integration_v1_20261003/capture/trial_001/result.json'
    result = json.loads(path.read_text())
    for report in result['reports']:
        report.update(reference_report())
    return result


def test_live_measurements_bind_reference_to_all_native_pipeline_calls():
    callbacks = study.measurements(native_fixture(), False, 'RRTstarkConfigDefault')
    assert len(callbacks) == 3


@pytest.mark.parametrize('change', ['wrong_planner', 'missing_report', 'missing_reference', 'wrong_status', 'nonfinite_time'])
def test_live_measurement_inconsistency_is_not_counted_as_algorithm_failure(change):
    result = native_fixture()
    if change == 'wrong_planner':
        result['reports'][0]['planner_id'] = 'PRMkConfigDefault'
    elif change == 'missing_report':
        result['reports'].pop()
    elif change == 'missing_reference':
        result['reports'][0].pop('reference_schema_version')
    elif change == 'wrong_status':
        result['task_result']['planner_interface_call_success'][0] = False
    else:
        result['task_result']['planner_interface_wall_time_s'][0] = float('inf')
    with pytest.raises(ValueError):
        study.measurements(result, False, 'RRTstarkConfigDefault')
