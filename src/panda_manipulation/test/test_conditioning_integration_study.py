"""Keep the paired edge-cost diagnosis separate from numerical/physical acceptance."""

import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_conditioning_integration as study


def protocol():
    return json.loads(study.PROTOCOL.read_text())


def rows():
    return [dict(task_id=t['task']['id'], seed=t['seed'], adaptive=t['adaptive'],
                 evidence_errors=[], worker_timeout=False, native_fault=False,
                 plan_passed=False, quality_clearance_passed=False,
                 reports=[dict(search_cost_evaluations=100 if not t['adaptive'] else 50, success=False)])
            for t in study.matrix(protocol())]


def test_matrix_preserves_all_paired_cells_and_balances_first_mode():
    matrix = study.matrix(protocol())
    assert len(matrix) == 12
    assert sum(t['adaptive'] is True for t in matrix) == 6
    assert [t['adaptive'] for t in matrix[::2]] == [False, True, False, True, False, True]
    for first, second in zip(matrix[::2], matrix[1::2]):
        assert first['task'] == second['task'] and first['seed'] == second['seed']
        assert first['adaptive'] is not second['adaptive']


def test_all_native_failures_can_be_complete_valid_negative_evidence():
    summary = study.summarize(rows(), protocol())
    assert summary['complete'] and summary['dataset_valid']
    assert summary['median_cost_callback_reduction'] == .5
    assert all(g['plans_passed'] == 0 and g['quality_plans_passed'] == 0 for g in summary['groups'])
    for key in ('candidate_ready', 'numerical_accuracy_verified', 'physical_execution_verified',
                'stable_acceptance_completed', 'general_performance_improvement_demonstrated',
                'full_task_verified', 'original_ompl_log_coverage_verified'):
        assert summary[key] is False


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'worker_timeout', 'native_fault', 'evidence_errors'])
def test_incomplete_or_faulted_attempts_do_not_form_a_valid_diagnosis(fault):
    data = rows()
    if fault == 'missing':
        data.pop()
    elif fault == 'duplicate':
        data[-1] = data[0]
    elif fault == 'evidence_errors':
        data[0][fault] = ['wrong mode readback']
    else:
        data[0][fault] = True
    assert study.summarize(data, protocol())['dataset_valid'] is False


def test_missing_stages_are_not_filled_with_zero_or_imputed_success():
    data = rows()
    data[0]['reports'].append(dict(search_cost_evaluations=200, success=True))
    summary = study.summarize(data, protocol())
    assert len(summary['matched_reached_calls']) == 6
    assert all(p['reached_call'] == 1 for p in summary['matched_reached_calls'])


def test_native_commands_change_only_the_selected_cost_mode():
    p = protocol()
    assert p['planning_budget_s'] == 3.0 and p['trial_timeout_s'] == 40.0
    assert p['minimum_quality_clearance_m'] == .005 and p['collision_segment_fraction'] == .001
    assert p['metric_cache_capacity'] == 0 and p['single_copy_evaluation'] is False
    first = study.matrix(p)[0]
    command = study.trial_command(first, ROOT / 'artifacts/runs/fixture', p)
    assert command.count('--planning-budget-s') == 1
    assert command[command.index('--planning-budget-s') + 1] == '3.0'
    assert command[command.index('--mode') + 1] == 'objective'
