"""Callback diagnostics preserve failed attempts and disclose nested timing."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('conditioning_profile', ROOT / 'scripts/run_conditioning_profile.py')
profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profile)


def report():
    return dict(profiling_schema_version=1, objective_enabled=True, hard_constraints=False,
                search_cost_evaluations=2, search_metric_evaluations=3,
                search_metric_elapsed_ns=8000000000, conditioning_validity_calls=1,
                conditioning_validity_elapsed_ns=3000000000, objective_elapsed_ns=6000000000,
                solve_wall_time_s=3.0, audit_wall_time_s=.01, success=False,
                solution_available=True, approximate_solution=True, solution_difference=.5)


def rows():
    protocol = json.loads(profile.PROTOCOL.read_text())
    return [dict(mode=trial['mode'], seed=trial['seed'], plan_passed=False, evidence_errors=[],
                 callbacks=profile.callback_rows([report()])) for trial in profile.matrix(protocol)]


def test_profile_matrix_keeps_all_original_seeds_and_alternates_order():
    protocol = json.loads(profile.PROTOCOL.read_text())
    matrix = profile.matrix(protocol)
    assert len(matrix) == 6
    assert len({(t['seed'], t['mode']) for t in matrix}) == 6
    assert [matrix[i]['mode'] for i in (0, 2, 4)] == ['control', 'objective', 'control']
    assert all(t['planner'] == 'RRTstarkConfigDefault' and t['task']['id'] == 'baseline_free' for t in matrix)


def test_failed_approximate_callback_is_retained_with_no_cpu_fraction():
    row = profile.callback_rows([report()])[0]
    assert row['exact_plan'] is False and row['approximate_solution'] is True
    assert row['metric_elapsed_s'] == 8.0 and row['solve_wall_s'] == 3.0
    assert 'cpu_fraction' not in row
    assert row['metric_mean_us'] == pytest.approx(8000000 / 3)


def test_zero_callbacks_have_undefined_mean_not_zero():
    item = report()
    item.update(search_cost_evaluations=0, search_metric_evaluations=0,
                conditioning_validity_calls=0, search_metric_elapsed_ns=0,
                objective_elapsed_ns=0, conditioning_validity_elapsed_ns=0)
    assert profile.callback_rows([item])[0]['metric_mean_us'] is None


def test_bad_profile_cannot_produce_diagnostic_rows():
    item = report()
    item['search_metric_evaluations'] = 4
    with pytest.raises(ValueError):
        profile.callback_rows([item])


@pytest.mark.parametrize('change', ['objective_mode', 'hard_mode'])
def test_typed_mode_mismatch_is_evidence_fault_not_planning_failure(change):
    item = report()
    if change == 'objective_mode':
        item['objective_enabled'] = False
    else:
        item['hard_constraints'] = True
    with pytest.raises(ValueError, match='mode differs'):
        profile.callback_rows([item], mode='objective')


def test_all_failed_plans_can_be_a_valid_complete_diagnostic_dataset():
    result = profile.summary(rows())
    assert result['complete'] and result['dataset_valid']
    assert all(g['attempts'] == 3 and g['plans_passed'] == 0 for g in result['groups'])
    assert result['physical_execution_verified'] is False
    assert result['general_performance_improvement_demonstrated'] is False


@pytest.mark.parametrize('change', ['partial', 'duplicate', 'evidence_fault', 'foreign_seed'])
def test_incomplete_or_faulty_profiles_do_not_pass(change):
    samples = deepcopy(rows())
    if change == 'partial':
        samples.pop()
    elif change == 'duplicate':
        samples[-1] = deepcopy(samples[0])
    elif change == 'foreign_seed':
        samples[-1]['seed'] = 999
    else:
        samples[0]['evidence_errors'] = ['missing callback reports']
    assert profile.summary(samples)['dataset_valid'] is False
