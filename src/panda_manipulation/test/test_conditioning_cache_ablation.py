"""Cache diagnosis keeps hard fixtures and cannot convert timing into physics."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('cache_ablation', ROOT / 'scripts/run_conditioning_cache_ablation.py')
study = importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def protocol():
    return json.loads(study.PROTOCOL.read_text())


def report(capacity):
    return dict(objective_enabled=True, hard_constraints=False, profiling_schema_version=1,
                search_metric_evaluations=1000, search_cost_evaluations=900, conditioning_validity_calls=100,
                search_metric_elapsed_ns=4000000 if capacity else 20000000,
                objective_elapsed_ns=3000000, conditioning_validity_elapsed_ns=1000000,
                solve_wall_time_s=3.0, audit_wall_time_s=.01, success=False,
                solution_available=True, approximate_solution=True, solution_difference=.5,
                metric_cache_schema_version=1, metric_cache_capacity=capacity,
                metric_cache_hits=768 if capacity else 0, metric_computations=232 if capacity else 1000,
                metric_cache_entries=232 if capacity else 0, metric_cache_evictions=0,
                metric_invalid_inputs=0, metric_cache_parity_checks=3 if capacity else 0,
                metric_cache_parity_failures=0)


def rows():
    return [dict(task_id=t['task']['id'], seed=t['seed'], capacity=t['capacity'], plan_passed=bool(t['capacity']),
                 quality_clearance_passed=None, evidence_errors=[],
                 callbacks=study.measured_callbacks([report(t['capacity']) for _ in range(3)], t['capacity']))
            for t in study.matrix(protocol())]


def test_twelve_cells_keep_hard_barrier_and_balanced_cache_order():
    trials = study.matrix(protocol())
    assert len(trials) == 12
    assert len({(t['task']['id'], t['seed'], t['capacity']) for t in trials}) == 12
    starts = [trials[i]['capacity'] for i in range(0, 12, 2)]
    assert starts.count(0) == starts.count(8192) == 3
    assert {t['task']['scene_profile'] for t in trials} == {'none', 'barrier'}
    assert all(t['mode'] == 'objective' for t in trials)


def test_failed_plan_callbacks_keep_cache_and_parity_measurements():
    measured = study.measured_callbacks([report(8192)], 8192)[0]
    assert measured['exact_plan'] is False
    assert measured['metric_cache_hits'] == 768 and measured['metric_computations'] == 232
    assert measured['metric_cache_parity_checks'] == 3


def test_parity_fault_cannot_produce_positive_diagnostic_measurements():
    item = report(8192)
    item['metric_cache_parity_failures'] = 1
    with pytest.raises(ValueError):
        study.measured_callbacks([item], 8192)


def test_diagnostic_reduction_is_not_general_performance_or_physics():
    state = study.summarize(rows(), protocol())
    assert state['complete'] and state['dataset_valid']
    assert state['descriptive_diagnostic_target_met']
    assert state['median_metric_duration_reduction'] == pytest.approx(.8)
    assert len(state['matched_call_durations']) == 18
    assert state['physical_execution_verified'] is False
    assert state['general_performance_improvement_demonstrated'] is False


def test_success_loss_prevents_target_even_with_fast_callbacks():
    samples = rows()
    for row in samples:
        row['plan_passed'] = row['capacity'] == 0
    state = study.summarize(samples, protocol())
    assert state['dataset_valid'] and not state['descriptive_diagnostic_target_met']


@pytest.mark.parametrize('change', ['partial', 'duplicate', 'fault'])
def test_incomplete_or_faulty_data_does_not_pass(change):
    samples = deepcopy(rows())
    if change == 'partial':
        samples.pop()
    elif change == 'duplicate':
        samples[-1] = deepcopy(samples[0])
    else:
        samples[0]['evidence_errors'] = ['missing cache diagnostics']
    state = study.summarize(samples, protocol())
    assert not state['dataset_valid'] and not state['descriptive_diagnostic_target_met']
