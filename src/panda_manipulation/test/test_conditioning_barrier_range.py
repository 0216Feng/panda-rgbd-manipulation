"""Range diagnostics keep collision/budget controls and all failed stages."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('barrier_range', ROOT / 'scripts/run_conditioning_barrier_range.py')
study = importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def protocol():
    return json.loads(study.PROTOCOL.read_text())


def log_fixture(distance=6.712660, calls=2):
    text = f"Debug: The value of parameter 'range' is now: '{distance}'\n"
    for call in range(calls):
        cost, goals = ('1.928', 10) if call == 0 else ('inf', 0)
        text += (f'Info: panda_arm/panda_arm[RRTstarkConfigDefault]: Created 103 new states. '
                 f'Checked 5356 rewire options. {goals} goal states in tree. Final solution cost {cost}\n')
    return text


def result_fixture(mode='objective'):
    path = ROOT / 'artifacts/baselines/m2_conditioning_single_copy_v1_20261003/capture/trial_007/result.json'
    result = json.loads(path.read_text())
    if mode == 'upstream':
        result['reports'] = []
    else:
        for report in result['reports']:
            report.update(single_copy_evaluation=False, single_copy_computations=0,
                          single_copy_parity_checks=0, single_copy_parity_failures=0)
            if mode == 'control':
                report.update(objective_enabled=False, search_cost_evaluations=0, objective_elapsed_ns=0,
                              search_metric_evaluations=report['conditioning_validity_calls'],
                              metric_computations=report['conditioning_validity_calls'])
    return result


def samples():
    return [dict(seed=t['seed'], range=t['range'], mode=t['mode'], evidence_errors=[],
                 worker_timeout=False, native_fault=False,
                 plan_passed=t['range'] == .4, quality_clearance_passed=t['range'] == .4,
                 native_search=study.native_search_stats(log_fixture(.4 if t['range'] else 6.712660)),
                 callbacks=[], reason='fixture') for t in study.matrix(protocol())]


def test_all_eighteen_cells_rotate_modes_and_preserve_failed_scene_controls():
    trials = study.matrix(protocol())
    assert len(trials) == len({(t['seed'], t['range'], t['mode']) for t in trials}) == 18
    first = [trials[i]['mode'] for i in range(0, 18, 3)]
    assert {mode: first.count(mode) for mode in protocol()['modes']} == {mode: 2 for mode in protocol()['modes']}
    assert all(t['task']['joint_fixture'] == 'baseline' and t['task']['scene_profile'] == 'barrier' for t in trials)
    assert protocol()['planning_budget_s'] == 3 and protocol()['collision_segment_fraction'] == .001
    assert protocol()['single_copy_evaluation'] is False and protocol()['metric_cache_capacity'] == 0


def test_commands_change_only_the_preregistered_range_control(tmp_path):
    trials = study.matrix(protocol())
    for trial in trials:
        effective = {**protocol(), 'planner_range': trial['range']}
        cmd = study.trial_command(trial, tmp_path, effective)
        assert cmd[cmd.index('--planner-range') + 1] == str(trial['range'])
        assert cmd[cmd.index('--planning-budget-s') + 1] == '3.0'
        assert cmd[cmd.index('--scene-profile') + 1] == 'barrier'


def test_native_failed_search_keeps_infinite_cost_as_missing_not_success():
    stats = study.native_search_stats(log_fixture())
    assert len(stats) == 2 and stats[1]['finite_final_solution_cost'] is None
    assert stats[1]['final_solution_cost_token'] == 'inf'
    assert stats[1]['reported_new_states'] == 103 and stats[1]['native_range'] == 6.712660
    assert json.loads(json.dumps(stats, allow_nan=False)) == stats


@pytest.mark.parametrize('mode', ['upstream', 'control', 'objective'])
def test_each_mode_covers_actual_failed_task_calls_without_inventing_reports(mode):
    stats, callbacks = study.measurements(result_fixture(mode), log_fixture(), mode, 0)
    assert len(stats) == 2
    assert len(callbacks) == (0 if mode == 'upstream' else 2)


@pytest.mark.parametrize('change', [
    'native_range', 'missing_range', 'nan_cost', 'missing_call', 'nonfinite_time',
    'cache', 'single_copy', 'missing_profile', 'wrong_planner', 'upstream_reports', 'fake_exact',
])
def test_missing_or_inconsistent_native_work_evidence_is_rejected(change):
    result, log, distance, mode = result_fixture(), log_fixture(), 0, 'objective'
    if change == 'native_range':
        distance = .4
    elif change == 'missing_range':
        log = log.split('\n', 1)[1]
    elif change == 'nan_cost':
        log = log.replace('cost inf', 'cost nan')
    elif change == 'missing_call':
        log = log_fixture(calls=1)
    elif change == 'nonfinite_time':
        result['task_result']['planner_interface_wall_time_s'][0] = float('inf')
    elif change == 'cache':
        result['reports'][0]['metric_cache_capacity'] = 8192
    elif change == 'single_copy':
        result['reports'][0]['single_copy_evaluation'] = True
    elif change == 'missing_profile':
        result['reports'][0].pop('profiling_schema_version')
    elif change == 'wrong_planner':
        result['reports'][0]['planner_id'] = 'PRMkConfigDefault'
    elif change == 'upstream_reports':
        mode = 'upstream'
    else:
        result = result_fixture('upstream')
        mode = 'upstream'
        result['task_result']['planner_interface_call_success'][1] = True
    with pytest.raises(ValueError):
        study.measurements(result, log, mode, distance)


def test_positive_range_result_is_descriptive_not_physical_or_stable():
    measured = study.summarize(samples(), protocol())
    assert measured['complete'] and measured['dataset_valid'] and measured['descriptive_range_target_met']
    assert not measured['physical_execution_verified'] and not measured['stable_acceptance_completed']
    assert not measured['general_performance_improvement_demonstrated']


@pytest.mark.parametrize('change', ['partial', 'duplicate', 'fault', 'native_fault', 'timeout', 'margin', 'no_gain'])
def test_partial_faulted_or_low_clearance_data_cannot_pass(change):
    rows = deepcopy(samples())
    if change == 'partial':
        rows.pop()
    elif change == 'duplicate':
        rows[-1] = rows[0]
    elif change == 'fault':
        rows[0]['evidence_errors'] = ['missing native range']
    elif change == 'native_fault':
        rows[0]['native_fault'] = True
    elif change == 'timeout':
        rows[0]['worker_timeout'] = True
    elif change == 'margin':
        for row in rows:
            row['quality_clearance_passed'] = False
    else:
        for row in rows:
            row['plan_passed'] = True
    assert not study.summarize(rows, protocol())['descriptive_range_target_met']
