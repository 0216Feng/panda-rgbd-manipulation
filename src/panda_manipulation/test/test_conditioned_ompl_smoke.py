"""Planner report evidence fails closed; upstream launch remains opt-in."""
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('conditioned_smoke', ROOT / 'scripts/run_conditioned_ompl_smoke.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def report():
    return dict(objective_enabled=True, hard_constraints=False, success=True,
                search_cost_evaluations=40,
                solution_available=True, approximate_solution=False, solution_difference=0.0,
                checked_samples=10, min_sigma=0.1, max_condition=4.0, min_joint_margin=0.1,
                max_joint_step=0.01, joint_path_length=1.0, integrated_cost=1.5)


def test_valid_report():
    assert module.report_errors([report()], enabled=True, hard=False) == []


def profiled_report():
    item = report()
    item.update(profiling_schema_version=1, search_metric_evaluations=60,
                search_metric_elapsed_ns=8000000000, conditioning_validity_calls=20,
                conditioning_validity_elapsed_ns=3000000000, objective_elapsed_ns=6000000000,
                solve_wall_time_s=3.0, audit_wall_time_s=.01)
    return item


def test_profiled_report_accepts_nested_concurrent_sums_above_wall_time():
    assert module.report_errors([profiled_report()], enabled=True, hard=False, require_profile=True) == []


@pytest.mark.parametrize('field,value', [
    ('profiling_schema_version', True), ('profiling_schema_version', 0),
    ('search_metric_evaluations', True), ('search_metric_elapsed_ns', -1),
    ('conditioning_validity_calls', 1.5), ('conditioning_validity_elapsed_ns', None),
    ('objective_elapsed_ns', -1), ('solve_wall_time_s', float('inf')),
    ('audit_wall_time_s', float('nan')), ('audit_wall_time_s', True),
])
def test_profile_evidence_rejected(field, value):
    item = profiled_report()
    item[field] = value
    assert module.profiling_errors(item)


def test_profile_counters_cover_both_callback_types():
    item = profiled_report()
    item['search_metric_evaluations'] = 59
    assert module.profiling_errors(item)


def test_disabled_objective_cannot_report_objective_work():
    item = profiled_report()
    item['objective_enabled'] = False
    assert module.profiling_errors(item)
    item.update(search_cost_evaluations=0, search_metric_evaluations=20, objective_elapsed_ns=0)
    assert module.profiling_errors(item) == []


def test_historical_unprofiled_report_is_not_relabelled_as_profiled():
    assert module.report_errors([report()], enabled=True, hard=False) == []
    assert module.report_errors([report()], enabled=True, hard=False, require_profile=True)


def cached_report():
    item = profiled_report()
    item.update(metric_cache_schema_version=1, metric_cache_capacity=8192, metric_cache_entries=4,
                metric_cache_hits=56, metric_computations=4, metric_invalid_inputs=0,
                metric_cache_evictions=0, metric_cache_parity_checks=0, metric_cache_parity_failures=0)
    return item


def test_cache_report_accounts_for_hits_and_computations():
    assert module.cache_errors(cached_report(), 8192) == []


@pytest.mark.parametrize('field,value', [
    ('metric_cache_schema_version', True), ('metric_cache_capacity', 32769),
    ('metric_cache_entries', 9000), ('metric_cache_hits', -1),
    ('metric_computations', 3), ('metric_invalid_inputs', True),
    ('metric_cache_evictions', 1.5), ('metric_cache_parity_checks', 1),
    ('metric_cache_parity_failures', 1),
])
def test_cache_report_rejects_missing_or_inconsistent_evidence(field, value):
    item = cached_report()
    item[field] = value
    assert module.cache_errors(item, 8192)


def test_disabled_cache_has_no_activity():
    item = cached_report()
    item.update(metric_cache_capacity=0, metric_cache_entries=0, metric_cache_hits=0, metric_computations=60)
    assert module.cache_errors(item, 0) == []
    item['metric_cache_evictions'] = 1
    assert module.cache_errors(item, 0)


def test_cache_capacity_readback_must_match_request():
    assert module.cache_errors(cached_report(), 0)


def test_every_256th_cache_hit_is_recomputed():
    item = cached_report()
    item.update(search_metric_evaluations=560, metric_cache_hits=512, metric_computations=48,
                metric_cache_parity_checks=2)
    assert module.cache_errors(item, 8192) == []
    item['metric_cache_parity_checks'] = 1
    assert module.cache_errors(item, 8192)


def test_missing_report():
    assert module.report_errors([], enabled=True, hard=False)


@pytest.mark.parametrize('field', ['min_sigma', 'max_condition', 'min_joint_margin',
                                  'max_joint_step', 'joint_path_length', 'integrated_cost'])
@pytest.mark.parametrize('value', [float('nan'), float('inf'), -0.01, None])
def test_bad_metric_rejected(field, value):
    item = report()
    item[field] = value
    assert module.report_errors([item], enabled=True, hard=False)


def test_mode_mismatch():
    assert module.report_errors([report()], enabled=False, hard=False)


def test_unconsumed_objective():
    item = report()
    item['search_cost_evaluations'] = 0
    assert module.report_errors([item], enabled=True, hard=False)


def test_missing_samples():
    item = report()
    item['checked_samples'] = 0
    assert module.report_errors([item], enabled=True, hard=False)


def test_bounded_audit():
    item = report()
    item['checked_samples'] = 50002
    assert module.report_errors([item], enabled=True, hard=False)


def test_approximate_solution_is_not_a_positive_success():
    item = report()
    item.update(approximate_solution=True, solution_difference=0.5)
    assert module.report_errors([item], enabled=True, hard=False)
    item['success'] = False
    assert module.report_errors([item], enabled=True, hard=False) == []


def test_missing_solution_uses_explicit_sentinel():
    item = report()
    item.update(success=False, solution_available=False, solution_difference=-1.0)
    assert module.report_errors([item], enabled=True, hard=False) == []
    item['solution_difference'] = 0.0
    assert module.report_errors([item], enabled=True, hard=False)


@pytest.mark.parametrize('value', [None, float('nan'), float('inf'), -1.0, True])
def test_available_solution_difference_must_be_finite_nonnegative(value):
    item = report()
    item['solution_difference'] = value
    assert module.report_errors([item], enabled=True, hard=False)


def task_metrics():
    return dict(conditioning_metrics_valid=True, conditioning_min_sigma_m_per_rad=0.1,
                conditioning_max_condition=3.0, conditioning_min_joint_margin=0.1,
                conditioning_joint_path_length_l2_rad=2.0, conditioning_integrated_cost=3.0,
                conditioning_max_joint_step_rad=0.01, integrated_squared_acceleration_rad2_s3=1.5,
                planned_execution_duration_s=3.0, planner_interface_wall_time_s=[1.0, 1.1, 1.2],
                planner_interface_call_success=[True, True, True])


def test_common_measurement_valid_and_missing():
    assert module.task_metric_errors(task_metrics(), 3) == []
    assert module.task_metric_errors({}, 3)


@pytest.mark.parametrize('field', ['conditioning_min_sigma_m_per_rad', 'conditioning_max_condition',
                                 'conditioning_min_joint_margin', 'conditioning_joint_path_length_l2_rad',
                                 'conditioning_integrated_cost', 'conditioning_max_joint_step_rad',
                                 'integrated_squared_acceleration_rad2_s3', 'planned_execution_duration_s'])
@pytest.mark.parametrize('value', [float('nan'), float('inf'), -1.0, None])
def test_common_measurement_missing_or_nonfinite(field, value):
    item = task_metrics()
    item[field] = value
    assert module.task_metric_errors(item, 3)


@pytest.mark.parametrize('times,statuses', [(None, []), ([], None), ([0.1], [True]),
                                         ([float('inf')] * 3, [True] * 3),
                                         ([0.1] * 3, [False] * 3), ([0.1] * 3, [1] * 3)])
def test_interface_timing_evidence_is_complete(times, statuses):
    item = task_metrics()
    item['planner_interface_wall_time_s'] = times
    item['planner_interface_call_success'] = statuses
    assert module.task_metric_errors(item, 3)


def test_reported_planning_failure_is_not_a_native_crash():
    log = '[ERROR] [mtc_plan_smoke-1]: process has died [pid 123, exit code 1, cmd xyz]'
    assert module.lifecycle_errors(log, {'final_state': 'FAILED'}) == []
    assert module.lifecycle_errors(log, {'final_state': 'SUCCESS'})
    assert module.lifecycle_errors(log, {})


@pytest.mark.parametrize('line', [
    '[ERROR] [mtc_plan_smoke-1]: process has died [pid 123, exit code -11, cmd xyz]',
    '[ERROR] [move_group-1]: process has died [pid 123, exit code 1, cmd xyz]',
    '[ERROR] [mtc_plan_smoke-1]: process has died [pid 123, exit code 11, cmd xyz]',
    'Traceback (most recent call last)', 'Segmentation fault', 'Caught exception',
])
def test_real_lifecycle_fault_is_retained_even_when_task_reports_failure(line):
    assert module.lifecycle_errors(line, {'final_state': 'FAILED'})


@pytest.mark.parametrize('exited,ticks,current', [(True, '123', '123'), (False, '123', '456'),
                                                (False, None, None)])
def test_cleanup_never_signals_a_finished_unknown_or_reused_owner(tmp_path, monkeypatch, exited, ticks, current):
    (tmp_path / 'launch_owner.json').write_text(json.dumps(dict(pid=123, start_ticks=ticks, exited=exited)))
    monkeypatch.setattr(module, 'process_identity', lambda pid: current)
    monkeypatch.setattr(module.os, 'killpg', lambda *args: pytest.fail('must not signal this owner'))
    module.stop_recorded_launch(tmp_path)


def test_cleanup_rejects_a_nonisolated_process_owner(tmp_path, monkeypatch):
    (tmp_path / 'launch_owner.json').write_text(json.dumps(dict(pid=123, start_ticks='123', exited=False)))
    monkeypatch.setattr(module, 'process_identity', lambda pid: '123')
    monkeypatch.setattr(module.os, 'getpgid', lambda pid: 456)
    monkeypatch.setattr(module.os, 'killpg', lambda *args: pytest.fail('must not signal a foreign process group'))
    with pytest.raises(RuntimeError, match='isolated'):
        module.stop_recorded_launch(tmp_path)


@pytest.mark.parametrize('pid', [-1, 0, 1, True])
def test_cleanup_rejects_an_invalid_recorded_pid(tmp_path, pid):
    (tmp_path / 'launch_owner.json').write_text(json.dumps(dict(pid=pid, start_ticks='1', exited=False)))
    with pytest.raises(RuntimeError, match='invalid'):
        module.stop_recorded_launch(tmp_path)


@pytest.mark.parametrize('arguments', [
    ['--timeout-s', 'nan'], ['--planner-range', 'inf'], ['--planner-range', '-1'],
    ['--planning-budget-s', '0'], ['--scene-profile', 'barrier'],
    ['--planner-goal-bias', 'nan'], ['--planner-goal-bias', '-0.5'], ['--planner-goal-bias', '1.1'],
    ['--planner-objective', 'unknown'],
])
def test_invalid_cli_inputs_fail_before_ros_or_output_creation(tmp_path, arguments):
    output = tmp_path / 'trial'
    result = subprocess.run([sys.executable, str(ROOT / 'scripts/run_conditioned_ompl_smoke.py'),
                             '--mode', 'upstream', '--output', str(output), *arguments],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 2
    assert not output.exists()
