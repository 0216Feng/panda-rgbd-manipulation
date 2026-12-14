"""Fixed-grid agreement is explicitly bounded and distinct from safety certificates."""

import importlib.util
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('reference_report', ROOT / 'scripts/run_conditioned_ompl_smoke.py')
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


def report(enabled=True):
    item = dict(reference_schema_version=1, reference_audit_enabled=enabled,
                reference_audit_performed=enabled, reference_audit_passed=enabled,
                reference_checked_edges=2, reference_density_samples=202,
                reference_adaptive_samples=34, reference_failed_edges=0,
                reference_coarse_max_step_rad=.001, reference_fine_max_step_rad=.0005,
                reference_coarse_cost=1.500001, reference_fine_cost=1.5, reference_adaptive_cost=1.5,
                reference_ompl_path_length=.75, reference_max_coarse_fine_relative_error=1e-6,
                reference_max_adaptive_fine_relative_error=1e-6, reference_audit_elapsed_s=.003,
                reference_reason='', success=True, objective_enabled=True,
                metric_cache_capacity=0, single_copy_evaluation=False, joint_path_length=.5)
    if not enabled:
        for key in tuple(item):
            if key.startswith('reference_') and key not in {
                'reference_schema_version', 'reference_audit_enabled', 'reference_audit_performed',
                'reference_audit_passed', 'reference_reason',
            }:
                item[key] = 0
    return item


@pytest.mark.parametrize('enabled', [False, True])
def test_mode_readback_and_reference_work_are_validated(enabled):
    assert capture.reference_errors(report(enabled), enabled) == []


@pytest.mark.parametrize('key,value', [
    ('reference_schema_version', True), ('reference_schema_version', 0),
    ('reference_audit_enabled', False), ('reference_audit_performed', False),
    ('reference_audit_passed', False), ('reference_checked_edges', True),
    ('reference_checked_edges', -1), ('reference_checked_edges', 0),
    ('reference_failed_edges', 3), ('reference_density_samples', 6003),
    ('reference_density_samples', 5), ('reference_adaptive_samples', 455),
    ('reference_adaptive_samples', 33), ('reference_coarse_max_step_rad', .01),
    ('reference_fine_max_step_rad', .001), ('reference_fine_cost', float('inf')),
    ('reference_coarse_cost', float('nan')), ('reference_adaptive_cost', .7),
    ('reference_ompl_path_length', 0), ('reference_max_coarse_fine_relative_error', .0002),
    ('reference_max_adaptive_fine_relative_error', .002), ('reference_audit_elapsed_s', -1),
    ('reference_reason', 'missing edge'), ('success', False), ('objective_enabled', False),
    ('metric_cache_capacity', 8192), ('single_copy_evaluation', True),
])
def test_inconsistent_or_nonfinite_reference_claims_are_rejected(key, value):
    item = report()
    item[key] = value
    assert capture.reference_errors(item, True)


def test_whole_context_budget_is_enforced_even_when_per_edge_counts_fit():
    item = report()
    item.update(reference_checked_edges=100, reference_density_samples=49990, reference_adaptive_samples=1700)
    assert capture.reference_errors(item, True)


def test_failed_search_has_no_invented_reference_measurements():
    item = report(False)
    item.update(reference_audit_enabled=True, reference_coarse_max_step_rad=.001,
                reference_fine_max_step_rad=.0005, success=False)
    assert capture.reference_errors(item, True) == []
    item['reference_fine_cost'] = 1
    assert capture.reference_errors(item, True)


def test_observed_reference_rejection_is_retained_as_negative_evidence():
    item = report()
    item.update(reference_audit_passed=False, reference_failed_edges=1, success=False,
                reference_max_adaptive_fine_relative_error=.03,
                reference_reason='adaptive/fine-grid disagreement exceeds tolerance')
    assert capture.reference_errors(item, True) == []


def test_disabled_and_historical_reports_cannot_claim_new_reference_evidence():
    assert capture.reference_errors({}, False)
    item = report(False)
    item['reference_audit_elapsed_s'] = .001
    assert capture.reference_errors(item, False)


@pytest.mark.parametrize('args', [
    ['--mode', 'upstream'], ['--mode', 'control'], ['--mode', 'reject'],
    ['--mode', 'objective', '--single-copy-evaluation'],
    ['--mode', 'objective', '--metric-cache-capacity', '1'],
])
def test_reference_cli_rejects_mixed_modes_before_ros_or_output(monkeypatch, tmp_path, args):
    output = tmp_path / 'not-created'
    monkeypatch.setattr(sys, 'argv', ['capture', '--output', str(output), '--reference-audit', *args])
    with pytest.raises(SystemExit) as error:
        capture.main()
    assert error.value.code == 2 and not output.exists()


def test_reference_is_opt_in_and_uses_actual_ompl_distance_and_interpolation():
    planner = (ROOT / 'src/panda_manipulation_cpp/src/conditioned_ompl_planner.cpp').read_text()
    launch = (ROOT / 'src/panda_manipulation/launch/mtc_plan_smoke.launch.py').read_text()
    assert 'getSpaceInformation()->distance(from.get(), to.get())' in planner
    assert 'space->interpolate(from.get(), to.get(), fraction, sample.get())' in planner
    assert 'report.reference_audit_passed = evaluator_->reference_audit && valid' in planner
    assert 'reference audit requires bounded revolute variables' in planner
    assert "DeclareLaunchArgument('conditioning_reference_audit', default_value='false'" in launch
    assert 'std::ceil(step / 0.02)' in planner
    assert any(name.endswith('conditioning_reference.hpp') for name in capture.SOURCES)
