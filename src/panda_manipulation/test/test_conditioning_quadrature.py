"""Adaptive cost metadata is bounded, read back, and separate from safety proof."""

import importlib.util
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('integration_report', ROOT / 'scripts/run_conditioned_ompl_smoke.py')
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


def report(enabled=True):
    return dict(integration_schema_version=1, adaptive_cost_integration=enabled,
                quadrature_boost_version=108300,
                integration_edges=10 if enabled else 0, integration_samples=170 if enabled else 0,
                integration_rejections=0, integration_max_accepted_relative_error=1e-5 if enabled else 0,
                search_cost_evaluations=180 if enabled else 100,
                objective_enabled=True, metric_cache_capacity=0, single_copy_evaluation=False, success=True)


@pytest.mark.parametrize('enabled', [False, True])
def test_mode_and_bounded_counts_are_required(enabled):
    assert capture.integration_errors(report(enabled), enabled) == []


@pytest.mark.parametrize('key,value', [
    ('integration_schema_version', True), ('integration_schema_version', 0),
    ('quadrature_boost_version', True), ('quadrature_boost_version', 0),
    ('adaptive_cost_integration', 1), ('adaptive_cost_integration', False),
    ('integration_edges', -1), ('integration_edges', True),
    ('integration_samples', 2271), ('integration_samples', 19),
    ('integration_rejections', 11), ('integration_rejections', -1),
    ('integration_max_accepted_relative_error', float('inf')),
    ('integration_max_accepted_relative_error', float('nan')),
    ('integration_max_accepted_relative_error', .002),
    ('integration_max_accepted_relative_error', -1),
    ('search_cost_evaluations', 169), ('objective_enabled', False),
    ('metric_cache_capacity', 8192), ('single_copy_evaluation', True),
])
def test_missing_or_inconsistent_current_integration_evidence_is_rejected(key, value):
    item = report()
    item[key] = value
    assert capture.integration_errors(item, True)


def test_disabled_mode_cannot_claim_any_integration_activity():
    item = report(False)
    item.update(integration_edges=1, integration_samples=2)
    assert capture.integration_errors(item, False)


def test_success_cannot_claim_every_edge_was_rejected():
    item = report()
    item.update(integration_edges=1, integration_samples=1, integration_rejections=1)
    assert capture.integration_errors(item, True)
    item['success'] = False
    assert capture.integration_errors(item, True) == []


def test_historical_reports_do_not_acquire_new_integration_proof():
    assert capture.integration_errors({}, False)


@pytest.mark.parametrize('args', [
    ['--mode', 'upstream'], ['--mode', 'control'], ['--mode', 'reject'],
    ['--mode', 'objective', '--single-copy-evaluation'],
    ['--mode', 'objective', '--metric-cache-capacity', '8192'],
])
def test_cli_rejects_mixed_modes_before_importing_ros_or_creating_output(monkeypatch, tmp_path, args):
    output = tmp_path / 'not-created'
    monkeypatch.setattr(sys, 'argv', ['capture', '--output', str(output), '--adaptive-cost-integration', *args])
    with pytest.raises(SystemExit) as error:
        capture.main()
    assert error.value.code == 2 and not output.exists()


def test_cpp_launch_and_capture_keep_default_off_and_original_collision_audits():
    launch = (ROOT / 'src/panda_manipulation/launch/mtc_plan_smoke.launch.py').read_text()
    planner = (ROOT / 'src/panda_manipulation_cpp/src/conditioned_ompl_planner.cpp').read_text()
    assert "DeclareLaunchArgument('conditioning_adaptive_cost', default_value='false'" in launch
    from panda_manipulation.shared_arm_timing import strict_ompl_response_parameters,TIME_ADAPTER,VALIDATE_ADAPTER
    assert 'strict_ompl_response_parameters(moveit_config.to_dict())' in launch
    configured=strict_ompl_response_parameters(dict(ompl=dict(response_adapters=[TIME_ADAPTER,VALIDATE_ADAPTER],
        panda_arm=dict(longest_valid_segment_fraction=.001))))
    assert configured['ompl']['panda_arm']['longest_valid_segment_fraction']==.0001
    assert 'StateCostIntegralObjective::motionCost(from, to)' in planner
    assert 'std::ceil(step / 0.02)' in planner and 'planning_scene_->isStateValid' in planner
    assert 'adaptive_cost_ && (!objective_enabled_ || single_copy_ || cache_capacity_ != 0)' in planner
    assert any(name.endswith('conditioning_quadrature.hpp') for name in capture.SOURCES)
