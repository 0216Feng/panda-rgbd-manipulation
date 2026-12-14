"""Single-copy diagnostics require mode readback and complete parity counters."""

import importlib.util
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('single_copy_report', ROOT / 'scripts/run_conditioned_ompl_smoke.py')
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


def report(enabled=True):
    return dict(state_evaluation_schema_version=1, single_copy_evaluation=enabled,
                single_copy_computations=1025 if enabled else 0,
                single_copy_parity_checks=4 if enabled else 0, single_copy_parity_failures=0,
                metric_computations=1025, metric_cache_capacity=0)


@pytest.mark.parametrize('enabled', [True, False])
def test_both_modes_require_readback_and_correct_sample_counts(enabled):
    assert capture.single_copy_errors(report(enabled), enabled) == []


@pytest.mark.parametrize('field,value', [
    ('state_evaluation_schema_version', True), ('state_evaluation_schema_version', 0),
    ('single_copy_evaluation', 1), ('single_copy_evaluation', False),
    ('single_copy_computations', 1024), ('single_copy_computations', -1),
    ('single_copy_parity_checks', 3), ('single_copy_parity_failures', 1),
    ('metric_cache_capacity', 8192),
])
def test_missing_or_invalid_parity_evidence_cannot_pass(field, value):
    item = report()
    item[field] = value
    assert capture.single_copy_errors(item, True)


def test_disabled_mode_cannot_claim_sampling_or_copy_elision():
    item = report(False)
    item['single_copy_computations'] = 1
    assert capture.single_copy_errors(item, False)


def test_historical_report_does_not_acquire_new_parity_evidence():
    assert capture.single_copy_errors({}, False)


study_spec = importlib.util.spec_from_file_location('single_copy_study', ROOT / 'scripts/run_conditioning_single_copy.py')
study = importlib.util.module_from_spec(study_spec)
study_spec.loader.exec_module(study)


def protocol():
    return json.loads(study.PROTOCOL.read_text())


def samples():
    return [dict(task_id=trial['task']['id'], seed=trial['seed'], single_copy=trial['single_copy'],
                 plan_passed=trial['task']['scene_profile'] == 'none', quality_clearance_passed=None,
                 evidence_errors=[], callbacks=[dict(call=call, metric_mean_us=18 if trial['single_copy'] else 20,
                    metric_evaluations=1000, metric_elapsed_s=.018 if trial['single_copy'] else .02,
                    solve_wall_s=3.0, single_copy_parity_checks=3 if trial['single_copy'] else 0,
                    single_copy_parity_failures=0)
                    for call in range(1, 4 if trial['task']['scene_profile'] == 'none' else 3)])
            for trial in study.matrix(protocol())]


def test_balanced_twelve_cells_keep_failed_barrier_and_original_budgets():
    trials = study.matrix(protocol())
    assert len(trials) == 12
    assert len({(t['task']['id'], t['seed'], t['single_copy']) for t in trials}) == 12
    assert sum(trials[i]['single_copy'] for i in range(0, 12, 2)) == 3
    assert {t['task']['scene_profile'] for t in trials} == {'none', 'barrier'}
    assert protocol()['planning_budget_s'] == 3 and protocol()['metric_cache_capacity'] == 0


def test_failed_stage_coverage_is_not_imputed_and_timing_is_not_physical_acceptance():
    measured = study.summarize(samples(), protocol())
    assert measured['dataset_valid'] and measured['descriptive_diagnostic_target_met']
    assert len(measured['matched_call_durations']) == 15
    assert measured['median_metric_duration_reduction'] == pytest.approx(.1)
    assert [g['attempts'] for g in measured['groups']] == [6, 6]
    assert [g['plans_passed'] for g in measured['groups']] == [3, 3]
    assert not measured['physical_execution_verified'] and not measured['stable_acceptance_completed']
    assert not measured['general_performance_improvement_demonstrated']


@pytest.mark.parametrize('change', ['partial', 'duplicate', 'fault', 'slow', 'success_loss', 'call_identity'])
def test_incomplete_unhelpful_or_invalid_diagnosis_cannot_pass(change):
    rows = samples()
    if change == 'partial':
        rows.pop()
    elif change == 'duplicate':
        rows[-1] = rows[0]
    elif change == 'fault':
        rows[0]['evidence_errors'] = ['missing readback']
    elif change == 'slow':
        for row in rows:
            if row['single_copy']:
                for call in row['callbacks']:
                    call['metric_mean_us'] = 21
    elif change == 'success_loss':
        for row in rows:
            if row['single_copy']:
                row['plan_passed'] = False
    else:
        rows[1]['callbacks'][0]['call'] = 9
    assert not study.summarize(rows, protocol())['descriptive_diagnostic_target_met']


def test_cache_experiment_is_not_retrospectively_retargeted():
    old = json.loads((ROOT / 'docs/protocols/conditioning_cache_ablation_v1.json').read_text())
    assert old['descriptive_diagnostic_target']['minimum_median_per_call_metric_duration_reduction'] == .25
    assert protocol()['descriptive_diagnostic_target']['minimum_matched_pipeline_calls'] == 15


@pytest.fixture
def release_build(tmp_path):
    root = tmp_path / 'checkout with spaces'
    build = root / 'build/panda_manipulation_cpp'
    prefix = root / 'install/panda_manipulation_cpp'
    build.mkdir(parents=True)
    (build / 'CMakeCache.txt').write_text(
        '# CMake cache\nCMAKE_BUILD_TYPE:STRING=Release\nCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON\n')
    commands = []
    for target in ('conditioned_ompl_planner', 'mtc_plan_smoke'):
        source = root / f'src/panda_manipulation_cpp/src/{target}.cpp'
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_text('// synthetic source\n')
        obj = build / f'CMakeFiles/{target}.dir/src/{target}.cpp.o'
        obj.parent.mkdir(parents=True)
        obj.write_bytes(b'synthetic object')
        binary = prefix / ('lib/libconditioned_ompl_planner.so' if target == 'conditioned_ompl_planner'
                           else 'lib/panda_manipulation_cpp/mtc_plan_smoke')
        binary.parent.mkdir(parents=True, exist_ok=True)
        binary.write_bytes(b'synthetic binary')
        commands.append(dict(file=str(source), directory=str(build), arguments=[
            '/usr/bin/c++', '-std=c++17', '-O3', '-DNDEBUG', '-o', str(obj), '-c', str(source)]))
    (build / 'compile_commands.json').write_text(json.dumps(commands))
    return root, prefix, build


def test_release_profile_binds_both_targets_without_exposing_checkout_paths(release_build):
    root, prefix, _ = release_build
    profile = study.read_build_profile(root, prefix=prefix)
    assert profile['build_type'] == 'Release'
    assert set(profile['targets']) == {'conditioned_ompl_planner', 'mtc_plan_smoke'}
    assert str(root) not in json.dumps(profile)
    assert all(len(t['object_sha256']) == 64 and len(t['installed_sha256']) == 64
               for t in profile['targets'].values())
    manifest = dict(installed_sha256={name: t['installed_sha256'] for name, t in profile['targets'].items()})
    assert study.build_profile_errors(profile, profile, manifest) == []
    assert study.build_profile_errors(profile, profile, {})


@pytest.mark.parametrize('target', ['mtc_manipulation_smoke', 'payload_prediction_server', 'native_source_fault_fixture'])
def test_execution_profile_can_bind_the_manipulation_binary_without_changing_legacy_inventory(release_build, target):
    root, prefix, build = release_build
    path = build / 'compile_commands.json'
    commands = json.loads(path.read_text())
    command = commands[-1].copy()
    command['file'] = command['file'].replace('mtc_plan_smoke.cpp', target + '.cpp')
    command['arguments'] = [value.replace('mtc_plan_smoke', target) for value in command['arguments']]
    obj = Path(command['arguments'][command['arguments'].index('-o') + 1])
    obj.parent.mkdir(parents=True)
    obj.write_bytes(b'manipulation object')
    executable = prefix / ('lib/panda_manipulation_cpp/' + target)
    executable.write_bytes(b'manipulation binary')
    path.write_text(json.dumps(commands + [command]))
    profile = study.read_build_profile(root, prefix=prefix, target_names=(target,))
    assert set(profile['targets']) == {target}
    assert profile['targets'][target]['installed_sha256'] == study.digest(executable)
    assert set(study.read_build_profile(root, prefix=prefix)['targets']) == {'conditioned_ompl_planner', 'mtc_plan_smoke'}
    with pytest.raises(ValueError, match='unsupported'):
        study.read_build_profile(root, prefix=prefix, target_names=('unknown',))


@pytest.mark.parametrize('change', [
    'empty_build_type', 'no_export', 'O0_override', 'fast_math', 'no_ndebug',
    'response_file', 'duplicate_command', 'object_outside', 'other_prefix', 'missing_binary',
])
def test_missing_ambiguous_unoptimized_or_unsafe_build_evidence_rejected(release_build, change):
    root, prefix, build = release_build
    command_path = build / 'compile_commands.json'
    commands = json.loads(command_path.read_text())
    if change == 'empty_build_type':
        (build / 'CMakeCache.txt').write_text('CMAKE_BUILD_TYPE:STRING=\nCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=ON\n')
    elif change == 'no_export':
        (build / 'CMakeCache.txt').write_text('CMAKE_BUILD_TYPE:STRING=Release\nCMAKE_EXPORT_COMPILE_COMMANDS:BOOL=OFF\n')
    elif change == 'O0_override':
        commands[0]['arguments'].append('-O0')
    elif change == 'fast_math':
        commands[0]['arguments'].append('-ffast-math')
    elif change == 'no_ndebug':
        commands[0]['arguments'].remove('-DNDEBUG')
    elif change == 'response_file':
        commands[0]['arguments'].append('@unknown.flags')
    elif change == 'duplicate_command':
        commands.append(commands[0])
    elif change == 'object_outside':
        args = commands[0]['arguments']
        args[args.index('-o') + 1] = str(root.parent / 'outside.o')
    elif change == 'other_prefix':
        prefix = root.parent / 'other/install/panda_manipulation_cpp'
    else:
        (prefix / 'lib/libconditioned_ompl_planner.so').unlink()
    command_path.write_text(json.dumps(commands))
    with pytest.raises((ValueError, FileNotFoundError)):
        study.read_build_profile(root, prefix=prefix)


def test_object_or_binary_mutation_invalidates_the_bound_release_profile(release_build):
    root, prefix, build = release_build
    frozen = study.read_build_profile(root, prefix=prefix)
    manifest = dict(installed_sha256={name: t['installed_sha256'] for name, t in frozen['targets'].items()})
    (build / 'CMakeFiles/conditioned_ompl_planner.dir/src/conditioned_ompl_planner.cpp.o').write_bytes(b'changed')
    assert study.build_profile_errors(study.read_build_profile(root, prefix=prefix), frozen, manifest)
    manifest['installed_sha256']['conditioned_ompl_planner'] = 'changed'
    assert study.build_profile_errors(frozen, frozen, manifest)


def test_shell_compiler_command_handles_checkout_spaces(release_build):
    import shlex
    root, prefix, build = release_build
    path = build / 'compile_commands.json'
    commands = json.loads(path.read_text())
    for entry in commands:
        entry['command'] = shlex.join(entry.pop('arguments'))
    path.write_text(json.dumps(commands))
    assert study.read_build_profile(root, prefix=prefix)['build_type'] == 'Release'


def test_release_profile_is_frozen_before_native_capture():
    assert protocol()['build_profile'] == dict(
        cmake_build_type='Release', export_compile_commands=True, optimization_flag='-O3',
        ndebug_flag='-DNDEBUG', fast_math_allowed=False, cross_historical_build_timing_comparison=False)
