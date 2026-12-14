#!/usr/bin/env python3
"""Diagnose an optional second-copy elision with frozen paired native evidence."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import shlex
import statistics
import subprocess

from run_conditioned_ompl_smoke import cache_errors, single_copy_errors
from run_conditioning_profile import callback_rows
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, METRICS, binding_errors, digest, git,
    load_capture, paired_fingerprint, run_trial, trial_command,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_single_copy_v1.json'


def read_build_profile(root=ROOT, *, prefix=None,
                       target_names=('conditioned_ompl_planner', 'mtc_plan_smoke')):
    """Bind generated compiler commands, local objects and installed binaries."""
    if prefix is None:
        from ament_index_python.packages import get_package_prefix
        prefix = Path(get_package_prefix('panda_manipulation_cpp'))
    root, prefix = root.resolve(), Path(prefix).resolve()
    if prefix != (root / 'install/panda_manipulation_cpp').resolve():
        raise ValueError('panda_manipulation_cpp resolves outside the study checkout')
    build = root / 'build/panda_manipulation_cpp'
    cache_path, commands_path = build / 'CMakeCache.txt', build / 'compile_commands.json'
    cache = {}
    for line in cache_path.read_text().splitlines():
        if not line or line.startswith(('#', '//')):
            continue
        key_type, separator, value = line.partition('=')
        key, colon, _ = key_type.partition(':')
        if separator and colon:
            if key in cache:
                raise ValueError(f'duplicate CMake cache key: {key}')
            cache[key] = value
    if cache.get('CMAKE_BUILD_TYPE') != 'Release' or cache.get('CMAKE_EXPORT_COMPILE_COMMANDS') != 'ON':
        raise ValueError('study requires Release and exported compiler commands')
    commands = json.loads(commands_path.read_text())
    targets = {}
    if not target_names or any(name not in (
            'conditioned_ompl_planner', 'mtc_plan_smoke', 'mtc_manipulation_smoke',
            'payload_prediction_server', 'preclose_geometry_audit', 'recovery_admission_audit',
            'native_source_fault_fixture') for name in target_names):
        raise ValueError('unsupported compiler profile targets')
    for target in target_names:
        source = root / f'src/panda_manipulation_cpp/src/{target}.cpp'
        selected = [entry for entry in commands if Path(entry['file']).resolve() == source]
        if len(selected) != 1:
            raise ValueError(f'missing or ambiguous compiler command: {target}')
        entry = selected[0]
        tokens = entry.get('arguments')
        if tokens is None:
            tokens = shlex.split(entry['command'])
        if not isinstance(tokens, list) or not tokens or any(not isinstance(token, str) for token in tokens):
            raise ValueError(f'invalid compiler argument vector: {target}')
        optimization = [token for token in tokens if token.startswith('-O')]
        unsafe = {'-ffast-math', '-funsafe-math-optimizations', '-ffinite-math-only',
                  '-fassociative-math', '-freciprocal-math', '-fno-signed-zeros', '-fno-trapping-math'}
        if optimization != ['-O3'] or tokens.count('-DNDEBUG') != 1 or any(token in unsafe for token in tokens):
            raise ValueError(f'compiler flags do not match the frozen Release profile: {target}')
        if any(token.startswith(('@', '-Wp,', '-Wl,')) or token.startswith('-DNDEBUG=') or
               token == '-UNDEBUG' for token in tokens):
            raise ValueError(f'opaque or conflicting compiler flags: {target}')
        if tokens.count('-o') != 1 or '-c' not in tokens:
            raise ValueError(f'missing compiler object output: {target}')
        directory = Path(entry['directory']).resolve()
        obj = (directory / tokens[tokens.index('-o') + 1]).resolve()
        if directory != build.resolve() or not obj.is_relative_to(build.resolve()):
            raise ValueError(f'compiler output outside the study build: {target}')
        binary = prefix / ('lib/libconditioned_ompl_planner.so' if target == 'conditioned_ompl_planner'
                           else f'lib/panda_manipulation_cpp/{target}')
        targets[target] = dict(
            source=source.relative_to(root).as_posix(),
            arguments=[token.replace(root.as_posix(), 'ROOT') for token in tokens],
            object_sha256=digest(obj), installed_sha256=digest(binary))
    return dict(schema_version=1, build_type='Release', cache_sha256=digest(cache_path),
                compile_commands_sha256=digest(commands_path), targets=targets)


def build_profile_errors(observed, snapshot, manifest):
    errors = []
    if observed != snapshot:
        errors.append('compiler profile/object/installed binary changed')
    for name, target in snapshot['targets'].items():
        if manifest.get('installed_sha256', {}).get(name) != target['installed_sha256']:
            errors.append(f'capture did not use the bound Release binary: {name}')
    return errors


def matrix(protocol):
    trials = []
    for task_index, task in enumerate(protocol['tasks']):
        for seed_index, seed in enumerate(protocol['seeds']):
            modes = protocol['single_copy_modes']
            if (task_index + seed_index) % 2:
                modes = list(reversed(modes))
            trials.extend(dict(task=task, seed=seed, planner=protocol['planner'], mode='objective', single_copy=mode)
                          for mode in modes)
    return trials


def measured_callbacks(reports, enabled):
    rows = callback_rows(reports, mode='objective')
    for report, row in zip(reports, rows):
        errors = cache_errors(report, 0) + single_copy_errors(report, enabled)
        if errors:
            raise ValueError(str(errors))
        for name in ('single_copy_computations', 'single_copy_parity_checks', 'single_copy_parity_failures'):
            row[name] = report[name]
    return rows


def summarize(rows, protocol):
    expected = {(trial['task']['id'], trial['seed'], trial['single_copy']) for trial in matrix(protocol)}
    observed = {(r['task_id'], r['seed'], r['single_copy']) for r in rows}
    complete = len(rows) == len(expected) and observed == expected
    faults = sum(bool(r['evidence_errors']) for r in rows)
    groups = []
    for enabled in (False, True):
        selected = [r for r in rows if r['single_copy'] is enabled]
        calls = [c for r in selected for c in r['callbacks']]
        groups.append(dict(single_copy=enabled, attempts=len(selected), plans_passed=sum(r['plan_passed'] for r in selected),
                           quality_clearance_passes=sum(r['quality_clearance_passed'] is True for r in selected),
                           barrier_attempts=sum(r['task_id'].endswith('barrier') for r in selected),
                           pipeline_reports=len(calls), metric_invocations=sum(c['metric_evaluations'] for c in calls),
                           metric_elapsed_s=sum(c['metric_elapsed_s'] for c in calls),
                           solve_wall_s=sum(c['solve_wall_s'] for c in calls),
                           parity_checks=sum(c['single_copy_parity_checks'] for c in calls),
                           parity_failures=sum(c['single_copy_parity_failures'] for c in calls)))
    lookup = {(r['task_id'], r['seed'], r['single_copy']): r for r in rows}
    pairs = []
    for task in protocol['tasks']:
        for seed in protocol['seeds']:
            original, single = (lookup.get((task['id'], seed, mode)) for mode in (False, True))
            if original is None or single is None:
                continue
            for a, b in zip(original['callbacks'], single['callbacks']):
                if a['call'] != b['call']:
                    faults += 1
                    continue
                if a['metric_mean_us'] is not None and a['metric_mean_us'] > 0 and b['metric_mean_us'] is not None:
                    pairs.append(dict(task_id=task['id'], seed=seed, call=a['call'],
                                      double_copy_mean_us=a['metric_mean_us'], single_copy_mean_us=b['metric_mean_us'],
                                      relative_reduction=1 - b['metric_mean_us'] / a['metric_mean_us']))
    median = statistics.median(p['relative_reduction'] for p in pairs) if pairs else None
    denominator = len(expected) // 2
    loss = (groups[0]['plans_passed'] - groups[1]['plans_passed']) / denominator
    target = protocol['descriptive_diagnostic_target']
    valid = complete and faults == 0
    met = (valid and len(pairs) >= target['minimum_matched_pipeline_calls'] and median is not None and
           median >= target['minimum_median_metric_duration_reduction'] and loss <= target['maximum_plan_success_loss'])
    return dict(schema_version=1, complete=complete, dataset_valid=valid, completed_trials=len(rows),
                evidence_faults=faults, groups=groups, matched_call_durations=pairs,
                median_metric_duration_reduction=median, plan_success_loss=loss,
                descriptive_diagnostic_target_met=met, physical_execution_verified=False,
                stable_acceptance_completed=False, general_performance_improvement_demonstrated=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or not output.is_relative_to(ROOT / 'artifacts/runs') or git('status', '--porcelain'):
        parser.error('commit source and use a new output inside artifacts/runs')
    protocol = json.loads(PROTOCOL.read_text())
    trials = matrix(protocol)
    if (len(trials) != 12 or protocol['seeds'] != [42, 71, 103] or
            protocol['single_copy_modes'] != [False, True] or protocol['metric_cache_capacity'] != 0):
        parser.error('V1 requires twelve frozen cells with no metric cache')
    sources = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_ablation.py',
        'scripts/run_conditioning_profile.py', PROTOCOL.relative_to(ROOT).as_posix(),
    })
    commit = git('rev-parse', 'HEAD')
    checksums = {name: digest(ROOT / name) for name in sources}
    for name, expected in checksums.items():
        blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'source differs from Git: {name}')
    snapshot = dict(source_commit=commit, source_sha256=checksums, protocol_sha256=digest(PROTOCOL),
                    protocol=protocol, matrix=trials, development_subset=False,
                    build_profile=read_build_profile())
    output.mkdir(parents=True)
    (output / 'study_manifest.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    rows, runtime, fingerprints = [], None, {}
    for index, trial in enumerate(trials, 1):
        directory = output / f'trial_{index:03d}'
        command = trial_command(trial, directory, protocol) + ['--metric-cache-capacity', '0']
        if trial['single_copy']:
            command.append('--single-copy-evaluation')
        before = read_build_profile()
        if before != snapshot['build_profile']:
            raise ValueError('build profile changed before trial; do not mix builds')
        print(f'[{index}/12] {trial["task"]["id"]}, seed={trial["seed"]}, single_copy={trial["single_copy"]}', flush=True)
        code, timed_out = run_trial(command, output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        after = read_build_profile()
        errors += build_profile_errors(after, snapshot['build_profile'], manifest)
        settings = [f'conditioning_single_copy:={str(trial["single_copy"]).lower()}', 'conditioning_cache_capacity:=0']
        if any(manifest.get('command', []).count(setting) != 1 for setting in settings):
            errors.append('effective copy/cache settings differ')
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and runtime != inputs:
            errors.append('installed/model/dependencies changed')
        runtime = inputs
        key = (trial['task']['id'], trial['seed'])
        if key in fingerprints and fingerprints[key] != fingerprint:
            errors.append('paired scene/start/goals changed')
        fingerprints[key] = fingerprint
        if code not in (0, 1) or timed_out or not result:
            errors.append(f'worker fault: exit={code}, timeout={timed_out}')
        if any('native lifecycle error' in error for error in result.get('errors', [])):
            errors.append('native lifecycle fault')
        reports, callbacks = result.get('reports', []), []
        try:
            if not reports:
                raise ValueError('missing single-copy reports')
            callbacks = measured_callbacks(reports, trial['single_copy'])
        except (KeyError, ValueError, TypeError) as error:
            errors.append(str(error))
        task = result.get('task_result', {})
        if len(reports) != len(task.get('planner_interface_wall_time_s', [])):
            errors.append('reports do not cover pipeline calls')
        good = result.get('passed') is True and not errors
        clearance = task.get('minimum_clearance_m')
        finite = type(clearance) in (int, float) and math.isfinite(clearance)
        quality = (good and finite and clearance >= protocol['minimum_quality_clearance_m']) if trial['task']['scene_profile'] == 'barrier' else None
        rows.append(dict(trial=index, task_id=trial['task']['id'], seed=trial['seed'], single_copy=trial['single_copy'],
                         capture_directory=directory.name, plan_passed=good, quality_clearance_passed=quality,
                         worker_exit=code, worker_timeout=timed_out,
                         build_profile_before=before, build_profile_after=after,
                         evidence_errors=errors, contract_errors=result.get('errors', []), callbacks=callbacks,
                         reason=task.get('reason', 'missing task result'),
                         trajectory_metrics={key: task.get(key) if good else None for key in METRICS}))
        (output / 'measurements.json').write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
        measured = summarize(rows, protocol)
        (output / 'summary.json').write_text(json.dumps(measured, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/12] {"PASS" if good else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
    print(json.dumps({key: value for key, value in measured.items() if key != 'matched_call_durations'}, allow_nan=False))
    return 0 if measured['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
