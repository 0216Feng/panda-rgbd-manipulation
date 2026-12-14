#!/usr/bin/env python3
"""Capture a frozen six-attempt callback profile without changing the V1 cohort."""

import argparse
import hashlib
import json
from pathlib import Path
import statistics

from run_conditioned_ompl_smoke import profiling_errors
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, binding_errors, digest, git, load_capture,
    paired_fingerprint, run_trial, trial_command,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_callback_profile_v1.json'


def matrix(protocol):
    rows = []
    for index, seed in enumerate(protocol['seeds']):
        modes = protocol['modes'] if index % 2 == 0 else list(reversed(protocol['modes']))
        rows.extend(dict(task=protocol['task'], planner=protocol['planner'], mode=mode, seed=seed)
                    for mode in modes)
    return rows


def callback_rows(reports, *, mode=None):
    rows = []
    for index, report in enumerate(reports, 1):
        if mode is not None and (mode not in ('control', 'objective') or
                report.get('objective_enabled') is not (mode == 'objective') or
                report.get('hard_constraints') is not False):
            raise ValueError('typed callback mode differs from requested profile mode')
        errors = profiling_errors(report)
        if errors:
            raise ValueError(f'callback report {index}: {errors}')
        count = report['search_metric_evaluations']
        rows.append(dict(call=index, exact_plan=report['success'],
                         solution_available=report['solution_available'],
                         approximate_solution=report['approximate_solution'],
                         solution_difference=report['solution_difference'],
                         metric_evaluations=count,
                         objective_evaluations=report['search_cost_evaluations'],
                         validity_evaluations=report['conditioning_validity_calls'],
                         metric_elapsed_s=report['search_metric_elapsed_ns'] / 1e9,
                         objective_elapsed_s=report['objective_elapsed_ns'] / 1e9,
                         validity_elapsed_s=report['conditioning_validity_elapsed_ns'] / 1e9,
                         metric_mean_us=report['search_metric_elapsed_ns'] / count / 1000 if count else None,
                         solve_wall_s=report['solve_wall_time_s'], audit_wall_s=report['audit_wall_time_s']))
    return rows


def summary(rows):
    groups = []
    for mode in ('control', 'objective'):
        selected = [r for r in rows if r['mode'] == mode]
        calls = [call for row in selected for call in row['callbacks']]
        finite_means = [c['metric_mean_us'] for c in calls if c['metric_mean_us'] is not None]
        groups.append(dict(mode=mode, attempts=len(selected), plans_passed=sum(r['plan_passed'] for r in selected),
                           reported_pipeline_calls=len(calls),
                           metric_evaluations=sum(c['metric_evaluations'] for c in calls),
                           objective_evaluations=sum(c['objective_evaluations'] for c in calls),
                           validity_evaluations=sum(c['validity_evaluations'] for c in calls),
                           metric_elapsed_s=sum(c['metric_elapsed_s'] for c in calls),
                           objective_elapsed_s=sum(c['objective_elapsed_s'] for c in calls),
                           validity_elapsed_s=sum(c['validity_elapsed_s'] for c in calls),
                           solve_wall_s=sum(c['solve_wall_s'] for c in calls),
                           audit_wall_s=sum(c['audit_wall_s'] for c in calls),
                           median_call_metric_mean_us=statistics.median(finite_means) if finite_means else None))
    unique = {(r['seed'], r['mode']) for r in rows}
    expected = {(seed, mode) for seed in (42, 71, 103) for mode in ('control', 'objective')}
    complete = len(rows) == 6 and unique == expected
    faults = sum(bool(r['evidence_errors']) for r in rows)
    return dict(schema_version=1, complete=complete, dataset_valid=complete and faults == 0,
                completed_trials=len(rows), evidence_faults=faults, groups=groups,
                physical_execution_verified=False, stable_acceptance_completed=False,
                general_performance_improvement_demonstrated=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or not output.is_relative_to(ROOT / 'artifacts/runs'):
        parser.error('use a new output directory inside artifacts/runs')
    if git('status', '--porcelain'):
        parser.error('freeze and commit source before the profile cohort')
    protocol = json.loads(PROTOCOL.read_text())
    trials = matrix(protocol)
    if len(trials) != 6 or {t['seed'] for t in trials} != {42, 71, 103}:
        parser.error('V1 requires the declared six cells')
    paths = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_profile.py', 'scripts/run_conditioning_ablation.py',
        PROTOCOL.relative_to(ROOT).as_posix(),
    })
    commit = git('rev-parse', 'HEAD')
    checksums = {name: digest(ROOT / name) for name in paths}
    import subprocess
    for name, expected in checksums.items():
        blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'file differs from committed source: {name}')
    snapshot = dict(source_commit=commit, source_sha256=checksums, protocol=protocol,
                    protocol_sha256=digest(PROTOCOL), development_subset=False, matrix=trials)
    output.mkdir(parents=True)
    (output / 'study_manifest.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    rows, inputs, fingerprints = [], None, {}
    for index, trial in enumerate(trials, 1):
        directory = output / f'trial_{index:03d}'
        print(f'[{index}/6] {trial["mode"]}, seed={trial["seed"]}', flush=True)
        code, timed_out = run_trial(trial_command(trial, directory, protocol),
                                   output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        fingerprint = paired_fingerprint(manifest, result)
        runtime = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if inputs is not None and inputs != runtime:
            errors.append('installed/dependency/model changed')
        inputs = runtime
        key = trial['seed']
        if key in fingerprints and fingerprints[key] != fingerprint:
            errors.append('paired fixture changed')
        fingerprints[key] = fingerprint
        if code not in (0, 1) or timed_out or not result:
            errors.append(f'worker fault: exit={code}, timeout={timed_out}')
        if any('native lifecycle error' in error for error in result.get('errors', [])):
            errors.append('native lifecycle fault')
        reports = result.get('reports', [])
        callbacks = []
        if not reports:
            errors.append('missing callback profiles')
        else:
            try:
                callbacks = callback_rows(reports, mode=trial['mode'])
            except (KeyError, ValueError, TypeError) as error:
                errors.append(str(error))
        if len(reports) != len(result.get('task_result', {}).get('planner_interface_wall_time_s', [])):
            errors.append('callback reports do not cover all pipeline calls')
        row = dict(trial=index, mode=trial['mode'], seed=trial['seed'], capture_directory=directory.name,
                   plan_passed=result.get('passed') is True and not errors,
                   reason=result.get('task_result', {}).get('reason', 'missing task result'),
                   evidence_errors=errors, contract_errors=result.get('errors', []), callbacks=callbacks)
        rows.append(row)
        (output / 'profiles.json').write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
        state = summary(rows)
        (output / 'summary.json').write_text(json.dumps(state, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/6] {"PASS" if row["plan_passed"] else "FAIL"}: {row["reason"].strip()}', flush=True)
    print(json.dumps(state, allow_nan=False))
    return 0 if state['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
