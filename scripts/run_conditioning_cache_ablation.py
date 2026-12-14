#!/usr/bin/env python3
"""Compare cached/uncached objective evaluation with frozen paired inputs."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess

from run_conditioned_ompl_smoke import cache_errors
from run_conditioning_profile import callback_rows
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, METRICS, binding_errors, digest, git,
    load_capture, paired_fingerprint, run_trial, trial_command,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_cache_ablation_v1.json'


def matrix(protocol):
    rows = []
    for task_index, task in enumerate(protocol['tasks']):
        for seed_index, seed in enumerate(protocol['seeds']):
            capacities = protocol['capacities']
            if (task_index + seed_index) % 2:
                capacities = list(reversed(capacities))
            rows.extend(dict(task=task, seed=seed, planner=protocol['planner'], mode='objective', capacity=capacity)
                        for capacity in capacities)
    return rows


def measured_callbacks(reports, capacity):
    rows = callback_rows(reports, mode='objective')
    for report, row in zip(reports, rows):
        errors = cache_errors(report, capacity)
        if errors:
            raise ValueError(str(errors))
        for name in ('metric_cache_capacity', 'metric_cache_entries', 'metric_cache_hits', 'metric_computations',
                     'metric_cache_evictions', 'metric_invalid_inputs', 'metric_cache_parity_checks', 'metric_cache_parity_failures'):
            row[name] = report[name]
    return rows


def summarize(rows, protocol):
    expected = {(t['id'], seed, capacity) for t in protocol['tasks']
                for seed in protocol['seeds'] for capacity in protocol['capacities']}
    actual = {(r['task_id'], r['seed'], r['capacity']) for r in rows}
    complete = len(rows) == len(expected) and actual == expected
    faults = sum(bool(r['evidence_errors']) for r in rows)
    groups = []
    for capacity in protocol['capacities']:
        selected = [r for r in rows if r['capacity'] == capacity]
        calls = [c for r in selected for c in r['callbacks']]
        groups.append(dict(capacity=capacity, attempts=len(selected), plans_passed=sum(r['plan_passed'] for r in selected),
                           quality_clearance_passes=sum(r['quality_clearance_passed'] is True for r in selected),
                           barrier_attempts=sum(r['task_id'].endswith('barrier') for r in selected),
                           metric_invocations=sum(c['metric_evaluations'] for c in calls),
                           uncached_computation_attempts=sum(c['metric_computations'] for c in calls),
                           cache_hits=sum(c['metric_cache_hits'] for c in calls),
                           cache_evictions=sum(c['metric_cache_evictions'] for c in calls),
                           parity_checks=sum(c['metric_cache_parity_checks'] for c in calls),
                           parity_failures=sum(c['metric_cache_parity_failures'] for c in calls)))
    lookup = {(r['task_id'], r['seed'], r['capacity']): r for r in rows}
    paired = []
    for task in protocol['tasks']:
        for seed in protocol['seeds']:
            original, cached = (lookup.get((task['id'], seed, cap)) for cap in protocol['capacities'])
            if original is None or cached is None:
                continue
            for a, b in zip(original['callbacks'], cached['callbacks']):
                if a['metric_mean_us'] and b['metric_mean_us'] is not None:
                    paired.append(dict(task_id=task['id'], seed=seed, call=a['call'],
                                       uncached_mean_us=a['metric_mean_us'], cached_mean_us=b['metric_mean_us'],
                                       relative_reduction=1 - b['metric_mean_us'] / a['metric_mean_us']))
    median = statistics.median(p['relative_reduction'] for p in paired) if paired else None
    denominator = len(expected) // 2
    loss = (groups[0]['plans_passed'] - groups[1]['plans_passed']) / denominator
    target = protocol['descriptive_diagnostic_target']
    valid = complete and faults == 0
    met = (valid and len(paired) == 18 and median >= target['minimum_median_per_call_metric_duration_reduction'] and
           loss <= target['maximum_plan_success_loss'])
    return dict(schema_version=1, complete=complete, dataset_valid=valid, completed_trials=len(rows),
                evidence_faults=faults, groups=groups, matched_call_durations=paired,
                median_metric_duration_reduction=median, descriptive_diagnostic_target_met=met,
                physical_execution_verified=False, stable_acceptance_completed=False,
                general_performance_improvement_demonstrated=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or not output.is_relative_to(ROOT / 'artifacts/runs') or git('status', '--porcelain'):
        parser.error('commit source and use a new output inside artifacts/runs')
    protocol = json.loads(PROTOCOL.read_text())
    trials = matrix(protocol)
    if len(trials) != 12 or protocol['capacities'] != [0, 8192] or protocol['seeds'] != [42, 71, 103]:
        parser.error('V1 requires the frozen 12-cell matrix')
    paths = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_cache_ablation.py', 'scripts/run_conditioning_ablation.py',
        'scripts/run_conditioning_profile.py', PROTOCOL.relative_to(ROOT).as_posix(),
    })
    commit = git('rev-parse', 'HEAD')
    checksums = {name: digest(ROOT / name) for name in paths}
    for name, expected in checksums.items():
        blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'source differs from Git: {name}')
    snapshot = dict(source_commit=commit, source_sha256=checksums, protocol_sha256=digest(PROTOCOL),
                    protocol=protocol, matrix=trials, development_subset=False)
    output.mkdir(parents=True)
    (output / 'study_manifest.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    rows, inputs, fingerprints = [], None, {}
    for index, trial in enumerate(trials, 1):
        directory = output / f'trial_{index:03d}'
        command = trial_command(trial, directory, protocol) + ['--metric-cache-capacity', str(trial['capacity'])]
        print(f'[{index}/12] {trial["task"]["id"]}, seed={trial["seed"]}, capacity={trial["capacity"]}', flush=True)
        code, timed_out = run_trial(command, output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        expected_setting = f'conditioning_cache_capacity:={trial["capacity"]}'
        if manifest.get('command', []).count(expected_setting) != 1:
            errors.append('cache command differs from declared capacity')
        fingerprint = paired_fingerprint(manifest, result)
        runtime = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if inputs is not None and inputs != runtime:
            errors.append('installed/dependencies/model changed')
        inputs = runtime
        key = (trial['task']['id'], trial['seed'])
        if key in fingerprints and fingerprints[key] != fingerprint:
            errors.append('paired scene/start/goals changed')
        fingerprints[key] = fingerprint
        if code not in (0, 1) or timed_out or not result:
            errors.append(f'worker fault: exit={code}, timeout={timed_out}')
        if any('native lifecycle error' in error for error in result.get('errors', [])):
            errors.append('native lifecycle fault')
        reports = result.get('reports', [])
        callbacks = []
        try:
            if not reports:
                raise ValueError('missing cache reports')
            callbacks = measured_callbacks(reports, trial['capacity'])
        except (ValueError, TypeError, KeyError) as error:
            errors.append(str(error))
        task = result.get('task_result', {})
        if len(reports) != len(task.get('planner_interface_wall_time_s', [])):
            errors.append('reports do not cover pipeline calls')
        good = result.get('passed') is True and not errors
        clearance = task.get('minimum_clearance_m')
        finite_clearance = type(clearance) in (int, float) and math.isfinite(clearance)
        quality = (good and finite_clearance and clearance >= protocol['minimum_quality_clearance_m']) if trial['task']['scene_profile'] == 'barrier' else None
        rows.append(dict(trial=index, task_id=trial['task']['id'], seed=trial['seed'], capacity=trial['capacity'],
                         capture_directory=directory.name, plan_passed=good, quality_clearance_passed=quality,
                         evidence_errors=errors, contract_errors=result.get('errors', []), callbacks=callbacks,
                         reason=task.get('reason', 'missing task result'),
                         trajectory_metrics={key: task.get(key) if good else None for key in METRICS}))
        (output / 'measurements.json').write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
        state = summarize(rows, protocol)
        (output / 'summary.json').write_text(json.dumps(state, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/12] {"PASS" if good else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
    print(json.dumps({key: value for key, value in state.items() if key != 'matched_call_durations'}, allow_nan=False))
    return 0 if state['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
