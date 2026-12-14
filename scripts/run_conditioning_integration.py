#!/usr/bin/env python3
"""Retain a frozen legacy/adaptive edge-cost search diagnosis, including failures."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys

from run_conditioned_ompl_smoke import integration_errors
from run_conditioning_barrier_range import measurements
from run_conditioning_single_copy import read_build_profile, build_profile_errors
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, METRICS, digest, git, trial_command, run_trial,
    load_capture, binding_errors, paired_fingerprint,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_integration_v1.json'


def matrix(protocol):
    rows = []
    for task_index, task in enumerate(protocol['tasks']):
        for seed_index, seed in enumerate(protocol['seeds']):
            modes = protocol['integration_modes']
            if (task_index + seed_index) % 2:
                modes = list(reversed(modes))
            rows.extend(dict(task=task, planner=protocol['planner'], mode='objective',
                             seed=seed, adaptive=adaptive) for adaptive in modes)
    return rows


def summarize(rows, protocol):
    key = lambda r: (r['task_id'], r['seed'], r['adaptive'])
    expected = {(r['task']['id'], r['seed'], r['adaptive']) for r in matrix(protocol)}
    complete = len(rows) == len(expected) and {key(r) for r in rows} == expected
    valid = complete and not any(r['evidence_errors'] or r['worker_timeout'] or r['native_fault'] for r in rows)
    groups = [dict(adaptive=enabled, attempts=sum(r['adaptive'] is enabled for r in rows),
                   plans_passed=sum(r['plan_passed'] for r in rows if r['adaptive'] is enabled),
                   quality_plans_passed=sum(r['quality_clearance_passed'] for r in rows if r['adaptive'] is enabled))
              for enabled in protocol['integration_modes']]
    indexed = {key(r): r for r in rows}
    pairs = []
    for task in protocol['tasks']:
        for seed in protocol['seeds']:
            legacy = indexed.get((task['id'], seed, False))
            adaptive = indexed.get((task['id'], seed, True))
            if not legacy or not adaptive or legacy['evidence_errors'] or adaptive['evidence_errors']:
                continue
            for index, (a, b) in enumerate(zip(legacy['reports'], adaptive['reports'])):
                count = a['search_cost_evaluations']
                if count:
                    pairs.append(dict(task_id=task['id'], seed=seed, reached_call=index + 1,
                                      legacy_success=a['success'], adaptive_success=b['success'],
                                      legacy_cost_evaluations=count,
                                      adaptive_cost_evaluations=b['search_cost_evaluations'],
                                      relative_cost_callback_reduction=1 - b['search_cost_evaluations'] / count))
    return dict(schema_version=1, complete=complete, dataset_valid=valid,
                completed_trials=len(rows), evidence_faults=sum(bool(r['evidence_errors']) for r in rows),
                groups=groups, matched_reached_calls=pairs,
                median_cost_callback_reduction=statistics.median(p['relative_cost_callback_reduction'] for p in pairs) if pairs else None,
                numerical_accuracy_verified=False, candidate_ready=False,
                original_ompl_log_coverage_verified=False, full_task_verified=False,
                physical_execution_verified=False, stable_acceptance_completed=False,
                general_performance_improvement_demonstrated=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if (sys.platform != 'linux' or output.exists() or
            not output.is_relative_to(ROOT / 'artifacts/runs') or git('status', '--porcelain')):
        parser.error('run in sourced Ubuntu, commit source, and choose a new artifacts/runs output')
    protocol = json.loads(PROTOCOL.read_text())
    trials = matrix(protocol)
    if (len(trials) != 12 or protocol['seeds'] != [42, 71, 103] or
            protocol['integration_modes'] != [False, True]):
        parser.error('V1 requires all twelve frozen cells')
    sources = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_integration.py', 'scripts/run_conditioning_barrier_range.py',
        'scripts/run_conditioning_ablation.py', 'scripts/run_conditioning_single_copy.py',
        'scripts/run_conditioning_profile.py', PROTOCOL.relative_to(ROOT).as_posix(),
    })
    commit = git('rev-parse', 'HEAD')
    checksums = {name: digest(ROOT / name) for name in sources}
    for name, expected in checksums.items():
        blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            parser.error(f'source differs from Git: {name}')
    snapshot = dict(source_commit=commit, source_sha256=checksums, protocol=protocol,
                    protocol_sha256=digest(PROTOCOL), matrix=trials, development_diagnosis=True,
                    build_profile=read_build_profile())
    output.mkdir(parents=True)
    (output / 'study_manifest.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
    rows, runtime, fingerprints = [], None, {}
    for index, trial in enumerate(trials, 1):
        before = read_build_profile()
        if before != snapshot['build_profile']:
            raise ValueError('build changed before trial; do not mix binaries')
        directory = output / f'trial_{index:03d}'
        command = trial_command(trial, directory, protocol)
        if trial['adaptive']:
            command.append('--adaptive-cost-integration')
        print(f'[{index}/12] {trial["task"]["id"]}, seed={trial["seed"]}, adaptive={trial["adaptive"]}', flush=True)
        code, timeout = run_trial(command, output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        after = read_build_profile()
        errors += build_profile_errors(after, snapshot['build_profile'], manifest)
        settings = ['conditioning_single_copy:=false', 'conditioning_cache_capacity:=0',
                    f'conditioning_adaptive_cost:={str(trial["adaptive"]).lower()}']
        if any(manifest.get('command', []).count(setting) != 1 for setting in settings):
            errors.append('effective optimization settings differ')
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and runtime != inputs:
            errors.append('installed/model/dependencies changed')
        runtime = inputs
        pair = (trial['task']['id'], trial['seed'])
        if pair in fingerprints and fingerprints[pair] != fingerprint:
            errors.append('paired scene/start/goals changed')
        fingerprints[pair] = fingerprint
        native_fault = any('native lifecycle error' in e for e in result.get('errors', []))
        if code not in (0, 1) or timeout or not result:
            errors.append(f'worker fault: exit={code}, timeout={timeout}')
        stats, callbacks = [], []
        reports = result.get('reports', [])
        try:
            stats, callbacks = measurements(result, (directory / 'launch.log').read_text(), 'objective', 0.0)
            for report in reports:
                errors += integration_errors(report, trial['adaptive'])
        except (KeyError, ValueError, TypeError, OSError) as error:
            errors.append(str(error))
        task = result.get('task_result', {})
        passed = result.get('passed') is True and not errors and not native_fault
        clearance = task.get('minimum_clearance_m')
        quality = passed and type(clearance) in (int, float) and math.isfinite(clearance) and clearance >= protocol['minimum_quality_clearance_m']
        rows.append(dict(trial=index, task_id=trial['task']['id'], seed=trial['seed'], adaptive=trial['adaptive'],
                         capture_directory=directory.name, worker_exit=code, worker_timeout=timeout,
                         native_fault=native_fault, build_profile_before=before, build_profile_after=after,
                         plan_passed=passed, quality_clearance_passed=quality, evidence_errors=errors,
                         contract_errors=result.get('errors', []), reason=task.get('reason', 'missing task result'),
                         native_search=stats, callbacks=callbacks, reports=reports,
                         trajectory_metrics={key: task.get(key) if passed else None for key in METRICS}))
        summary = summarize(rows, protocol)
        for name, value in (('measurements.json', rows), ('summary.json', summary)):
            (output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/12] {"PASS" if passed else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
    print(json.dumps(summary, allow_nan=False))
    return 0 if summary['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
