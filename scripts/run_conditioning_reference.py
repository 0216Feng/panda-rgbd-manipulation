#!/usr/bin/env python3
"""Freeze and retain the complete returned-edge fixed-grid agreement diagnosis."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

from run_conditioned_ompl_smoke import (
    report_errors, cache_errors, single_copy_errors, integration_errors, reference_errors,
)
from run_conditioning_profile import callback_rows
from run_conditioning_single_copy import read_build_profile, build_profile_errors
from run_conditioning_ablation import (
    ROOT, SOURCES, SOURCE_FILES, METRICS, digest, git, trial_command, run_trial,
    load_capture, binding_errors, paired_fingerprint,
)


PROTOCOL = ROOT / 'docs/protocols/conditioning_reference_v1.json'


def matrix(protocol):
    rows = []
    for cell_index, cell in enumerate(protocol['cells']):
        for seed_index, seed in enumerate(protocol['seeds']):
            modes = protocol['integration_modes']
            if (cell_index + seed_index) % 2:
                modes = list(reversed(modes))
            rows.extend(dict(task=cell, planner=cell['planner'], mode='objective',
                             seed=seed, adaptive=adaptive) for adaptive in modes)
    return rows


def measurements(result, adaptive, planner):
    reports, task = result.get('reports', []), result.get('task_result', {})
    errors = report_errors(reports, enabled=True, hard=False, require_profile=True)
    for report in reports:
        errors += cache_errors(report, 0) + single_copy_errors(report, False)
        errors += integration_errors(report, adaptive) + reference_errors(report, True)
        if report.get('planner_id') != planner:
            errors.append('typed report planner differs')
    times, statuses = task.get('planner_interface_wall_time_s'), task.get('planner_interface_call_success')
    if (not isinstance(times, list) or not times or not isinstance(statuses, list) or
            len(times) != len(reports) or statuses != [r.get('success') for r in reports] or
            any(type(v) is not bool for v in statuses) or
            any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in times) or
            (result.get('passed') is True and (len(reports) != 3 or not all(statuses)))):
        errors.append('typed reports do not cover native pipeline calls')
    if errors:
        raise ValueError(str(errors))
    return callback_rows(reports, mode='objective')


def summarize(rows, protocol):
    expected = {(t['task']['id'], t['seed'], t['adaptive']) for t in matrix(protocol)}
    complete = len(rows) == len(expected) and {(r['task_id'], r['seed'], r['adaptive']) for r in rows} == expected
    valid = complete and not any(r['evidence_errors'] or r['worker_timeout'] or r['native_fault'] for r in rows)
    reports = [p for r in rows if not r['evidence_errors'] and not r['worker_timeout'] and not r['native_fault']
               for p in r['reports']]
    positive = [p for p in reports if p['success'] and p['reference_audit_passed']]
    positive_edges = sum(p['reference_checked_edges'] for p in positive)
    failed_edges = sum(p['reference_failed_edges'] for p in reports)
    target = protocol['descriptive_reference_target']
    met = (valid and len(positive) >= target['minimum_positive_reference_reports'] and
           positive_edges >= target['minimum_positive_reference_edges'] and
           failed_edges <= target['maximum_reference_failed_edges'])
    groups = []
    for cell in protocol['cells']:
        for enabled in protocol['integration_modes']:
            selected = [r for r in rows if r['task_id'] == cell['id'] and r['adaptive'] is enabled]
            groups.append(dict(task_id=cell['id'], adaptive=enabled, attempts=len(selected),
                               plans_passed=sum(r['plan_passed'] for r in selected),
                               quality_clearance_passes=sum(r['quality_clearance_passed'] for r in selected)))
    return dict(schema_version=1, complete=complete, dataset_valid=valid, completed_trials=len(rows),
                evidence_faults=sum(bool(r['evidence_errors']) for r in rows), groups=groups,
                typed_reports=len(reports), positive_reference_reports=len(positive),
                positive_reference_edges=positive_edges, reference_failed_edges=failed_edges,
                reference_density_samples=sum(p['reference_density_samples'] for p in reports),
                reference_adaptive_samples=sum(p['reference_adaptive_samples'] for p in reports),
                maximum_positive_coarse_fine_relative_error=max((p['reference_max_coarse_fine_relative_error'] for p in positive), default=None),
                maximum_positive_adaptive_fine_relative_error=max((p['reference_max_adaptive_fine_relative_error'] for p in positive), default=None),
                descriptive_reference_target_met=met, mathematical_true_error_verified=False,
                candidate_ready=False, full_task_verified=False, physical_execution_verified=False,
                stable_acceptance_completed=False, general_performance_improvement_demonstrated=False)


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
    if len(trials) != 18 or protocol['seeds'] != [42, 71, 103] or protocol['integration_modes'] != [False, True]:
        parser.error('V1 requires all eighteen frozen cells')
    sources = sorted(set(SOURCES) | {p.as_posix() for p in SOURCE_FILES} | {
        'scripts/run_conditioning_reference.py', 'scripts/run_conditioning_ablation.py',
        'scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_profile.py',
        PROTOCOL.relative_to(ROOT).as_posix(),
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
            raise ValueError('build changed before trial')
        directory = output / f'trial_{index:03d}'
        command = trial_command(trial, directory, protocol) + ['--reference-audit']
        if trial['adaptive']:
            command.append('--adaptive-cost-integration')
        print(f'[{index}/18] {trial["task"]["id"]}, seed={trial["seed"]}, adaptive={trial["adaptive"]}', flush=True)
        code, timeout = run_trial(command, output / f'worker_{index:03d}.log', protocol['worker_timeout_s'])
        result, errors = load_capture(directory / 'result.json')
        manifest, manifest_errors = load_capture(directory / 'manifest.json')
        errors += manifest_errors + binding_errors(trial, manifest, result, snapshot, protocol)
        after = read_build_profile()
        errors += build_profile_errors(after, snapshot['build_profile'], manifest)
        settings = ['conditioning_single_copy:=false', 'conditioning_cache_capacity:=0',
                    'conditioning_reference_audit:=true', f'conditioning_adaptive_cost:={str(trial["adaptive"]).lower()}']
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
        callbacks = []
        try:
            callbacks = measurements(result, trial['adaptive'], trial['planner'])
        except (KeyError, ValueError, TypeError) as error:
            errors.append(str(error))
        task = result.get('task_result', {})
        passed = result.get('passed') is True and not errors and not native_fault
        clearance = task.get('minimum_clearance_m')
        quality = passed and type(clearance) in (int, float) and math.isfinite(clearance) and clearance >= protocol['minimum_quality_clearance_m']
        rows.append(dict(trial=index, task_id=trial['task']['id'], planner=trial['planner'], seed=trial['seed'],
                         adaptive=trial['adaptive'], capture_directory=directory.name, worker_exit=code,
                         worker_timeout=timeout, native_fault=native_fault, build_profile_before=before,
                         build_profile_after=after, plan_passed=passed, quality_clearance_passed=quality,
                         evidence_errors=errors, contract_errors=result.get('errors', []),
                         reason=task.get('reason', 'missing task result'), callbacks=callbacks,
                         reports=result.get('reports', []),
                         trajectory_metrics={key: task.get(key) if passed else None for key in METRICS}))
        summary = summarize(rows, protocol)
        for name, value in (('measurements.json', rows), ('summary.json', summary)):
            (output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
        print(f'[{index}/18] {"PASS" if passed else "FAIL"}: {rows[-1]["reason"].strip()}', flush=True)
    print(json.dumps(summary, allow_nan=False))
    return 0 if summary['dataset_valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
