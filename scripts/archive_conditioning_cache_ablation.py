#!/usr/bin/env python3
"""Verify and retain all exact-state cache attempts, including negative results."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_metrics import scrub
from run_conditioned_ompl_smoke import extract_result, lifecycle_errors, report_errors
from run_conditioning_ablation import ROOT, METRICS, binding_errors, paired_fingerprint
from run_conditioning_cache_ablation import matrix, measured_callbacks, summarize


PROTOCOL_PATH = 'docs/protocols/conditioning_cache_ablation_v1.json'
STUDY_ONLY = {
    'scripts/run_conditioning_cache_ablation.py', 'scripts/run_conditioning_ablation.py',
    'scripts/run_conditioning_profile.py', PROTOCOL_PATH,
}


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_observation(trial, row, result, log, capacity, *, callback_reader=measured_callbacks):
    """Reject edits to outcomes, counters, timings or the native task payload."""
    task = result['task_result']
    reports = result['reports']
    if extract_result(log) != task or lifecycle_errors(log, task):
        raise ValueError('native task log differs or has a lifecycle fault')
    if (type(result['passed']) is not bool or type(row['plan_passed']) is not bool or
            row['evidence_errors'] or row['plan_passed'] != result['passed'] or
            row['contract_errors'] != result['errors'] or row['reason'] != task['reason']):
        raise ValueError('observation outcome differs from native capture')
    if result['passed'] != (not result['errors']) or task.get('execution_performed') is not False:
        raise ValueError('inconsistent contract outcome or non-planning capture')
    if result['passed'] != (task.get('final_state') == 'SUCCESS'):
        raise ValueError('task state differs from contract outcome')
    if task.get('physical_execution_verified') is not False:
        raise ValueError('planning-only capture claims physical validation')
    errors = report_errors(reports, enabled=True, hard=False, require_profile=True)
    if errors:
        raise ValueError(f'invalid typed reports: {errors}')
    if any(report['planner_id'] != trial['planner'] for report in reports):
        raise ValueError('typed planner differs from protocol')
    callbacks = callback_reader(reports, capacity)
    times = task.get('planner_interface_wall_time_s')
    statuses = task.get('planner_interface_call_success')
    if (not callbacks or callbacks != row['callbacks'] or not isinstance(times, list) or
            len(times) != len(callbacks) or not isinstance(statuses, list) or len(statuses) != len(times) or
            any(type(t) not in (int, float) or not math.isfinite(t) or t < 0 for t in times) or
            any(type(s) is not bool for s in statuses) or
            statuses != [report['success'] for report in reports]):
        raise ValueError('callback measurements do not cover native pipeline calls')
    if result['passed'] and (len(reports) != 3 or not all(statuses)):
        raise ValueError('positive task lacks three successful native stages')
    if set(row['trajectory_metrics']) != set(METRICS):
        raise ValueError('trajectory metric inventory differs')
    for key in METRICS:
        expected = task.get(key) if result['passed'] else None
        if row['trajectory_metrics'].get(key) != expected:
            raise ValueError(f'trajectory metric differs: {key}')
        if result['passed'] and key != 'minimum_clearance_m' and (
                type(expected) not in (int, float) or not math.isfinite(expected) or expected < 0):
            raise ValueError(f'positive trajectory metric invalid: {key}')


def verify(study):
    snapshot = read_json(study / 'study_manifest.json')
    rows = read_json(study / 'measurements.json')
    measured = read_json(study / 'summary.json')
    protocol = snapshot['protocol']
    trials = matrix(protocol)
    if (snapshot['development_subset'] is not False or snapshot['matrix'] != trials or
            len(trials) != 12 or len(rows) != 12 or protocol['capacities'] != [0, 8192]):
        raise ValueError('not the complete frozen twelve-attempt matrix')
    if (measured.get('complete') is not True or measured.get('dataset_valid') is not True or
            summarize(rows, protocol) != measured):
        raise ValueError('summary invalid or differs from all observations')
    captures = {p.name for p in study.glob('trial_*') if p.is_dir()}
    if captures != {f'trial_{i:03d}' for i in range(1, 13)}:
        raise ValueError('capture inventory differs from the matrix')
    # Derive the runtime inventory from this historical snapshot, not today's runner.
    expected_sources = set(snapshot['source_sha256']) - STUDY_ONLY
    if (len(snapshot['source_sha256']) != 29 or len(expected_sources) != 25 or
            not STUDY_ONLY <= set(snapshot['source_sha256']) or
            'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_cache.hpp' not in expected_sources):
        raise ValueError('frozen source inventory incomplete')
    commit = snapshot['source_commit']
    blobs, bindings, fingerprints, runtime = {}, [], {}, None

    def bind(manifest, attempt):
        if manifest['source_commit'] != commit or manifest.get('dirty_source', False):
            raise ValueError(f'{attempt}: runtime source or cleanliness differs')
        for name, expected in manifest['source_sha256'].items():
            if name not in blobs:
                blobs[name] = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
            if hashlib.sha256(blobs[name]).hexdigest() != expected:
                raise ValueError(f'{attempt}: Git source digest differs: {name}')
            bindings.append(dict(attempt=attempt, path=name, commit=commit, sha256=expected))

    bind(snapshot, 'study_manifest')
    if (hashlib.sha256(blobs[PROTOCOL_PATH]).hexdigest() != snapshot['protocol_sha256'] or
            json.loads(blobs[PROTOCOL_PATH]) != protocol):
        raise ValueError('protocol differs from frozen Git content')
    for index, (trial, row) in enumerate(zip(trials, rows), 1):
        name = f'trial_{index:03d}'
        if (row['trial'], row['task_id'], row['seed'], row['capacity'], row['capture_directory']) != (
                index, trial['task']['id'], trial['seed'], trial['capacity'], name):
            raise ValueError(f'{name}: row identity differs from protocol')
        directory = study / name
        manifest = read_json(directory / 'manifest.json')
        result = read_json(directory / 'result.json')
        errors = binding_errors(trial, manifest, result, snapshot, protocol, expected_sources=expected_sources)
        if errors or manifest['command'].count(f'conditioning_cache_capacity:={trial["capacity"]}') != 1:
            raise ValueError(f'{name}: runtime binding/settings differ: {errors}')
        bind(manifest, name)
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and runtime != inputs:
            raise ValueError(f'{name}: installed/model/dependencies changed')
        runtime = inputs
        key = (trial['task']['id'], trial['seed'])
        if key in fingerprints and fingerprints[key] != fingerprint:
            raise ValueError(f'{name}: paired scene/start/goals changed')
        fingerprints[key] = fingerprint
        if read_json(directory / 'model_inputs.json') != result['model_inputs']:
            raise ValueError(f'{name}: model sidecar differs')
        verify_observation(trial, row, result, (directory / 'launch.log').read_text(), trial['capacity'])
        clearance = result['task_result'].get('minimum_clearance_m')
        quality = (row['plan_passed'] and type(clearance) in (int, float) and math.isfinite(clearance) and
                   clearance >= protocol['minimum_quality_clearance_m']) if trial['task']['scene_profile'] == 'barrier' else None
        if row['quality_clearance_passed'] is not quality:
            raise ValueError(f'{name}: quality clearance outcome differs')
        owner = read_json(directory / 'launch_owner.json')
        if owner.get('exited') is not True or not owner.get('start_ticks'):
            raise ValueError(f'{name}: launch termination evidence missing')
        worker_log = study / f'worker_{index:03d}.log'
        if not worker_log.is_file():
            raise ValueError(f'{name}: worker log missing')
        worker = json.loads(worker_log.read_text().strip().splitlines()[-1])
        if worker.get('passed') != result['passed'] or worker.get('errors') != result['errors']:
            raise ValueError(f'{name}: worker outcome differs')
    return snapshot, rows, measured, bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'):
        parser.error('use a new archive inside artifacts/baselines')
    snapshot, rows, measured, bindings = verify(args.study)
    originals = {p.relative_to(args.study).as_posix(): sha(p) for p in args.study.rglob('*') if p.is_file()}
    args.output.mkdir(parents=True)
    for source in args.study.rglob('*'):
        if not source.is_file():
            continue
        destination = args.output / 'capture' / source.relative_to(args.study)
        destination.parent.mkdir(parents=True, exist_ok=True)
        if source.suffix in ('.json', '.log'):
            text = scrub(source.read_text())
            text = (json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
                    if source.suffix == '.json' else '\n'.join(line.rstrip() for line in text.splitlines()) + '\n')
            destination.write_text(text)
        else:
            shutil.copyfile(source, destination)
    csv_rows = [dict(trial=r['trial'], task_id=r['task_id'], seed=r['seed'], capacity=r['capacity'],
                     task_plan_passed=r['plan_passed'], **call) for r in rows for call in r['callbacks']]
    with (args.output / 'callback_measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(csv_rows[0]))
        writer.writeheader()
        writer.writerows(csv_rows)
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], completed_trials=12,
                    audited_plans=sum(r['plan_passed'] for r in rows), typed_pipeline_reports=len(csv_rows),
                    source_bindings_verified=len(bindings), dataset_valid=measured['dataset_valid'],
                    descriptive_diagnostic_target_met=measured['descriptive_diagnostic_target_met'],
                    physical_execution_verified=False, stable_acceptance_completed=False,
                    general_performance_improvement_demonstrated=False, original_sha256=originals,
                    normalization='machine-root redaction; JSON formatting; log trailing whitespace stripped; numbers and failure outcomes unchanged')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if key != 'original_sha256'}))


if __name__ == '__main__':
    main()
