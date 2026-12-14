#!/usr/bin/env python3
"""Verify all eighteen reference-audit attempts without promoting path agreement."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_cache_ablation import read_json, sha
from archive_conditioning_metrics import scrub
from archive_conditioning_single_copy import validate_stored_build
from run_conditioned_ompl_smoke import extract_result, lifecycle_errors
from run_conditioning_ablation import ROOT, METRICS, binding_errors, paired_fingerprint
from run_conditioning_reference import matrix, measurements, summarize
from run_conditioning_single_copy import build_profile_errors


PROTOCOL_PATH = 'docs/protocols/conditioning_reference_v1.json'
STUDY_ONLY = {PROTOCOL_PATH, 'scripts/run_conditioning_reference.py',
              'scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_ablation.py',
              'scripts/run_conditioning_profile.py'}


def verify_row(trial, row, result, log, manifest, build, protocol):
    validate_stored_build(build)
    if row['build_profile_before'] != build or row['build_profile_after'] != build:
        raise ValueError('build changed during capture')
    if build_profile_errors(row['build_profile_after'], build, manifest):
        raise ValueError('installed binaries differ from frozen compiler profile')
    task = result['task_result']
    if extract_result(log) != task or lifecycle_errors(log, task):
        raise ValueError('native task payload differs or lifecycle failed')
    if (type(result['passed']) is not bool or result['passed'] != (not result['errors']) or
            result['passed'] != (task.get('final_state') == 'SUCCESS') or
            task.get('execution_performed') is not False or
            task.get('physical_execution_verified') is not False):
        raise ValueError('native outcome or planning-only contract differs')
    callbacks = measurements(result, trial['adaptive'], trial['planner'])
    passed = result['passed']
    clearance = task.get('minimum_clearance_m')
    quality = passed and type(clearance) in (int, float) and math.isfinite(clearance) and clearance >= protocol['minimum_quality_clearance_m']
    if (row['evidence_errors'] != [] or type(row['plan_passed']) is not bool or
            row['plan_passed'] is not passed or row['quality_clearance_passed'] is not quality or
            row['native_fault'] is not False or row['worker_timeout'] is not False or
            type(row['worker_exit']) is not int or row['worker_exit'] != (0 if passed else 1) or
            row['contract_errors'] != result['errors'] or row['reason'] != task['reason'] or
            row['callbacks'] != callbacks or row['reports'] != result['reports']):
        raise ValueError('observation differs from native evidence')
    if set(row['trajectory_metrics']) != set(METRICS):
        raise ValueError('metric inventory differs')
    for key in METRICS:
        expected = task.get(key) if passed else None
        if row['trajectory_metrics'][key] != expected:
            raise ValueError('metric differs: ' + key)
        if key == 'minimum_clearance_m' and trial['task']['scene_profile'] == 'none':
            if expected is not None:
                raise ValueError('empty-world clearance must remain unavailable')
        elif passed and (type(expected) not in (int, float) or not math.isfinite(expected) or expected < 0):
            raise ValueError('positive native task metric invalid: ' + key)


def verify(study):
    snapshot = read_json(study / 'study_manifest.json')
    rows, measured = (read_json(study / name) for name in ('measurements.json', 'summary.json'))
    protocol, build = snapshot['protocol'], snapshot['build_profile']
    trials = matrix(protocol)
    if (snapshot['development_diagnosis'] is not True or snapshot['matrix'] != trials or
            len(trials) != 18 or len(rows) != 18 or
            protocol['protocol_id'] != 'm2-conditioning-reference-v1' or
            protocol['seeds'] != [42, 71, 103] or protocol['integration_modes'] != [False, True] or
            summarize(rows, protocol) != measured or measured['dataset_valid'] is not True):
        raise ValueError('not a complete valid frozen V1 diagnosis and unchanged summary')
    if {p.name for p in study.glob('trial_*') if p.is_dir()} != {f'trial_{i:03d}' for i in range(1, 19)}:
        raise ValueError('capture inventory differs')
    expected_sources = set(snapshot['source_sha256']) - STUDY_ONLY
    if len(snapshot['source_sha256']) != 33 or len(expected_sources) != 28 or not STUDY_ONLY <= set(snapshot['source_sha256']):
        raise ValueError('source inventory differs')
    commit, blobs, bindings, fingerprints, runtime = snapshot['source_commit'], {}, [], {}, None

    def bind(manifest, attempt):
        if manifest['source_commit'] != commit or manifest.get('dirty_source', False):
            raise ValueError('source commit or cleanliness differs')
        for name, expected in manifest['source_sha256'].items():
            if name not in blobs:
                blobs[name] = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
            if hashlib.sha256(blobs[name]).hexdigest() != expected:
                raise ValueError('source digest differs: ' + name)
            bindings.append(dict(attempt=attempt, path=name, commit=commit, sha256=expected))

    bind(snapshot, 'study_manifest')
    if hashlib.sha256(blobs[PROTOCOL_PATH]).hexdigest() != snapshot['protocol_sha256'] or json.loads(blobs[PROTOCOL_PATH]) != protocol:
        raise ValueError('protocol differs from frozen Git blob')
    for index, (trial, row) in enumerate(zip(trials, rows), 1):
        name = f'trial_{index:03d}'
        if (type(row['trial']) is not int or type(row['seed']) is not int or type(row['adaptive']) is not bool or
                (row['trial'], row['task_id'], row['planner'], row['seed'], row['adaptive'], row['capture_directory']) !=
                (index, trial['task']['id'], trial['planner'], trial['seed'], trial['adaptive'], name)):
            raise ValueError('row identity differs: ' + name)
        directory = study / name
        manifest, result = (read_json(directory / p) for p in ('manifest.json', 'result.json'))
        errors = binding_errors(trial, manifest, result, snapshot, protocol, expected_sources=expected_sources)
        settings = ('conditioning_single_copy:=false', 'conditioning_cache_capacity:=0',
                    'conditioning_reference_audit:=true',
                    f'conditioning_adaptive_cost:={str(trial["adaptive"]).lower()}')
        if errors or any(manifest['command'].count(s) != 1 for s in settings):
            raise ValueError('runtime source/settings differ: ' + str(errors))
        bind(manifest, name)
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        pair = (trial['task']['id'], trial['seed'])
        if (runtime is not None and runtime != inputs) or (pair in fingerprints and fingerprints[pair] != fingerprint):
            raise ValueError('installed/model/paired scene changed')
        runtime, fingerprints[pair] = inputs, fingerprint
        if read_json(directory / 'model_inputs.json') != result['model_inputs']:
            raise ValueError('model sidecar differs')
        verify_row(trial, row, result, (directory / 'launch.log').read_text(), manifest, build, protocol)
        owner = read_json(directory / 'launch_owner.json')
        if owner.get('exited') is not True or not owner.get('start_ticks'):
            raise ValueError('launch termination evidence missing')
        worker = json.loads((study / f'worker_{index:03d}.log').read_text().strip().splitlines()[-1])
        if type(worker.get('passed')) is not bool or worker['passed'] != result['passed'] or worker.get('errors') != result['errors']:
            raise ValueError('worker terminal output differs')
    return snapshot, rows, measured, bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--verify-only', action='store_true')
    args = parser.parse_args()
    if args.verify_only and args.output is not None:
        parser.error('verification does not write an archive')
    if not args.verify_only and (args.output is None or args.output.exists() or
                                not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines')):
        parser.error('archiving requires a new artifacts/baselines output')
    snapshot, rows, summary, bindings = verify(args.study)
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'],
                    artifact_integrity_verified=True, dataset_valid=True, completed_trials=len(rows),
                    source_bindings_verified=len(bindings), typed_pipeline_reports=summary['typed_reports'],
                    descriptive_reference_target_met=summary['descriptive_reference_target_met'],
                    mathematical_true_error_verified=False, candidate_ready=False,
                    full_task_verified=False, physical_execution_verified=False,
                    stable_acceptance_completed=False, general_performance_improvement_demonstrated=False)
    if args.verify_only:
        print(json.dumps(metadata, allow_nan=False))
        return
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
    table = [dict(trial=r['trial'], task_id=r['task_id'], planner=r['planner'], seed=r['seed'],
                  adaptive=r['adaptive'], plan_passed=r['plan_passed'],
                  quality_clearance_passed=r['quality_clearance_passed'],
                  minimum_clearance_m=r['trajectory_metrics']['minimum_clearance_m'],
                  reached_calls=len(r['reports']),
                  positive_reference_reports=sum(p['success'] and p['reference_audit_passed'] for p in r['reports']),
                  reference_checked_edges=sum(p['reference_checked_edges'] for p in r['reports']),
                  reference_failed_edges=sum(p['reference_failed_edges'] for p in r['reports']),
                  reference_density_samples=sum(p['reference_density_samples'] for p in r['reports']),
                  reference_adaptive_samples=sum(p['reference_adaptive_samples'] for p in r['reports']),
                  reference_audit_elapsed_s=sum(p['reference_audit_elapsed_s'] for p in r['reports']),
                  reason=r['reason'].strip()) for r in rows]
    with (args.output / 'trial_measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    metadata.update(original_sha256=originals,
                    normalization='machine-root redaction; JSON formatting; log trailing whitespace stripped; numeric values and native failures unchanged')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True, allow_nan=False) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({k: v for k, v in metadata.items() if k != 'original_sha256'}, allow_nan=False))


if __name__ == '__main__':
    main()
