#!/usr/bin/env python3
"""Preserve the complete range diagnosis, including known missing upstream logs."""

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
from run_conditioned_ompl_smoke import extract_result, lifecycle_errors, report_errors
from run_conditioning_ablation import ROOT, METRICS, binding_errors, paired_fingerprint, wilson95
from run_conditioning_barrier_range import matrix, measurements, summarize
from run_conditioning_single_copy import build_profile_errors


PROTOCOL_PATH = 'docs/protocols/conditioning_barrier_range_v1.json'
STUDY_ONLY = {PROTOCOL_PATH, 'scripts/run_conditioning_barrier_range.py',
              'scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_ablation.py',
              'scripts/run_conditioning_profile.py'}
MISSING_UPSTREAM = 'native statistics do not cover pipeline calls'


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
    reports = result['reports']
    if trial['mode'] == 'upstream':
        if reports:
            raise ValueError('upstream has fabricated custom reports')
    elif report_errors(reports, enabled=trial['mode'] == 'objective', hard=False, require_profile=True):
        raise ValueError('typed report contract differs')
    times, statuses = task.get('planner_interface_wall_time_s'), task.get('planner_interface_call_success')
    if (not isinstance(times, list) or not times or not isinstance(statuses, list) or
            len(times) != len(statuses) or any(type(v) is not bool for v in statuses) or
            any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in times) or
            (result['passed'] and (len(times) != 3 or not all(statuses)))):
        raise ValueError('native pipeline call contract differs')
    expected_errors, stats, callbacks = [], [], []
    try:
        stats, callbacks = measurements(result, log, trial['mode'], trial['range'])
    except ValueError as error:
        # V1's six upstream captures lack OMPL statistics. Keep that fault, never
        # reinterpret it as task failure or silently waive the complete-data gate.
        if trial['mode'] != 'upstream' or str(error) != MISSING_UPSTREAM or 'Final solution cost ' in log:
            raise
        expected_errors = [MISSING_UPSTREAM]
    passed = result['passed'] and not expected_errors
    clearance = task.get('minimum_clearance_m')
    quality = passed and type(clearance) in (int, float) and math.isfinite(clearance) and clearance >= protocol['minimum_quality_clearance_m']
    if (row['evidence_errors'] != expected_errors or type(row['plan_passed']) is not bool or
            row['plan_passed'] is not passed or row['quality_clearance_passed'] is not quality or
            row['native_fault'] is not False or row['worker_timeout'] is not False or
            type(row['worker_exit']) is not int or row['worker_exit'] != (0 if result['passed'] else 1) or
            row['contract_errors'] != result['errors'] or row['reason'] != task['reason'] or
            row['native_search'] != stats or row['callbacks'] != callbacks):
        raise ValueError('observation differs from native evidence or known coverage fault')
    if set(row['trajectory_metrics']) != set(METRICS):
        raise ValueError('metric inventory differs')
    for key in METRICS:
        expected = task.get(key) if passed else None
        if row['trajectory_metrics'][key] != expected:
            raise ValueError('metric differs: ' + key)
        if result['passed'] and (type(task.get(key)) not in (int, float) or
                                 not math.isfinite(task[key]) or task[key] < 0):
            raise ValueError('positive native task metric invalid: ' + key)


def verify(study):
    snapshot = read_json(study / 'study_manifest.json')
    rows, measured = (read_json(study / name) for name in ('measurements.json', 'summary.json'))
    protocol, build = snapshot['protocol'], snapshot['build_profile']
    trials = matrix(protocol)
    if (snapshot['development_subset'] is not False or snapshot['matrix'] != trials or len(trials) != 18 or
            len(rows) != 18 or protocol['protocol_id'] != 'm2-conditioning-barrier-range-v1' or
            protocol['ranges'] != [0.0, 0.4] or protocol['seeds'] != [42, 71, 103] or
            protocol['modes'] != ['upstream', 'control', 'objective'] or summarize(rows, protocol) != measured):
        raise ValueError('not the complete frozen V1 matrix and unchanged summary')
    if {p.name for p in study.glob('trial_*') if p.is_dir()} != {f'trial_{i:03d}' for i in range(1, 19)}:
        raise ValueError('capture inventory differs')
    expected_sources = set(snapshot['source_sha256']) - STUDY_ONLY
    if len(snapshot['source_sha256']) != 31 or len(expected_sources) != 26 or not STUDY_ONLY <= set(snapshot['source_sha256']):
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
        if (type(row['trial']) is not int or type(row['seed']) is not int or type(row['range']) not in (int, float) or
                (row['trial'], row['task_id'], row['seed'], row['range'], row['mode'], row['capture_directory']) !=
                (index, trial['task']['id'], trial['seed'], trial['range'], trial['mode'], name)):
            raise ValueError('row identity differs: ' + name)
        directory = study / name
        manifest, result = (read_json(directory / p) for p in ('manifest.json', 'result.json'))
        effective = {**protocol, 'planner_range': trial['range']}
        errors = binding_errors(trial, manifest, result, snapshot, effective, expected_sources=expected_sources)
        if errors or any(manifest['command'].count(s) != 1 for s in ('conditioning_single_copy:=false', 'conditioning_cache_capacity:=0')):
            raise ValueError('runtime source/settings differ: ' + str(errors))
        bind(manifest, name)
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if (runtime is not None and runtime != inputs) or (trial['seed'] in fingerprints and fingerprints[trial['seed']] != fingerprint):
            raise ValueError('installed/model/paired scene changed')
        runtime, fingerprints[trial['seed']] = inputs, fingerprint
        if read_json(directory / 'model_inputs.json') != result['model_inputs']:
            raise ValueError('model sidecar differs')
        verify_row(trial, row, result, (directory / 'launch.log').read_text(), manifest, build, protocol)
        owner = read_json(directory / 'launch_owner.json')
        if owner.get('exited') is not True or not owner.get('start_ticks'):
            raise ValueError('launch termination evidence missing')
        worker = json.loads((study / f'worker_{index:03d}.log').read_text().strip().splitlines()[-1])
        if worker.get('passed') != result['passed'] or worker.get('errors') != result['errors']:
            raise ValueError('worker terminal output differs')
    return snapshot, rows, measured, bindings


def native_groups(study, rows, protocol):
    groups = []
    for distance in protocol['ranges']:
        for mode in protocol['modes']:
            selected = [r for r in rows if (r['range'], r['mode']) == (distance, mode)]
            results = [read_json(study / r['capture_directory'] / 'result.json') for r in selected]
            passed = sum(r['passed'] for r in results)
            quality = sum(r['passed'] and r['task_result']['minimum_clearance_m'] >= protocol['minimum_quality_clearance_m'] for r in results)
            groups.append(dict(range=distance, mode=mode, attempts=len(results),
                               native_contract_plans_passed=passed, native_quality_plans_passed=quality,
                               native_plan_rate_wilson95=wilson95(passed, len(results)),
                               search_statistics_coverage_complete=all(not r['evidence_errors'] for r in selected)))
    return groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--verify-only', action='store_true')
    args = parser.parse_args()
    if args.verify_only:
        if args.output is not None:
            parser.error('verification does not write an output archive')
        snapshot, rows, measured, bindings = verify(args.study)
        print(json.dumps(dict(artifact_integrity_verified=True, completed_trials=len(rows),
                              source_bindings_verified=len(bindings), dataset_valid=measured['dataset_valid'],
                              evidence_faults=measured['evidence_faults'],
                              descriptive_range_target_met=measured['descriptive_range_target_met']), allow_nan=False))
        return
    if args.output is None:
        parser.error('archiving requires --output')
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'):
        parser.error('use a new local baseline directory')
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
    table = []
    for row in rows:
        result = read_json(args.study / row['capture_directory'] / 'result.json')
        table.append(dict(trial=row['trial'], seed=row['seed'], range=row['range'], mode=row['mode'],
                          native_contract_plan_passed=result['passed'], study_observation_accepted=row['plan_passed'],
                          minimum_clearance_m=result['task_result'].get('minimum_clearance_m') if result['passed'] else None,
                          native_search_calls_observed=len(row['native_search']),
                          evidence_errors=' | '.join(row['evidence_errors']),
                          native_reason=row['reason'].strip()))
    with (args.output / 'trial_measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], completed_trials=len(rows),
                    artifact_integrity_verified=True, source_bindings_verified=len(bindings),
                    dataset_valid=measured['dataset_valid'], evidence_faults=measured['evidence_faults'],
                    native_groups=native_groups(args.study, rows, snapshot['protocol']),
                    typed_pipeline_reports=sum(len(r['callbacks']) for r in rows),
                    descriptive_range_target_met=measured['descriptive_range_target_met'],
                    physical_execution_verified=False, stable_acceptance_completed=False,
                    general_performance_improvement_demonstrated=False, original_sha256=originals,
                    normalization='machine-root redaction; JSON formatting; log trailing whitespace stripped; native outcomes, coverage faults and numeric values unchanged')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True, allow_nan=False) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({k: v for k, v in metadata.items() if k != 'original_sha256'}, allow_nan=False))


if __name__ == '__main__':
    main()
