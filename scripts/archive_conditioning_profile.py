#!/usr/bin/env python3
"""Retain every callback-profile attempt after verifying native/source parity."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_metrics import scrub
from run_conditioning_ablation import ROOT, binding_errors, paired_fingerprint
from run_conditioning_profile import callback_rows, matrix, summary


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(study):
    snapshot = json.loads((study / 'study_manifest.json').read_text())
    rows = json.loads((study / 'profiles.json').read_text())
    measured = json.loads((study / 'summary.json').read_text())
    trials = matrix(snapshot['protocol'])
    if snapshot['development_subset'] or snapshot['matrix'] != trials or len(trials) != 6:
        raise ValueError('profile matrix differs from the frozen six attempts')
    if not measured['complete'] or not measured['dataset_valid'] or summary(rows) != measured:
        raise ValueError('profile summary differs from observations or has faults')
    commit = snapshot['source_commit']
    cache, bindings, runtime, fingerprints = {}, [], None, {}

    def bind(manifest, attempt):
        if manifest['source_commit'] != commit or manifest.get('dirty_source', False):
            raise ValueError(f'{attempt}: runtime source/cleanliness differs')
        for name, expected in manifest['source_sha256'].items():
            if name not in cache:
                blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
                cache[name] = hashlib.sha256(blob).hexdigest()
            if cache[name] != expected:
                raise ValueError(f'{attempt}: source digest mismatch: {name}')
            bindings.append(dict(attempt=attempt, path=name, commit=commit, sha256=expected))

    bind(snapshot, 'study_manifest')
    protocol_name = 'docs/protocols/conditioning_callback_profile_v1.json'
    if snapshot['protocol_sha256'] != cache[protocol_name]:
        raise ValueError('protocol digest differs from frozen Git source')
    committed = json.loads(subprocess.check_output(['git', 'show', f'{commit}:{protocol_name}'], cwd=ROOT))
    if committed != snapshot['protocol'] or len(list(study.glob('trial_*'))) != 6:
        raise ValueError('protocol/capture inventory mismatch')
    for index, (trial, row) in enumerate(zip(trials, rows), 1):
        name = f'trial_{index:03d}'
        if (row['trial'], row['mode'], row['seed'], row['capture_directory']) != (index, trial['mode'], trial['seed'], name):
            raise ValueError(f'{name}: observation identity differs')
        directory = study / name
        manifest = json.loads((directory / 'manifest.json').read_text())
        result = json.loads((directory / 'result.json').read_text())
        expected_sources = set(snapshot['source_sha256']) - {
            'scripts/run_conditioning_profile.py', 'scripts/run_conditioning_ablation.py',
            'docs/protocols/conditioning_callback_profile_v1.json'}
        errors = binding_errors(trial, manifest, result, snapshot, snapshot['protocol'],
                                expected_sources=expected_sources)
        if errors or row['evidence_errors']:
            raise ValueError(f'{name}: {errors or row["evidence_errors"]}')
        bind(manifest, name)
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and runtime != inputs:
            raise ValueError(f'{name}: installed/model/dependencies changed')
        runtime = inputs
        seed = trial['seed']
        if seed in fingerprints and fingerprints[seed] != fingerprint:
            raise ValueError(f'{name}: paired fixture changed')
        fingerprints[seed] = fingerprint
        if row['callbacks'] != callback_rows(result['reports'], mode=trial['mode']):
            raise ValueError(f'{name}: callback measurements differ from native reports')
        if (row['plan_passed'] != result['passed'] or row['reason'] != result['task_result']['reason'] or
                row['contract_errors'] != result['errors']):
            raise ValueError(f'{name}: native planning outcome differs')
        owner = json.loads((directory / 'launch_owner.json').read_text())
        if owner['exited'] is not True or not owner['start_ticks']:
            raise ValueError(f'{name}: launch termination evidence missing')
    return snapshot, rows, measured, bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'):
        parser.error('use a new archive inside artifacts/baselines')
    snapshot, rows, measured, bindings = verify(args.study)
    original = {p.relative_to(args.study).as_posix(): sha(p) for p in args.study.rglob('*') if p.is_file()}
    args.output.mkdir(parents=True)
    for source in args.study.rglob('*'):
        if not source.is_file():
            continue
        destination = args.output / 'capture' / source.relative_to(args.study)
        destination.parent.mkdir(parents=True, exist_ok=True)
        if source.suffix in ('.json', '.log'):
            text = scrub(source.read_text())
            if source.suffix == '.json':
                text = json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
            else:
                text = '\n'.join(line.rstrip() for line in text.splitlines()) + '\n'
            destination.write_text(text)
        else:
            shutil.copyfile(source, destination)
    csv_rows = [dict(trial=row['trial'], mode=row['mode'], seed=row['seed'],
                     task_plan_passed=row['plan_passed'], capture_directory=row['capture_directory'], **call)
                for row in rows for call in row['callbacks']]
    with (args.output / 'callback_measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(csv_rows[0]))
        writer.writeheader()
        writer.writerows(csv_rows)
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], completed_trials=6,
                    audited_plans=sum(r['plan_passed'] for r in rows),
                    typed_pipeline_reports=len(csv_rows), source_bindings_verified=len(bindings),
                    dataset_valid=measured['dataset_valid'], physical_execution_verified=False,
                    stable_acceptance_completed=False, general_performance_improvement_demonstrated=False,
                    original_sha256=original,
                    normalization='machine-root redaction; JSON formatting; log trailing whitespace stripped; callback numbers unchanged')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if key != 'original_sha256'}))


if __name__ == '__main__':
    main()
