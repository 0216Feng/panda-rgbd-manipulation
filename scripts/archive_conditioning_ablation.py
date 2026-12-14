#!/usr/bin/env python3
"""Verify and retain the complete frozen conditioning study, including failures."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_metrics import scrub
from run_conditioning_ablation import (
    ROOT, METRICS, RESUME_POLICY, RESUME_SOURCES, binding_errors, existing_slots,
    paired_fingerprint, pipeline_time, summarize, trial_matrix,
)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_rows(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for name in ('plan_passed', 'native_fault', 'worker_timeout', 'quality_clearance_passed'):
            if row[name] not in ('True', 'False', ''):
                raise ValueError(f'invalid boolean: {name}')
            if row[name] == '' and name != 'quality_clearance_passed':
                raise ValueError(f'missing boolean: {name}')
            row[name] = None if row[name] == '' else row[name] == 'True'
        for name in ('trial', 'seed', 'worker_exit'):
            row[name] = int(row[name])
        for name in (*METRICS, 'trial_wall_time_s', 'planner_interface_total_s'):
            row[name] = None if row[name] == '' else float(row[name])
        for name in ('evidence_errors', 'contract_errors'):
            row[name] = json.loads(row[name])
    return rows


def verify(study):
    snapshot = json.loads((study / 'study_manifest.json').read_text())
    summary = json.loads((study / 'summary.json').read_text())
    rows = read_rows(study / 'measurements.csv')
    protocol = snapshot['protocol']
    matrix = trial_matrix(protocol)
    if snapshot['development_subset'] is not False or snapshot['matrix'] != matrix or len(rows) != 90:
        raise ValueError('not the complete predeclared 90-cell matrix')
    if not summary['complete'] or not summary['dataset_valid'] or summarize(rows, protocol, complete=True) != summary:
        raise ValueError('summary is invalid or not reproducible from CSV')
    receipts = None
    if 'resume_policy' in snapshot:
        if snapshot['resume_policy'] != RESUME_POLICY or snapshot['selected_trials'] != len(matrix):
            raise ValueError('unknown or incomplete resumable study')
        receipts, pending = existing_slots(study, snapshot)
        if pending is not None or len(receipts) != len(matrix):
            raise ValueError('study terminal receipt inventory differs from the complete matrix')
    commit = snapshot['source_commit']
    cache, bindings, fingerprints, runtime = {}, [], {}, None

    def bind(manifest, attempt):
        if manifest['source_commit'] != commit or manifest.get('dirty_source', False):
            raise ValueError(f'{attempt}: source identity/cleanliness mismatch')
        for name, expected in manifest['source_sha256'].items():
            if name not in cache:
                blob = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
                cache[name] = hashlib.sha256(blob).hexdigest()
            if cache[name] != expected:
                raise ValueError(f'{attempt}: Git source hash mismatch: {name}')
            bindings.append(dict(attempt=attempt, path=name, commit=commit, sha256=expected))

    bind(snapshot, 'study_manifest')
    protocol_path = 'docs/protocols/conditioning_ablation_v1.json'
    if snapshot['protocol_sha256'] != cache[protocol_path]:
        raise ValueError('protocol digest mismatch')
    committed_protocol = json.loads(subprocess.check_output(['git', 'show', f'{commit}:{protocol_path}'], cwd=ROOT))
    if protocol != committed_protocol:
        raise ValueError('protocol content differs from frozen Git source')
    if len(list(study.glob('trial_*'))) != 90:
        raise ValueError('capture inventory differs from matrix')
    for index, (trial, row) in enumerate(zip(matrix, rows), 1):
        name = f'trial_{index:03d}'
        if (row['trial'], row['capture_directory'], row['worker_log'], row['task_id'], row['seed'], row['planner'], row['mode']) != (
            index, name, f'worker_{index:03d}.log', trial['task']['id'], trial['seed'], trial['planner'], trial['mode']):
            raise ValueError(f'{name}: row identity differs from matrix')
        directory = study / name
        manifest = json.loads((directory / 'manifest.json').read_text())
        result = json.loads((directory / 'result.json').read_text())
        expected_sources = set(snapshot['source_sha256']) - {
            'scripts/run_conditioning_ablation.py', 'docs/protocols/conditioning_ablation_v1.json'}
        if receipts is not None:
            expected_sources -= RESUME_SOURCES
            receipt = receipts[index - 1]
            if (receipt['interrupted'] or receipt['forced_cleanup'] or receipt['worker_exit'] != row['worker_exit']
                    or receipt['worker_timeout'] != row['worker_timeout']
                    or receipt['trial_wall_time_s'] != row['trial_wall_time_s']):
                raise ValueError(f'{name}: worker receipt differs from the verified CSV')
        errors = binding_errors(trial, manifest, result, snapshot, protocol, expected_sources=expected_sources)
        if errors:
            raise ValueError(f'{name}: {errors}')
        bind(manifest, name)
        fingerprint = paired_fingerprint(manifest, result)
        inputs = {key: fingerprint[key] for key in ('installed', 'dependencies', 'urdf', 'meshes')}
        if runtime is not None and inputs != runtime:
            raise ValueError(f'{name}: installed/runtime/model changed')
        runtime = inputs
        key = (trial['task']['id'], trial['seed'], trial['planner'])
        if key in fingerprints and fingerprints[key] != fingerprint:
            raise ValueError(f'{name}: paired fixture changed')
        fingerprints[key] = fingerprint
        task = result['task_result']
        if row['plan_passed'] != result['passed'] or row['contract_errors'] != result['errors']:
            raise ValueError(f'{name}: CSV outcome differs from native capture')
        if row['task_state'] != task['final_state'] or row['reason'] != task['reason']:
            raise ValueError(f'{name}: native failure detail differs')
        if row['planner_interface_total_s'] != pipeline_time(task):
            raise ValueError(f'{name}: timing differs from capture')
        for metric in METRICS:
            expected = task.get(metric) if row['plan_passed'] else None
            if row[metric] != expected:
                raise ValueError(f'{name}: metric differs: {metric}')
        owner = json.loads((directory / 'launch_owner.json').read_text())
        if owner['exited'] is not True or not owner['start_ticks']:
            raise ValueError(f'{name}: launch termination evidence missing')
    return snapshot, summary, bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, required=True)
    parser.add_argument('--figures', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('archive exists; do not overwrite earlier evidence')
    if not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'):
        parser.error('archive must stay inside artifacts/baselines')
    snapshot, summary, bindings = verify(args.study)
    plots = json.loads((args.figures / 'plot_manifest.json').read_text())
    if (plots['source_commit'] != snapshot['source_commit'] or not plots['complete'] or
            not plots['dataset_valid'] or plots['plotted_trials'] != 90 or
            plots['plotting_script_sha256'] != sha(ROOT / 'scripts/plot_conditioning_ablation.py')):
        raise ValueError('plot provenance does not match the verified study/tool')
    for name, expected in plots['source_sha256'].items():
        if sha(args.study / name) != expected:
            raise ValueError('plot observations changed')
    required = {f'{name}.{extension}' for name in ('plan_success', 'matched_cost', 'world_clearance', 'pipeline_time')
                for extension in ('png', 'svg')} | {'plot_manifest.json'}
    if {p.name for p in args.figures.iterdir() if p.is_file()} != required:
        raise ValueError('figure inventory incomplete/unexpected')
    original = {p.relative_to(args.study).as_posix(): sha(p) for p in args.study.rglob('*') if p.is_file()}
    original_figures = {p.name: sha(p) for p in args.figures.iterdir() if p.is_file()}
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
    # Derived CSV changes only trailing reason whitespace; native JSON stays unchanged.
    csv_path = args.output / 'capture/measurements.csv'
    with csv_path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        fields, normalized_rows = reader.fieldnames, list(reader)
    for row in normalized_rows:
        row['reason'] = '\n'.join(line.rstrip() for line in row['reason'].splitlines()).rstrip()
    with csv_path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(normalized_rows)
    shutil.copytree(args.figures, args.output / 'figures')
    for svg in (args.output / 'figures').glob('*.svg'):
        svg.write_text('\n'.join(line.rstrip() for line in svg.read_text().splitlines()) + '\n')
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'],
                    completed_trials=90, audited_plan_successes=summary['audited_plan_successes'],
                    source_bindings_verified=len(bindings), dataset_valid=True,
                    physical_execution_verified=False, stable_acceptance_completed=False,
                    general_performance_improvement_demonstrated=False,
                    original_sha256=original, original_figure_sha256=original_figures,
                    normalization='machine-root redaction; JSON formatting; log, CSV reason and SVG trailing whitespace stripped; metrics unchanged',
                    note='All planning failures retained. Plot manifest hashes refer to original capture files before archive normalization.')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if not key.startswith('original_')}))


if __name__ == '__main__':
    main()
