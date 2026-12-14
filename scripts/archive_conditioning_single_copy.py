#!/usr/bin/env python3
"""Verify and archive the complete paired single-copy Release diagnosis."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_cache_ablation import read_json, sha, verify_observation
from archive_conditioning_metrics import scrub
from run_conditioning_ablation import ROOT, binding_errors, paired_fingerprint
from run_conditioning_single_copy import matrix, measured_callbacks, summarize, build_profile_errors


PROTOCOL_PATH = 'docs/protocols/conditioning_single_copy_v1.json'
STUDY_ONLY = {'scripts/run_conditioning_single_copy.py', 'scripts/run_conditioning_ablation.py',
              'scripts/run_conditioning_profile.py', PROTOCOL_PATH}


def validate_stored_build(profile, *, target_names=('conditioned_ompl_planner', 'mtc_plan_smoke')):
    if type(profile.get('schema_version')) is not int or profile['schema_version'] != 1 or profile.get('build_type') != 'Release':
        raise ValueError('missing frozen Release build profile')
    targets = profile.get('targets', {})
    if not target_names or set(targets) != set(target_names):
        raise ValueError('build target inventory differs')
    digests = [profile.get('cache_sha256'), profile.get('compile_commands_sha256')]
    unsafe = {'-ffast-math', '-funsafe-math-optimizations', '-ffinite-math-only',
              '-fassociative-math', '-freciprocal-math', '-fno-signed-zeros', '-fno-trapping-math'}
    for name, target in targets.items():
        args = target['arguments']
        if (target['source'] != f'src/panda_manipulation_cpp/src/{name}.cpp' or
                not isinstance(args, list) or any(not isinstance(a, str) for a in args) or
                [a for a in args if a.startswith('-O')] != ['-O3'] or args.count('-DNDEBUG') != 1 or
                any(a in unsafe or a == '-UNDEBUG' or a.startswith(('@', '-Wp,', '-Wl,', '-DNDEBUG=')) for a in args) or
                args.count('-o') != 1 or args.count('-c') != 1):
            raise ValueError('stored compiler command differs from Release protocol')
        if args.index('-c') + 1 == len(args) or args[args.index('-c') + 1] != 'ROOT/' + target['source']:
            raise ValueError('compiler source argument differs from its bound target')
        digests += [target.get('object_sha256'), target.get('installed_sha256')]
    if any(not isinstance(d, str) or len(d) != 64 or any(c not in '0123456789abcdef' for c in d) for d in digests):
        raise ValueError('missing compiler/object/binary SHA256 evidence')


def verify_row(trial, row, result, log, manifest, build):
    validate_stored_build(build)
    if row['build_profile_before'] != build or row['build_profile_after'] != build:
        raise ValueError('build profile changed within a trial')
    errors = build_profile_errors(row['build_profile_after'], build, manifest)
    if errors:
        raise ValueError(str(errors))
    verify_observation(trial, row, result, log, trial['single_copy'], callback_reader=measured_callbacks)


def verify(study):
    snapshot = read_json(study / 'study_manifest.json')
    rows, measured = (read_json(study / name) for name in ('measurements.json', 'summary.json'))
    protocol, build = snapshot['protocol'], snapshot['build_profile']
    trials = matrix(protocol)
    if (snapshot['development_subset'] is not False or snapshot['matrix'] != trials or len(trials) != 12 or
            len(rows) != 12 or protocol['single_copy_modes'] != [False, True] or
            protocol['metric_cache_capacity'] != 0 or protocol['parity_stride'] != 256):
        raise ValueError('not the complete frozen twelve-attempt matrix')
    if measured.get('dataset_valid') is not True or summarize(rows, protocol) != measured:
        raise ValueError('summary invalid or differs from observations')
    if {p.name for p in study.glob('trial_*') if p.is_dir()} != {f'trial_{i:03d}' for i in range(1, 13)}:
        raise ValueError('capture inventory differs')
    expected_sources = set(snapshot['source_sha256']) - STUDY_ONLY
    if (len(snapshot['source_sha256']) != 30 or len(expected_sources) != 26 or
            not STUDY_ONLY <= set(snapshot['source_sha256']) or
            'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_robot_state.hpp' not in expected_sources):
        raise ValueError('frozen single-copy source inventory differs')
    validate_stored_build(build)
    commit = snapshot['source_commit']
    blobs, bindings, fingerprints, runtime = {}, [], {}, None

    def bind(manifest, attempt):
        if manifest['source_commit'] != commit or manifest.get('dirty_source', False):
            raise ValueError(f'{attempt}: runtime source or cleanliness differs')
        for name, expected in manifest['source_sha256'].items():
            if name not in blobs:
                blobs[name] = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
            if hashlib.sha256(blobs[name]).hexdigest() != expected:
                raise ValueError(f'{attempt}: source hash differs: {name}')
            bindings.append(dict(attempt=attempt, path=name, commit=commit, sha256=expected))

    bind(snapshot, 'study_manifest')
    if (hashlib.sha256(blobs[PROTOCOL_PATH]).hexdigest() != snapshot['protocol_sha256'] or
            json.loads(blobs[PROTOCOL_PATH]) != protocol):
        raise ValueError('protocol differs from immutable Git content')
    for index, (trial, row) in enumerate(zip(trials, rows), 1):
        name = f'trial_{index:03d}'
        if (type(row['trial']) is not int or type(row['seed']) is not int or
                type(row['single_copy']) is not bool or
                (row['trial'], row['task_id'], row['seed'], row['single_copy'], row['capture_directory']) !=
                (index, trial['task']['id'], trial['seed'], trial['single_copy'], name)):
            raise ValueError(f'{name}: row identity differs')
        directory = study / name
        manifest, result = (read_json(directory / p) for p in ('manifest.json', 'result.json'))
        errors = binding_errors(trial, manifest, result, snapshot, protocol, expected_sources=expected_sources)
        settings = [f'conditioning_single_copy:={str(trial["single_copy"]).lower()}', 'conditioning_cache_capacity:=0']
        if errors or any(manifest['command'].count(s) != 1 for s in settings):
            raise ValueError(f'{name}: settings/source binding differs: {errors}')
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
            raise ValueError(f'{name}: collision model sidecar differs')
        if type(row['worker_exit']) is not int or row['worker_exit'] not in (0, 1) or row['worker_timeout'] is not False:
            raise ValueError(f'{name}: worker fault')
        verify_row(trial, row, result, (directory / 'launch.log').read_text(), manifest, build)
        clearance = result['task_result'].get('minimum_clearance_m')
        quality = (row['plan_passed'] and type(clearance) in (int, float) and math.isfinite(clearance) and
                   clearance >= protocol['minimum_quality_clearance_m']) if trial['task']['scene_profile'] == 'barrier' else None
        if row['quality_clearance_passed'] is not quality:
            raise ValueError(f'{name}: clearance quality differs')
        owner = read_json(directory / 'launch_owner.json')
        if owner.get('exited') is not True or not owner.get('start_ticks'):
            raise ValueError(f'{name}: launch termination evidence missing')
        worker = json.loads((study / f'worker_{index:03d}.log').read_text().strip().splitlines()[-1])
        if worker.get('passed') != result['passed'] or worker.get('errors') != result['errors']:
            raise ValueError(f'{name}: worker output differs')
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
            text = (json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
                    if source.suffix == '.json' else '\n'.join(line.rstrip() for line in text.splitlines()) + '\n')
            destination.write_text(text)
        else:
            shutil.copyfile(source, destination)
    callback_rows = [dict(trial=r['trial'], task_id=r['task_id'], seed=r['seed'], single_copy=r['single_copy'],
                          task_plan_passed=r['plan_passed'], **call) for r in rows for call in r['callbacks']]
    with (args.output / 'callback_measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(callback_rows[0]))
        writer.writeheader()
        writer.writerows(callback_rows)
    metadata = dict(schema_version=1, source_commit=snapshot['source_commit'], completed_trials=len(rows),
                    audited_plans=sum(r['plan_passed'] for r in rows), typed_pipeline_reports=len(callback_rows),
                    source_bindings_verified=len(bindings), dataset_valid=measured['dataset_valid'],
                    descriptive_diagnostic_target_met=measured['descriptive_diagnostic_target_met'],
                    physical_execution_verified=False, stable_acceptance_completed=False,
                    general_performance_improvement_demonstrated=False, original_sha256=original,
                    normalization='machine-root redaction; JSON formatting; log trailing whitespace stripped; all numeric measurements and failures unchanged')
    (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps({key: value for key, value in metadata.items() if key != 'original_sha256'}))


if __name__ == '__main__':
    main()
