#!/usr/bin/env python3
"""Retain fixture preflights and the incomplete development capture unchanged."""

import hashlib
import json
from pathlib import Path
import subprocess

from archive_conditioning_metrics import scrub


ROOT = Path(__file__).resolve().parents[1]
COMMIT = '5c578e8ee89340f110a7c3637321f75a9db101fe'
OUTPUT = ROOT / 'artifacts/baselines/m2_conditioning_protocol_20261001'
INPUTS = {
    'exploratory_wide': ROOT / 'artifacts/runs/conditioning_fixture_wide_preflight_20261001',
    'exploratory_mirrored': ROOT / 'artifacts/runs/conditioning_fixture_mirrored_preflight_20261001',
    'capture_subset': ROOT / 'artifacts/runs/conditioning_ablation_v1_capture_smoke_20261001',
}


def verify_sources(manifest, attempt):
    bindings = []
    if manifest['source_commit'] != COMMIT or manifest.get('dirty_source', False):
        raise RuntimeError(f'{attempt}: source is not the frozen development commit')
    for name, expected in manifest['source_sha256'].items():
        blob = subprocess.check_output(['git', 'show', f'{COMMIT}:{name}'], cwd=ROOT, timeout=20)
        if hashlib.sha256(blob).hexdigest() != expected:
            raise RuntimeError(f'{attempt}: source mismatch: {name}')
        bindings.append(dict(attempt=attempt, path=name, commit=COMMIT, sha256=expected))
    return bindings


def main():
    if OUTPUT.exists():
        raise RuntimeError('archive exists; preserve earlier evidence')
    study = json.loads((INPUTS['capture_subset'] / 'study_manifest.json').read_text())
    summary = json.loads((INPUTS['capture_subset'] / 'summary.json').read_text())
    if not study['development_subset'] or summary['complete'] or summary['dataset_valid'] or any(
        summary[key] != expected for key, expected in {
            'expected_trials': 90, 'completed_trials': 6, 'audited_plan_successes': 6,
            'evidence_faults': 0, 'worker_timeouts': 0, 'native_faults': 0,
        }.items()
    ):
        raise RuntimeError('development subset has unexpected scope/outcomes')
    bindings = verify_sources(study, 'study_manifest')
    for directory in sorted(INPUTS['capture_subset'].glob('trial_*')):
        manifest = json.loads((directory / 'manifest.json').read_text())
        result = json.loads((directory / 'result.json').read_text())
        if not result['passed'] or manifest['dirty_source']:
            raise RuntimeError(f'{directory.name}: capture check is not clean-source positive')
        owner = json.loads((directory / 'launch_owner.json').read_text())
        if owner['exited'] is not True or not owner['start_ticks']:
            raise RuntimeError(f'{directory.name}: launch ownership did not record termination')
        bindings.extend(verify_sources(manifest, directory.name))
    for name in ('exploratory_wide', 'exploratory_mirrored'):
        manifest = json.loads((INPUTS[name] / 'manifest.json').read_text())
        result = json.loads((INPUTS[name] / 'result.json').read_text())
        if not manifest['dirty_source'] or not result['passed']:
            raise RuntimeError(f'{name}: expected a separate dirty-source feasibility preflight')
    originals = {}
    for name, directory in INPUTS.items():
        originals[name] = {p.relative_to(directory).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in directory.rglob('*') if p.is_file()}
    OUTPUT.mkdir(parents=True)
    for name, directory in INPUTS.items():
        for source in directory.rglob('*'):
            if source.is_file() and source.suffix in ('.json', '.log', '.csv'):
                destination = OUTPUT / name / source.relative_to(directory)
                destination.parent.mkdir(parents=True, exist_ok=True)
                text = scrub(source.read_text())
                if source.suffix == '.json':
                    text = json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
                elif source.suffix == '.log':
                    text = '\n'.join(line.rstrip() for line in text.splitlines()) + '\n'
                destination.write_text(text)
    metadata = dict(schema_version=1, source_commit=COMMIT, frozen_capture_checks=6,
                    frozen_capture_successes=6, separate_dirty_source_feasibility_checks=2,
                    source_bindings_verified=len(bindings), full_matrix_completed=False,
                    physical_execution_verified=False, stable_acceptance_completed=False,
                    original_sha256=originals,
                    normalization='machine-root redaction, JSON formatting, log trailing whitespace stripped; CSV data preserved',
                    note='This is an incomplete development subset; no descriptive target passed. '
                         'Reporting supplements after this source do not relabel or pool these native results.')
    (OUTPUT / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, sort_keys=True) + '\n')
    (OUTPUT / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps(dict(archive=OUTPUT.relative_to(ROOT).as_posix(), bindings=len(bindings))))


if __name__ == '__main__':
    main()
