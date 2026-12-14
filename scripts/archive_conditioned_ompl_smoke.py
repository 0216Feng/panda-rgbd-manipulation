#!/usr/bin/env python3
"""Archive the fixed development smoke, preserving failed exploratory attempts."""

import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
COMMIT = 'fdabb292feb4e9cea68ed6a5ad7e65f5260750e6'
OUTPUT = ROOT / 'artifacts/baselines/m2_conditioned_ompl_20261001'
ATTEMPTS = {
    'exploratory_01': 'conditioning_objective_dev01_20261001',
    'exploratory_02': 'conditioning_objective_dev02_20261001',
    'exploratory_03': 'conditioning_objective_dev03_20261001',
    'upstream': 'conditioning_frozen_upstream_20261001',
    'control': 'conditioning_frozen_control_20261001',
    'objective': 'conditioning_frozen_objective_20261001',
    'reject': 'conditioning_frozen_reject_20261001',
}


def scrub(text):
    return (text.replace(str(ROOT), '<REPO>')
            .replace(ROOT.as_posix(), '<REPO>')
            .replace(str(Path.home()), '<HOME>'))


def main():
    if OUTPUT.exists():
        raise RuntimeError('archive already exists; preserve it unchanged')
    summaries = []
    bindings = []
    originals = {}
    for name, directory in ATTEMPTS.items():
        source = ROOT / 'artifacts/runs' / directory
        manifest = json.loads((source / 'manifest.json').read_text())
        result = json.loads((source / 'result.json').read_text())
        if not name.startswith('exploratory'):
            if manifest['source_commit'] != COMMIT or manifest['dirty_source']:
                raise RuntimeError(f'{name}: runtime source was not frozen')
            if not result['passed']:
                raise RuntimeError(f'{name}: development smoke failed')
            for path, expected in manifest['source_sha256'].items():
                blob = subprocess.check_output(['git', 'show', f'{COMMIT}:{path}'], cwd=ROOT)
                actual = hashlib.sha256(blob).hexdigest()
                if actual != expected:
                    raise RuntimeError(f'{name}: source binding mismatch: {path}')
                bindings.append(dict(attempt=name, path=path, commit=COMMIT, sha256=actual))
        summaries.append(dict(attempt=name, passed=result['passed'], errors=result['errors'],
                              source_commit=manifest['source_commit'], dirty_source=manifest['dirty_source'],
                              reports=result['reports'], task_state=result['task_result'].get('final_state')))
        originals[name] = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                           for path in source.iterdir() if path.is_file()}
    OUTPUT.mkdir(parents=True)
    for name, directory in ATTEMPTS.items():
        destination = OUTPUT / name
        destination.mkdir()
        for path in (ROOT / 'artifacts/runs' / directory).iterdir():
            if not path.is_file() or path.suffix not in ('.json', '.log'):
                continue
            text = scrub(path.read_text())
            if path.suffix == '.json':
                text = json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
            else:
                text = '\n'.join(line.rstrip() for line in text.splitlines()) + '\n'
            (destination / path.name).write_text(text)
    summary = dict(
        schema_version=1, source_commit=COMMIT, scope='fixed joint-space development smoke, not formal ablation',
        frozen_checks=4, frozen_checks_passed=4, positive_planning_checks=3,
        expected_hard_rejection_checks=1, physical_execution_verified=False,
        formal_algorithm_gate_completed=False, attempts=summaries,
        source_bindings_verified=len(bindings), original_file_sha256=originals,
        normalization='JSON formatting; machine-root redaction; log trailing whitespace stripped',
        exploratory_note='Dirty exploratory sources are not accepted as Git-bound comparative evidence. '
                         'Attempt 02 used an older generated report interface while diagnostics changed.',
    )
    (OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2, sort_keys=True) + '\n')
    (OUTPUT / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    print(json.dumps(dict(archive=OUTPUT.relative_to(ROOT).as_posix(), bindings=len(bindings), checks=4)))


if __name__ == '__main__':
    main()
