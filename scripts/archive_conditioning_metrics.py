#!/usr/bin/env python3
"""Preserve common-metric development checks and all earlier obstacle failures."""

import csv
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
COMMIT = '41dc4817d427e8ba62981a673e0ef5a4bbc1723c'
OUTPUT = ROOT / 'artifacts/baselines/m2_conditioning_metrics_20261001'
ATTEMPTS = {
    'exploratory_barrier_objective_3s': 'conditioning_barrier_dev01_20261001',
    'exploratory_barrier_upstream_3s': 'conditioning_barrier_upstream_dev01_20261001',
    'exploratory_barrier_upstream_10s': 'conditioning_barrier_upstream_dev02_20261001',
    'exploratory_barrier_upstream_range_5s': 'conditioning_barrier_range_upstream_dev01_20261001',
    'exploratory_single_upstream_1s': 'conditioning_metrics_upstream_dev01_20261001',
    'upstream': 'conditioning_metrics_frozen_multi_upstream_20261001',
    'control': 'conditioning_metrics_frozen_multi_control_20261001',
    'objective': 'conditioning_metrics_frozen_multi_objective_20261001',
}
METRICS = (
    'conditioning_min_sigma_m_per_rad', 'conditioning_max_condition',
    'conditioning_min_joint_margin', 'conditioning_joint_path_length_l2_rad',
    'conditioning_integrated_cost', 'conditioning_max_joint_step_rad',
    'integrated_squared_acceleration_rad2_s3', 'planned_execution_duration_s',
)


def scrub(text):
    return text.replace(str(ROOT), '<REPO>').replace(ROOT.as_posix(), '<REPO>').replace(str(Path.home()), '<HOME>')


def main():
    if OUTPUT.exists():
        raise RuntimeError('archive already exists; do not overwrite evidence')
    rows, bindings, originals, paired_models, paired_installed = [], [], {}, [], []
    for attempt, directory in ATTEMPTS.items():
        source = ROOT / 'artifacts/runs' / directory
        manifest = json.loads((source / 'manifest.json').read_text())
        result = json.loads((source / 'result.json').read_text())
        task = result['task_result']
        frozen = not attempt.startswith('exploratory')
        if frozen:
            if manifest['source_commit'] != COMMIT or manifest['dirty_source'] or not result['passed']:
                raise RuntimeError(f'{attempt}: missing frozen, successful development check')
            for path, expected in manifest['source_sha256'].items():
                blob = subprocess.check_output(['git', 'show', f'{COMMIT}:{path}'], cwd=ROOT)
                actual = hashlib.sha256(blob).hexdigest()
                if actual != expected:
                    raise RuntimeError(f'{attempt}: source binding mismatch: {path}')
                bindings.append(dict(attempt=attempt, path=path, commit=COMMIT, sha256=actual))
            model = result['model_inputs']
            paired_models.append((model['collision_urdf_sha256'], model['collision_mesh_files']))
            paired_installed.append(manifest['installed_sha256'])
            required = ['ompl_seed:=42', 'task_profile:=multistage', 'scene_profile:=none',
                        'planner_range:=0.0', 'planner_timeout_s:=1.0', 'task_timeout_s:=8.0',
                        'planner_id:=RRTstarkConfigDefault']
            if any(setting not in manifest['command'] for setting in required):
                raise RuntimeError(f'{attempt}: paired settings differ')
        rows.append(dict(attempt=attempt, frozen=frozen, mode=manifest['mode'], passed=result['passed'],
                         task_state=task.get('final_state'), task_profile=task.get('task_profile'),
                         scene_profile=task.get('scene_profile'), source_commit=manifest['source_commit'],
                         dirty_source=manifest['dirty_source'], reason=task.get('reason'),
                         planner_interface_wall_time_s=task.get('planner_interface_wall_time_s'),
                         planner_interface_call_success=task.get('planner_interface_call_success'),
                         **{key: task.get(key) for key in METRICS},
                         errors=result['errors']))
        originals[attempt] = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                              for path in source.iterdir() if path.is_file()}
    if any(model != paired_models[0] for model in paired_models[1:]):
        raise RuntimeError('paired collision models/meshes differ')
    if any(installed != paired_installed[0] for installed in paired_installed[1:]):
        raise RuntimeError('paired installed binaries/interfaces differ')
    OUTPUT.mkdir(parents=True)
    for attempt, directory in ATTEMPTS.items():
        destination = OUTPUT / attempt
        destination.mkdir()
        for path in (ROOT / 'artifacts/runs' / directory).iterdir():
            if path.is_file() and path.suffix in ('.json', '.log'):
                text = scrub(path.read_text())
                if path.suffix == '.json':
                    text = json.dumps(json.loads(text), indent=2, sort_keys=True, allow_nan=False) + '\n'
                else:
                    text = '\n'.join(line.rstrip() for line in text.splitlines()) + '\n'
                (destination / path.name).write_text(text)
    summary = dict(schema_version=1, source_commit=COMMIT,
                   scope='three-mode, three-stage measurement development check; not statistical ablation',
                   frozen_checks=3, frozen_checks_passed=3, exploratory_checks=5, exploratory_failures=4,
                   physical_execution_verified=False, formal_algorithm_gate_completed=False,
                   performance_improvement_demonstrated=False, attempts=rows,
                   source_bindings_verified=len(bindings), original_file_sha256=originals,
                   normalization='JSON formatting, machine-root redaction, log trailing whitespace stripped',
                   note='Earlier two 3s logs classify deliberate task exit 1 as lifecycle failure; '
                        'classification repaired later without changing their failed task outcomes. '
                        'Dirty-source exploration is not pooled with frozen checks. '
                        'Obstacle transfer remains failed; no improvement is claimed.')
    (OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2, sort_keys=True, allow_nan=False) + '\n')
    (OUTPUT / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    with (OUTPUT / 'measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value) if isinstance(value, list) else
                             '\n'.join(line.rstrip() for line in value.split('\n')) if key == 'reason' and isinstance(value, str)
                             else value for key, value in row.items()})
    print(json.dumps(dict(archive=OUTPUT.relative_to(ROOT).as_posix(), bindings=len(bindings), checks=3)))


if __name__ == '__main__':
    main()
