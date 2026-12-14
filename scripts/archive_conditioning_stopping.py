#!/usr/bin/env python3
"""Archive exact/approximate goal diagnostics and paired PRM stopping checks."""

import csv
import hashlib
import json
from pathlib import Path
import subprocess

from archive_conditioning_metrics import METRICS, scrub


ROOT = Path(__file__).resolve().parents[1]
COMMIT = '18393b135704dd5755b36f3b6ff751e6c26fb48b'
OUTPUT = ROOT / 'artifacts/baselines/m2_conditioning_stopping_20261001'
ATTEMPTS = {
    'exploratory_rrtstar_debug': 'conditioning_barrier_debug_dev01_20261001',
    'exploratory_rrtconnect_debug': 'conditioning_barrier_rrtconnect_debug_dev01_20261001',
    'exploratory_rrtstar_goal_bias': 'conditioning_barrier_goalbias_debug_dev01_20261001',
    'exploratory_rrtstar_goal_bias_range': 'conditioning_barrier_goalbias_range_debug_dev01_20261001',
    'exploratory_rrtstar_solution': 'conditioning_barrier_solution_debug_dev01_20261001',
    'exploratory_prm_default_stopping': 'conditioning_barrier_prm_dev01_20261001',
    'prm_upstream': 'conditioning_stopping_frozen_prm_upstream_20261001',
    'prm_control': 'conditioning_stopping_frozen_prm_control_20261001',
    'prm_objective': 'conditioning_stopping_frozen_prm_objective_20261001',
    'rrtstar_none': 'conditioning_stopping_frozen_rrtstar_none_20261001',
    'reject': 'conditioning_stopping_frozen_reject_20261001',
    'rrtstar_failure': 'conditioning_stopping_frozen_rrtstar_failure_20261001',
}


def main():
    if OUTPUT.exists():
        raise RuntimeError('archive already exists; preserve it unchanged')
    rows, bindings, originals, paired_inputs = [], [], {}, []
    for attempt, directory in ATTEMPTS.items():
        source = ROOT / 'artifacts/runs' / directory
        manifest = json.loads((source / 'manifest.json').read_text())
        result = json.loads((source / 'result.json').read_text())
        task = result['task_result']
        frozen = not attempt.startswith('exploratory')
        if frozen:
            if manifest['source_commit'] != COMMIT or manifest['dirty_source']:
                raise RuntimeError(f'{attempt}: source was not frozen')
            if result['passed'] != (attempt != 'rrtstar_failure'):
                raise RuntimeError(f'{attempt}: unexpected development outcome')
            for path, expected in manifest['source_sha256'].items():
                blob = subprocess.check_output(['git', 'show', f'{COMMIT}:{path}'], cwd=ROOT)
                actual = hashlib.sha256(blob).hexdigest()
                if actual != expected:
                    raise RuntimeError(f'{attempt}: source binding mismatch: {path}')
                bindings.append(dict(attempt=attempt, path=path, commit=COMMIT, sha256=actual))
            if attempt.startswith('prm_'):
                required = ['planner_id:=PRMkConfigDefault', 'ompl_seed:=42',
                            'task_profile:=multistage', 'scene_profile:=barrier',
                            'planner_range:=0.0', 'planner_goal_bias:=-1.0',
                            'planner_log_level:=info', 'planner_objective:=path_length',
                            'planner_timeout_s:=3.0', 'task_timeout_s:=14.0']
                if any(setting not in manifest['command'] for setting in required):
                    raise RuntimeError(f'{attempt}: paired settings mismatch')
                model = result['model_inputs']
                paired_inputs.append(dict(collision_urdf=model['collision_urdf_sha256'],
                                          meshes=model['collision_mesh_files'],
                                          installed=manifest['installed_sha256'],
                                          barrier=task['barrier_position'],
                                          waypoints=task['waypoint_end_effector_positions'],
                                          stages=task['stage_names']))
            if attempt == 'rrtstar_failure':
                if task['final_state'] != 'FAILED' or not any(
                    r['approximate_solution'] and r['solution_difference'] > 0 for r in result['reports']
                ) or any('native lifecycle error' in error for error in result['errors']):
                    raise RuntimeError('RRTstar failure did not retain genuine approximate-solution evidence')
        timings = task.get('planner_interface_wall_time_s', [])
        rows.append(dict(attempt=attempt, frozen=frozen, mode=manifest['mode'], passed=result['passed'],
                         planner_id=task.get('planner_id'), task_state=task.get('final_state'),
                         scene_profile=task.get('scene_profile'), dirty_source=manifest['dirty_source'],
                         source_commit=manifest['source_commit'], reason=task.get('reason'), errors=result['errors'],
                         planner_interface_wall_time_s=timings,
                         planner_interface_total_s=sum(timings),
                         minimum_clearance_m=task.get('minimum_clearance_m'),
                         reports=result['reports'], **{key: task.get(key) for key in METRICS}))
        originals[attempt] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in source.iterdir() if p.is_file()}
    if len(paired_inputs) != 3 or any(item != paired_inputs[0] for item in paired_inputs[1:]):
        raise RuntimeError('paired geometry, task or installed inputs differ')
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
                   scope='development goal diagnostics and one-seed paired PRM stopping configuration',
                   frozen_checks=6, frozen_contract_passes=5, frozen_positive_plans=4,
                   frozen_expected_rejections=1, frozen_positive_failures=1,
                   exploratory_checks=6, exploratory_failures=4,
                   source_bindings_verified=len(bindings), original_file_sha256=originals,
                   physical_execution_verified=False, formal_algorithm_gate_completed=False,
                   general_performance_improvement_demonstrated=False,
                   normalization='JSON formatting, machine-root redaction, log trailing whitespace stripped; '
                                 'derived CSV reason cells strip line-ending whitespace only',
                   attempts=rows,
                   note='Default PRM first-feasible exploration is not pooled with zero-threshold paired checks. '
                        'RRTstar obstacle failure remains a positive-contract failure, not a passing negative control. '
                        'No collision/tolerance/obstacle relaxation or hidden planner fallback was used.')
    (OUTPUT / 'summary.json').write_text(json.dumps(summary, indent=2, sort_keys=True, allow_nan=False) + '\n')
    (OUTPUT / 'source_bindings.json').write_text(json.dumps(bindings, indent=2, sort_keys=True) + '\n')
    with (OUTPUT / 'measurements.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value) if isinstance(value, list) else
                             '\n'.join(line.rstrip() for line in value.split('\n')) if key == 'reason' and isinstance(value, str)
                             else value for key, value in row.items()})
    print(json.dumps(dict(archive=OUTPUT.relative_to(ROOT).as_posix(), bindings=len(bindings), frozen_checks=6)))


if __name__ == '__main__':
    main()
