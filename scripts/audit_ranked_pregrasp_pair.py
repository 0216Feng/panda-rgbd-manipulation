#!/usr/bin/env python3
"""Read-only audit of a fresh-world ordered/ranked Python obstacle pair."""
import argparse
from hashlib import sha256
import json
from math import dist
from pathlib import Path
import re
import subprocess
import sys

from run_fixed_regression import GIT, ROOT, read, verify_source
from run_gazebo_physics_benchmark import PACKAGE_ROOTS, SOURCE_SUFFIXES
from panda_manipulation.computation_budget import result_readback_errors
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.fixed_regression import physical_arithmetic_errors, physical_errors
from panda_manipulation.grasp_selection_bias import FIRST_COMPLETE, first_complete_readback
from panda_manipulation.home_feedback import verify_home_feedback
from panda_manipulation.loaded_transfer_watch import readback_errors as watch_readback_errors
from panda_manipulation.physical_pose_trace import trace_file_errors
from panda_manipulation.planning_world import collision_world_scene
from panda_manipulation.regression_scene import require_task_input
from panda_manipulation.scene_ranked_pregrasp import OBSERVATION, _box
from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY, pregrasp_readback_errors


RANK_FLAG = 'enable_scene_ranked_pregrasp'
MOUNT = ROOT / 'src/panda_manipulation/urdf/panda_gz.urdf.xacro'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def compare_configurations(ordered, ranked):
    changed = {key for key in ordered.keys() | ranked.keys()
               if key not in ordered or key not in ranked
               or json.dumps(ordered[key], sort_keys=True) != json.dumps(ranked[key], sort_keys=True)}
    require(changed == {RANK_FLAG} and ordered.get(RANK_FLAG, False) is False
            and ranked.get(RANK_FLAG) is True, f'pair configuration differs: {sorted(changed)}')


def frozen_benchmark_files(commit):
    roots = [p.relative_to(ROOT).as_posix() for p in PACKAGE_ROOTS]
    tree = subprocess.check_output(GIT + ['ls-tree', '-rz', '--name-only', commit, '--', *roots], cwd=ROOT)
    paths = [Path(name) for name in tree.decode().split('\0') if name]
    return {'scripts/run_gazebo_physics_benchmark.py'} | {
        path.as_posix() for path in paths if '__pycache__' not in path.parts
        and (path.suffix.lower() in SOURCE_SUFFIXES or path.name == 'CMakeLists.txt')}


def audit(root, commit, scene, *, ranked_only=False, input_dir=None):
    require(re.fullmatch(r'[0-9a-f]{40}', commit), 'a full source commit is required')
    require(scene.startswith('obstacle.'), 'the pair requires a registered obstacle scene')
    variant_names = ('ranked',) if ranked_only else ('ordered', 'ranked')
    paths = {name: root / name for name in ('input', *variant_names)}
    if input_dir is not None:paths['input']=input_dir
    configs = {name: read(path / 'experiment_config.json') for name, path in paths.items()}
    world = paths['input'] / 'world.sdf'
    world_sha = sha(world)
    snapshot_path = paths['input'] / 'snapshot.json'
    snapshot = load_snapshot(snapshot_path)
    require_task_input(scene, snapshot, world.read_bytes(), commit)
    if not ranked_only:
        compare_configurations(configs['ordered'], configs['ranked'])
    required_files = frozen_benchmark_files(commit)
    bindings = {}
    for name, path in paths.items():
        manifest = read(path / 'source_manifest.json')
        verify_source(manifest, configs[name], commit, required_files=required_files)
        require(sha(MOUNT) == manifest['files'][MOUNT.relative_to(ROOT).as_posix()],
                f'{name}: local mounting model differs from the frozen source')
        require(sha(path / 'world.sdf') == configs[name]['world_sha256'] == world_sha,
                f'{name}: sampled world differs')
        bindings[name] = dict(source_files=len(manifest['files']), source_sha256=manifest['sha256'],
                              result_sha256=sha(path / 'result.json'), config_sha256=sha(path / 'experiment_config.json'))
    acquisition = read(paths['input'] / 'result.json')
    require(acquisition['final_state'] == 'SUCCESS' and acquisition['strict_shutdown_verified'] is True,
            'input acquisition did not finish cleanly')

    variants = {}
    for name in variant_names:
        path, config = paths[name], configs[name]
        result = read(path / 'result.json')
        task, physical = result['pipeline_result'], result['physical_row']
        success = result['final_state'] == 'SUCCESS'
        code = int((root / (name + '.exit')).read_text())
        require((result['final_state'], code) in (('SUCCESS', 0), ('FAILED', 1)), f'{name}: exit differs')
        require(config['controlled_target_snapshot'] == snapshot
                and task['enable_lazy_pregrasp'] is True and task['grasp_selection_policy'] == FIRST_COMPLETE
                and task.get(RANK_FLAG, False) is (name == 'ranked')
                and task.get('grip_compare_ik_prior') is task.get('grip_compare_prefix') is None,
                f'{name}: task/input or ranking scope differs')
        cleanup = read(path / 'cleanup.json')
        require(result['strict_shutdown_verified'] is True and cleanup['residual_owned_group'] is False
                and result['selected_sensor_runtime']['verified'] is True, f'{name}: runtime/cleanup unverified')
        errors = (pregrasp_readback_errors(task, PREGRASP_PROBE_POLICY)
                  + result_readback_errors(task) + first_complete_readback(task) + watch_readback_errors(task))
        require(not errors, f'{name}: ' + '; '.join(errors))
        receipt = task.get('scene_pregrasp_ranking')
        if receipt:
            event = task['payload_contact_events'][receipt['ready_scene_sequence'] - 1]
            pose, half_sizes = _box(event[OBSERVATION])
            obstacle, = (box for box in collision_world_scene(world, MOUNT)['boxes'] if box['id'] == 'obstacle_block')
            require(dist(list(pose.position.as_dict().values()), obstacle['pose_xyz']) < 1e-6
                    and dist([2*x for x in half_sizes], obstacle['size']) < 1e-6,
                    'ranked obstacle differs from frozen world')
        if success:
            settled = config['explicit_object_placement_goal']['settled_center_world']
            errors = (physical_errors(physical, physical['elapsed_s'])
                      + physical_arithmetic_errors(physical, False, settled)
                      + trace_file_errors(path / 'validator_physical_pose_trace.json'))
            home = verify_home_feedback(physical['home_feedback'], task)
            require(not errors and home['final_state'] == 'SUCCESS' and not result['errors'],
                    f'{name}: physical/Home replay failed: {errors}')
        probes = [call['pregrasp_probe']['candidate_id'] for call in task['numeric_planning_calls']
                  if 'pregrasp_probe' in call]
        stop = task.get('first_complete_suffix_stop') or {}
        variants[name] = dict(state=result['final_state'], exit_code=code, failure_reason=task.get('failure_reason'),
                              candidate=task.get('selected_grasp_candidate_id'), pregrasp_probes=probes,
                              remaining_at_selection_s=stop.get('remaining_s'),
                              computation_s=task['computation_budget']['consumed_s'],
                              elapsed_s=physical.get('elapsed_s'), place_error_m=physical.get('place_error_m'),
                              lift_delta_m=physical.get('lift_delta_m'),
                              home=(physical.get('home_feedback') or {}).get('final_state'), strict_shutdown=True)
    return dict(source_commit=commit, scene=scene, snapshot_id=snapshot['snapshot_id'],
                snapshot_sha256=sha(snapshot_path), world_sha256=world_sha,
                source_bindings=bindings, only_configuration_difference=None if ranked_only else RANK_FLAG,
                variants=variants, formal_qualification_awarded=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--commit', required=True)
    parser.add_argument('--scene', required=True)
    parser.add_argument('--ranked-only', action='store_true', help='audit one ranked trial; no pair comparison')
    args = parser.parse_args()
    try:
        print(json.dumps(audit(args.root, args.commit, args.scene, ranked_only=args.ranked_only), indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, IndexError, ImportError, subprocess.CalledProcessError) as error:
        print(f'REFUSED: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
