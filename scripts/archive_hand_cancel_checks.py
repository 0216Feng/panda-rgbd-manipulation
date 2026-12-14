#!/usr/bin/env python3
"""Archive separate owned-cancellation attempts without promoting task failures."""
import argparse
import ast
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from types import ModuleType

from archive_shared_grasp_checks import ROOT, read, digest, bind_source, extract_result, model_input_errors
from archive_conditioning_single_copy import validate_stored_build
from panda_manipulation.shared_grasp_candidates import native_readback_errors
from archive_conditioning_metrics import scrub
from check_ros_graph_smoke import shutdown_report
import run_gazebo_physics_benchmark as physics


def frozen_checker(commit, manifest, load_blob, native=False):
    # Only replay this repository's hash-bound Git source, never uploaded code.
    prefix = '_panda_owned_cancel_frozen_' + commit
    package = ModuleType(prefix)
    package.__path__ = []
    names = [prefix]
    sys.modules[prefix] = package
    try:
        modules = ('hand_cancellation', 'home_feedback', 'shared_hand_execution', 'hand_stop_feedback')
        for name in modules + (('native_hand_cancel',) if native else ()):
            path = 'src/panda_manipulation/panda_manipulation/' + name + '.py'
            source = load_blob(commit, path)
            if digest(source) != manifest['files'][path]:
                raise ValueError('frozen cancellation verifier hash differs')
            module = ModuleType(prefix + '.' + name)
            module.__package__ = prefix
            sys.modules[module.__name__] = module
            names.append(module.__name__)
            exec(compile(source, f'{commit}:{path}', 'exec'), module.__dict__)
        if native:
            return sys.modules[prefix + '.native_hand_cancel'].capture_errors, None
        feedback = sys.modules[prefix + '.hand_stop_feedback']
        path = 'scripts/run_shared_hand_cancel_smoke.py'
        source = load_blob(commit, path)
        if digest(source) != manifest['files'][path]:
            raise ValueError('frozen cancellation capture verifier hash differs')
        tree = ast.parse(source)
        selected = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name in ('verify_capture', 'extract_stop')]
        if len(selected) != 2:
            raise ValueError('frozen cancellation capture verifier incomplete')
        scope = dict(json=json, probe_errors=feedback.probe_errors, stop_errors=feedback.stop_errors)
        exec(compile(ast.Module(body=selected, type_ignores=[]), f'{commit}:{path}', 'exec'), scope)
        return scope['verify_capture'], scope['extract_stop']
    finally:
        for name in reversed(names):
            sys.modules.pop(name, None)


def native_install_binding_valid(target, name):
    digest = target.get('build_binary_sha256')
    if (not isinstance(digest, str) or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest)
            or target.get('normalized_build_sha256') != target['installed_sha256']):
        return False
    mode = target.get('build_install_normalization')
    if mode == 'cmake_rpath_remove_v1':
        return 'build_symlink_target' not in target
    return (mode == 'resolved_build_symlink_v1' and digest == target['installed_sha256']
            and target.get('build_symlink_target') == f'build/panda_manipulation_cpp/{name}')


def verify_native_attempt(directory, config, manifest, stored, load_blob):
    expected = dict(scope='development smoke, not formal acceptance', timeout_s=180.,
                    native_services=True, require_clean_shutdown=True, observe_home_feedback=False,
                    debug_move_group=False, grasp_candidate_policy='shared_palm_v1',
                    gripper_command_policy='shared_hand_goals_v1', gripper_execution_policy='shared_hand_execution_v1',
                    probe_hand_cancellation=True, expected_task_state='FAILED', task_failure_promoted=False,
                    probe_trigger=dict(trigger='measured_motion_v1', minimum_motion_m=.0005,
                                       wall_wait_s=2., sample_period_s=.02))
    if (any(config.get(k) != v or type(config.get(k)) is not type(v) for k, v in expected.items())
            or config['source_sha256'] != manifest['sha256']
            or digest((directory / 'world.sdf').read_bytes()) != config['world_sha256']
            or stored.get('scope') != 'single native development cancellation probe, not formal fault acceptance'
            or stored.get('task_failure_promoted') is not False
            or stored.get('formal_fault_acceptance_completed') is not False):
        raise ValueError('native cancellation scope, world or source configuration differs')
    checker, _ = frozen_checker(config['source_commit'], manifest, load_blob, native=True)
    text = (directory / 'launch.log').read_text(encoding='utf-8')
    native, stop, physical = stored['native_result'], stored['independent_stop_feedback'], stored['physical_validation']
    if extract_result(text) != native:
        raise ValueError('native cancellation terminal differs from raw log')
    if read(directory / 'hand_stop_feedback.json') != stop:
        raise ValueError('native independent stop differs from read-only sidecar')
    raw_physics = [v for line in text.splitlines() if (v := physics.parse_validation(line)) is not None]
    if len(raw_physics) != 1 or raw_physics[0] != physical:
        raise ValueError('native physical failure differs from validator log')
    errors = checker(native, stop, physical)
    if native.get('gripper_execution_policy') != config['gripper_execution_policy']:
        errors.append('native hand execution configuration differs from runtime')
    errors.extend(native_readback_errors(native))
    errors.extend(model_input_errors(native, read(directory / 'model_inputs.json')))
    trace = read(directory / 'physical_trace.json')
    if not isinstance(trace, list) or any(not isinstance(s, dict) or
            any(not isinstance(s.get(k), list) or len(s[k]) != count or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in s[k])
                for k, count in (('position', 3), ('orientation', 4))) for s in trace):
        raise ValueError('native physical trace malformed')
    if type(stored.get('invalid_physical_feedback')) is not bool:
        raise ValueError('native invalid physical feedback flag missing')
    if stored['invalid_physical_feedback']:
        errors.append('nonfinite physical feedback observed')
    cleanup, health = read(directory / 'cleanup.json'), read(directory / 'shutdown_health.json')
    recomputed = shutdown_report(text, cleanup['graceful_launch_exit'])
    server = cleanup['gazebo_stop_service']
    recomputed['gazebo_stop_acknowledged'] = server['acknowledged']
    recomputed['verified'] = bool(recomputed['verified'] and server['acknowledged']
        and server['clean_exit_observed'] and cleanup['residual_owned_group'] is False)
    if health != recomputed or stored['shutdown_health_verified'] is not health['verified']:
        raise ValueError('native cancellation shutdown differs from raw evidence')
    if not health['verified']:
        errors.append('complete launch shutdown health was not verified')
    before, after = config['build_profile_before'], stored['build_profile_after']
    validate_stored_build(before, target_names=('mtc_manipulation_smoke',))
    validate_stored_build(after, target_names=('mtc_manipulation_smoke',))
    for profile in (before, after):
        target = profile['targets']['mtc_manipulation_smoke']
        if ('build_binary_sha256' in target and not native_install_binding_valid(target, 'mtc_manipulation_smoke')
                or stored['final_state'] == 'SUCCESS' and 'build_binary_sha256' not in target):
            raise ValueError('native passing cancellation lacks matching build/installed executables')
    if before != after:
        errors.append('native compiler/object/installed binary profile changed during capture')
    if (stored['errors'] != errors or stored['final_state'] != ('FAILED' if errors else 'SUCCESS')
            or stored['physical_execution_state'] != 'FAILED'
            or stored['build_profile_unchanged'] is not (before == after)):
        raise ValueError('native cancellation or task failure was reclassified')
    return dict(attempt=directory.name, framework='native', source_commit=config['source_commit'],
                probe_state=stored['final_state'], errors=errors, task_state=native['final_state'],
                physical_trial_state=physical['final_state'], independent_stop_state=stop['final_state'],
                strict_shutdown_verified=health['verified'], cancellation=native.get('controller_cancellations', []),
                stop_sample_count=len(stop.get('samples', [])))


def verify_attempt(directory, load_blob):
    config, manifest, stored = (read(directory / name) for name in
                               ('experiment_config.json', 'source_manifest.json', 'result.json'))
    bindings = bind_source(manifest, config['source_commit'], load_blob)
    if 'native_result' in stored:
        return verify_native_attempt(directory, config, manifest, stored, load_blob), bindings
    expected = dict(scope='single development cancellation probe, not formal fault acceptance',
                    timeout_s=180, planner='RRTConnectkConfigDefault',
                    grasp_candidate_policy='shared_palm_v1', gripper_command_policy='shared_hand_goals_v1',
                    gripper_execution_policy='shared_hand_execution_v1',
                    ack_wait_s=5., terminal_wait_s=5., stop_window_s=1., maximum_stop_window_s=2.,
                    hold_after_result_s=2., require_clean_shutdown=True, gazebo_server_backend='native',
                    expected_pipeline_state='FAILED', task_failure_promoted=False)
    if 'probe_trigger' in config:
        expected['probe_trigger'] = dict(trigger='measured_motion_v1', minimum_motion_m=.0005,
                                        wall_wait_s=2., sample_period_s=.02)
    else:
        expected['probe_wall_delay_s'] = .2
    if (any(config.get(k) != v or type(config.get(k)) is not type(v) for k, v in expected.items())
            or config['source_sha256'] != manifest['sha256']
            or digest((directory / 'world.sdf').read_bytes()) != config['world_sha256']
            or stored['scope'] != config['scope'] or stored['task_failure_promoted'] is not False
            or stored['formal_fault_acceptance_completed'] is not False):
        raise ValueError('cancellation scope, world or source configuration differs')
    checker, extract_stop = frozen_checker(config['source_commit'], manifest, load_blob)
    text = (directory / 'trial_001.log').read_text(encoding='utf-8')
    terminals = [s for line in text.splitlines() if (s := physics.parse_pipeline_status(line))
                 and s.get('final_state') in ('SUCCESS', 'FAILED')]
    if len(terminals) != 1 or terminals[0] != stored['pipeline_result']:
        raise ValueError('cancellation pipeline terminal differs from raw log')
    if extract_stop(text) != stored['independent_stop_feedback']:
        raise ValueError('independent stop feedback differs from raw log')
    row = stored['physical_row']
    cleanup, health = read(directory / 'cleanup.json'), read(directory / 'shutdown_health.json')
    recomputed = shutdown_report(text, cleanup['graceful_launch_exit'])
    stop = cleanup['gazebo_stop_service']
    recomputed['gazebo_stop_acknowledged'] = stop['acknowledged']
    recomputed['verified'] = bool(recomputed['verified'] and stop['acknowledged']
        and stop['clean_exit_observed'] and cleanup['residual_owned_group'] is False
        and cleanup['log_drain_completed'] and not cleanup['log_drain_errors'])
    if (health != recomputed or row['lifecycle'] != dict(cleanup=cleanup, shutdown_health=health,
                                                       strict_shutdown_verified=health['verified'])):
        raise ValueError('cancellation shutdown differs from original log/sidecars')
    errors = checker(stored['pipeline_result'], stored['independent_stop_feedback'], row)
    if errors != stored['errors'] or stored['final_state'] != ('FAILED' if errors else 'SUCCESS'):
        raise ValueError('cancellation outcome was reclassified')
    raw_physics = [v for line in text.splitlines() if (v := physics.parse_validation(line)) is not None]
    if len(raw_physics) != 1 or any(raw_physics[0].get(k) != row.get(k) for k in ('final_state', 'pipeline_state', 'reason')):
        raise ValueError('original physical failure differs from validator log')
    canceled = stored['pipeline_result'].get('shared_hand_cancellations', [])
    return dict(attempt=directory.name, source_commit=config['source_commit'], probe_state=stored['final_state'],
                errors=errors, task_state=stored['pipeline_result']['final_state'], physical_trial_state=row['final_state'],
                independent_stop_state=stored['independent_stop_feedback'].get('final_state'),
                strict_shutdown_verified=health['verified'], cancellation=canceled,
                stop_sample_count=len(stored['independent_stop_feedback'].get('samples', []))), bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if (len({p.name for p in args.capture}) != len(args.capture)
            or args.output is not None and (args.output.exists()
               or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'))):
        parser.error('choose distinct captures and a new artifacts/baselines archive')
    blobs = {}
    def load_blob(commit, path):
        key = (commit, path)
        if key not in blobs:
            blobs[key] = subprocess.check_output(['git', 'show', f'{commit}:{path}'], cwd=ROOT, timeout=20)
        return blobs[key]
    rows, bindings, originals = [], [], {}
    for directory in args.capture:
        row, bound = verify_attempt(directory, load_blob)
        rows.append(row)
        bindings.extend(dict(attempt=directory.name, **b) for b in bound)
    if args.output is not None:
        for directory in args.capture:
            for source in directory.iterdir():
                if not source.is_file():
                    continue
                name = directory.name + '/' + source.name
                originals[name] = digest(source.read_bytes())
                destination = args.output / 'capture' / name
                destination.parent.mkdir(parents=True, exist_ok=True)
                if source.suffix in ('.json', '.log'):
                    text = scrub(source.read_text())
                    text = (json.dumps(json.loads(text), sort_keys=True, indent=2, allow_nan=False) + '\n'
                            if source.suffix == '.json' else '\n'.join(s.rstrip() for s in text.splitlines()) + '\n')
                    destination.write_text(text, encoding='utf-8')
                else:
                    shutil.copyfile(source, destination)
    metadata = dict(schema_version=1, scope='separate development cancellation probes, not a formal fault cohort',
                    attempts=rows, source_bindings_verified=len(bindings), frozen_verifier_replayed=True,
                    task_failures_promoted=False, stable_acceptance_completed=False)
    if args.output is not None:
        metadata.update(original_sha256=originals,
                        normalization='machine roots redacted; JSON formatted; trailing log whitespace removed; outcomes unchanged')
        for name, value in (('archive_manifest.json', metadata), ('source_bindings.json', bindings)):
            (args.output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps(dict(attempts=[dict(attempt=r['attempt'], probe_state=r['probe_state'], task_state=r['task_state'])
                                  for r in rows], source_bindings_verified=len(bindings))))


if __name__ == '__main__':
    main()
