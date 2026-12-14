#!/usr/bin/env python3
"""Preserve four source-bound development checks, including the failed graph probe."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

from archive_conditioning_metrics import scrub
from panda_manipulation.shared_grasp_candidates import native_readback_errors, validate_shared_payload
from run_mtc_gazebo_smoke import execution_errors, native_home_errors
from run_mtc_plan_smoke import extract_result, manipulation_result_errors, model_input_errors
from check_ros_graph_smoke import shutdown_report
from panda_manipulation.shared_hand_execution import readback_errors as hand_execution_errors


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = '729e10dd4bf73b3ce27b0c7f8253b7bd8d591d21'
GRAPH_FIX = 'ea6ddcfb02639068e8d50cb3fccc622eb195b3d2'
ATTEMPTS = (
    ('graph_initial', 'shared_palm_graph_20261003', RUNTIME),
    ('plan', 'shared_palm_plan_20261003', RUNTIME),
    ('physics', 'shared_palm_physics_20261003', RUNTIME),
    ('graph_fixed', 'shared_palm_graph_fixed_20261003', GRAPH_FIX),
)


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def digest(data):
    return hashlib.sha256(data).hexdigest()


def bind_source(manifest, commit, load_blob):
    if (manifest.get('source_commit', commit) != commit or
            type(manifest.get('schema_version')) is not int or manifest['schema_version'] != 1):
        raise ValueError('source commit or schema differs')
    combined = hashlib.sha256()
    bindings = []
    for name, expected in sorted(manifest['files'].items()):
        if digest(load_blob(commit, name)) != expected:
            raise ValueError('source digest differs: ' + name)
        combined.update(name.encode() + b'\0' + expected.encode() + b'\n')
        bindings.append(dict(path=name, commit=commit, sha256=expected))
    if not bindings or combined.hexdigest() != manifest['sha256']:
        raise ValueError('combined source digest differs')
    return bindings


def verify_graph(result, initial):
    for key, expected in {'policy': 'shared_palm_v1', 'candidate_count': 24,
                          'planning_verified': False, 'physical_execution_verified': False}.items():
        if type(result.get(key)) is not type(expected) or result[key] != expected:
            raise ValueError('graph scope differs: ' + key)
    validate_shared_payload(result['expected_payload'])
    validate_shared_payload(result['observed_payload'])
    if (result['expected_payload'] != result['observed_payload'] or
            type(result['observed_messages']) is not int or result['observed_messages'] < 2 or
            type(result['observed_pose_arrays']) is not int or result['observed_pose_arrays'] < 2):
        raise ValueError('installed candidate publications differ')
    if initial:
        if result['final_state'] != 'FAILED' or result['errors'] != [
                'installed node required forced termination',
                'installed publications or clean node exit missing']:
            raise ValueError('original lifecycle failure must remain unchanged')
    else:
        cleanup = result['cleanup']
        if (result['final_state'] != 'SUCCESS' or result['errors'] != [] or
                cleanup.get('graceful_launch_exit') is not True or
                cleanup.get('residual_owned_group') is not False or
                cleanup.get('launch_return_code') != 0 or cleanup.get('signals') != ['SIGINT']):
            raise ValueError('corrected graph clean shutdown differs')


def native_home_sidecar_errors(directory, stored, native, config):
    requested = config.get('observe_home_feedback', False)
    sidecar = directory / 'home_feedback.json'
    if type(requested) is not bool:
        raise ValueError('native home observation configuration is not boolean')
    if not requested:
        if 'independent_home_feedback' in stored or sidecar.exists():
            raise ValueError('native home evidence lacks explicit observation configuration')
        return []
    report = read(sidecar)
    if report != stored.get('independent_home_feedback'):
        raise ValueError('native home feedback differs from independent sidecar')
    return native_home_errors(report, native)


def verify_native(directory, physical):
    stored = read(directory / 'result.json')
    native = stored['native_result'] if physical else stored
    config = read(directory / 'experiment_config.json')
    if config.get('grasp_candidate_policy') != 'shared_palm_v1':
        raise ValueError('shared mode configuration missing')
    log_path = directory / ('launch.log' if physical else 'run.log')
    if extract_result(log_path.read_text()) != native or native_readback_errors(native):
        raise ValueError('native log/readback differs')
    if digest((directory / 'world.sdf').read_bytes()) != config['world_sha256']:
        raise ValueError('world snapshot differs')
    if model_input_errors(native, read(directory / 'model_inputs.json')):
        raise ValueError('model sidecar differs')
    if not physical:
        if manipulation_result_errors(native, 'gazebo_world', config['scene_geometry']):
            raise ValueError('complete planning-only task audit differs')
        if not shutdown_report(log_path.read_text(), True)['verified']:
            raise ValueError('planning launch lifecycle failed')
        return dict(final_state=native['final_state'], planning_only=True,
                    motion_stage_count=native['motion_stage_count'],
                    selected_id=native['shared_grasp_selected_id'])
    trace = read(directory / 'physical_trace.json')
    validation = stored['physical_validation']
    errors = execution_errors(native, validation, trace, stored['latest_physical_pose_age_s'],
                              stored['final_measured_joints'], stored['latest_joint_receipt_age_s'])
    if native.get('gripper_execution_policy', 'legacy') != config.get('gripper_execution_policy', 'legacy'):
        raise ValueError('native hand execution configuration differs from runtime')
    errors.extend(hand_execution_errors(native, native=True))
    errors.extend(native_home_sidecar_errors(directory, stored, native, config))
    cleanup = read(directory / 'cleanup.json')
    health = shutdown_report(log_path.read_text(), cleanup.get('graceful_launch_exit', False))
    health['gazebo_stop_acknowledged'] = cleanup['gazebo_stop_service']['acknowledged']
    health['verified'] = health['verified'] and health['gazebo_stop_acknowledged']
    if (errors or health != read(directory / 'shutdown_health.json') or health['verified'] is not True or
            stored['final_state'] != 'SUCCESS' or stored['physical_execution_state'] != 'SUCCESS' or
            stored['shutdown_health_verified'] is not True or stored['errors'] != [] or
            cleanup.get('residual_owned_group') is not False or
            config.get('require_clean_shutdown') is not True):
        raise ValueError('independent execution or shutdown audit differs: ' + str(errors))
    if any(abs(a - b) > .001 for a, b in zip(trace[0]['position'], validation['initial_pose'])):
        raise ValueError('initial trace differs from physical validation')
    if abs(max(s['position'][2] for s in trace) - validation['max_z']) > .002:
        raise ValueError('trace maximum differs from physical validation')
    if abs(validation['max_z'] - validation['initial_pose'][2] - validation['lift_delta_m']) > 1e-9:
        raise ValueError('physical lift arithmetic differs')
    expected_error = math.dist(validation['final_pose'][:2], config['place_position'][:2])
    if abs(expected_error - validation['place_error_m']) > 1e-9:
        raise ValueError('physical placement arithmetic differs')
    return dict(final_state=stored['final_state'], planning_only=False,
                selected_id=native['shared_grasp_selected_id'],
                lift_delta_m=validation['lift_delta_m'], place_error_m=validation['place_error_m'],
                final_tilt_deg=validation['final_tilt_deg'],
                clean_exit_node_count=len(health['clean_exit_nodes']),
                physical_trace_samples=len(trace), home_verified=native['executed_home_verified'])


def verify(captures):
    rows, bindings = [], []
    blobs = {}

    def load_blob(commit, path):
        key = (commit, path)
        if key not in blobs:
            blobs[key] = subprocess.check_output(['git', 'show', f'{commit}:{path}'], cwd=ROOT, timeout=20)
        return blobs[key]

    for label, folder, commit in ATTEMPTS:
        directory = captures / folder
        manifest = read(directory / 'source_manifest.json')
        bound = bind_source(manifest, commit, load_blob)
        bindings.extend(dict(attempt=label, **entry) for entry in bound)
        if label.startswith('graph'):
            result = read(directory / 'result.json')
            verify_graph(result, label == 'graph_initial')
            row = dict(final_state=result['final_state'], planning_only=False,
                       scope='installed publisher only', errors=result['errors'])
        else:
            config = read(directory / 'experiment_config.json')
            if config.get('source_commit', commit) != commit or config['source_sha256'] != manifest['sha256']:
                raise ValueError('native source configuration differs')
            row = verify_native(directory, label == 'physics')
        rows.append(dict(attempt=label, source_commit=commit, **row))
    return rows, bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--captures', type=Path, default=ROOT / 'artifacts/runs')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output is not None and (args.output.exists() or not args.output.resolve().is_relative_to(
            ROOT / 'artifacts/baselines')):
        parser.error('choose a new artifacts/baselines output')
    rows, bindings = verify(args.captures)
    metadata = dict(schema_version=1, scope='development checks, not a formal paired cohort',
                    attempts=rows, source_bindings_verified=len(bindings),
                    paired_comparison_completed=False, stable_acceptance_completed=False,
                    installed_binary_provenance_verified=False,
                    limitation='Source hashes bind to Git; no frozen pre/post installed-binary profile was captured.')
    if args.output is not None:
        args.output.mkdir(parents=True)
        originals = {}
        for _, folder, _ in ATTEMPTS:
            for source in (args.captures / folder).iterdir():
                if not source.is_file():
                    continue
                name = folder + '/' + source.name
                originals[name] = digest(source.read_bytes())
                destination = args.output / 'capture' / name
                destination.parent.mkdir(parents=True, exist_ok=True)
                if source.suffix in ('.json', '.log'):
                    content = scrub(source.read_text())
                    if source.suffix == '.json':
                        content = json.dumps(json.loads(content), indent=2, sort_keys=True, allow_nan=False) + '\n'
                    else:
                        content = '\n'.join(line.rstrip() for line in content.splitlines()) + '\n'
                    destination.write_text(content, encoding='utf-8')
                else:
                    shutil.copyfile(source, destination)
        metadata['original_sha256'] = originals
        metadata['normalization'] = 'machine roots redacted; JSON formatting; log trailing whitespace stripped; numeric outcomes unchanged'
        (args.output / 'source_bindings.json').write_text(json.dumps(bindings, indent=2) + '\n', encoding='utf-8')
        (args.output / 'archive_manifest.json').write_text(json.dumps(metadata, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in metadata.items() if k != 'original_sha256'}, allow_nan=False))


if __name__ == '__main__':
    main()
