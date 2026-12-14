#!/usr/bin/env python3
"""Preserve separate hand-execution development attempts, including all failures."""
import argparse
from functools import wraps
import json
from pathlib import Path
import shutil
import subprocess
import sys
import types
from uuid import uuid4

from archive_shared_grasp_checks import (
    ROOT, read, digest, bind_source, extract_result, model_input_errors,
    execution_errors, native_home_sidecar_errors, shutdown_report,
)
from archive_shared_hand_checks import verify_python
from archive_conditioning_single_copy import validate_stored_build
from archive_conditioning_metrics import scrub
from panda_manipulation.shared_grasp_candidates import native_readback_errors
from panda_manipulation.shared_hand_policy import native_readback_errors as hand_goal_errors


HAND_SOURCE = 'src/panda_manipulation/panda_manipulation/shared_hand_execution.py'


def frozen_hand_checker(commit, manifest, load_blob):
    # Replay only this repository's hash-bound Git source, never code from a capture.
    source = load_blob(commit, HAND_SOURCE)
    if digest(source) != manifest['files'][HAND_SOURCE]:
        raise ValueError('frozen hand verifier source differs')
    namespace = {'__name__': 'frozen_hand_execution'}
    exec(compile(source, f'{commit}:{HAND_SOURCE}', 'exec'), namespace)
    return namespace['readback_errors']


def frozen_scene_checker(commit, manifest, load_blob):
    package = f'_frozen_scene_{commit}'
    parent = types.ModuleType(package)
    parent.__path__ = []
    sys.modules[package] = parent
    try:
        for name in ('geometry', 'execution_scene_readback'):
            path = f'src/panda_manipulation/panda_manipulation/{name}.py'
            source = load_blob(commit, path)
            if digest(source) != manifest['files'][path]:
                raise ValueError('frozen scene verifier source differs')
            module = types.ModuleType(f'{package}.{name}')
            module.__package__ = package
            sys.modules[module.__name__] = module
            exec(compile(source, f'{commit}:{path}', 'exec'), module.__dict__)
        return module.readback_errors
    finally:
        for name in (package, f'{package}.geometry', f'{package}.execution_scene_readback'):
            sys.modules.pop(name, None)


def frozen_contact_checker(commit, manifest, load_blob, native):
    package = f'_frozen_contact_{commit}_{uuid4().hex}'
    parent = types.ModuleType(package)
    parent.__path__ = []
    sys.modules[package] = parent
    modules = ('geometry', 'execution_scene_readback')
    if 'src/panda_manipulation/panda_manipulation/payload_recovery.py' in manifest['files']:
        modules += ('shared_hand_execution', 'payload_recovery')
    if 'src/panda_manipulation/panda_manipulation/shared_recovery.py' in manifest['files']:
        modules += ('shared_recovery',)
    modules += ('shared_payload_contact',)
    has_source = 'src/panda_manipulation/panda_manipulation/prediction_source_contract.py' in manifest['files']
    if has_source:
        modules += ('prediction_source_contract',)
    has_preclose = 'src/panda_manipulation/panda_manipulation/preclose_approach.py' in manifest['files']
    if has_preclose and not native:
        modules += ('shared_hand_policy', 'preclose_approach')
    has_native_preclose = 'src/panda_manipulation/panda_manipulation/native_preclose.py' in manifest['files']
    if has_native_preclose and native:
        modules += ('native_preclose',)
    has_calibration='src/panda_manipulation/panda_manipulation/attachment_calibration.py' in manifest['files']
    if has_calibration:
        modules += ('attachment_calibration',)
    has_fk_sampling='src/panda_manipulation/panda_manipulation/measured_fk_sampling.py' in manifest['files']
    if has_fk_sampling:
        modules += ('measured_fk_sampling',)
    home_modules = ('start_scene_admission', 'payload_contact_session')
    if not native and all(f'src/panda_manipulation/panda_manipulation/{name}.py' in manifest['files']
                          for name in home_modules):
        modules += home_modules
    try:
        for name in modules:
            path = f'src/panda_manipulation/panda_manipulation/{name}.py'
            source = load_blob(commit, path)
            if digest(source) != manifest['files'][path]:
                raise ValueError('frozen contact verifier source differs')
            module = types.ModuleType(f'{package}.{name}')
            module.__package__ = package
            sys.modules[module.__name__] = module
            exec(compile(source, f'{commit}:{path}', 'exec'), module.__dict__)
        contact = sys.modules[f'{package}.shared_payload_contact']
        if has_calibration:
            contact._owned_attachment_event_checker=sys.modules[f'{package}.attachment_calibration'].event_errors
            sys.modules[f'{package}.attachment_calibration']._fk_sampling_checker=(
                sys.modules[f'{package}.measured_fk_sampling'].proof_errors if has_fk_sampling else
                lambda *args:['frozen measured FK sampling source missing'])
            if has_fk_sampling:
                sys.modules[f'{package}.attachment_calibration']._fk_base_projector=getattr(
                    sys.modules[f'{package}.measured_fk_sampling'],'base_positions',None)
        else:
            contact._owned_attachment_event_checker=lambda *args: ['frozen attachment calibration source missing']
        checker = contact.native_readback_errors if native else contact.python_readback_errors
        if has_source:
            checker.prediction_source_errors = sys.modules[f'{package}.prediction_source_contract'].readback_errors
        if has_preclose and not native:
            checker.preclose_errors = sys.modules[f'{package}.preclose_approach'].readback_errors
        if has_native_preclose and native:
            checker.native_preclose_errors = sys.modules[f'{package}.native_preclose'].readback_errors
        bound = {name: sys.modules[name] for name in (package, *(f'{package}.{name}' for name in modules))}

        @wraps(checker)
        def check(result):
            # A retained verifier can still perform relative imports at call time.
            previous = {name: sys.modules[name] for name in bound if name in sys.modules}
            sys.modules.update(bound)
            try:
                return checker(result)
            except ModuleNotFoundError as error:
                if error.name in (f'{package}.{name}' for name in home_modules):
                    return ['frozen Home scene acknowledgment verifier source missing']
                raise
            finally:
                for name in bound:
                    if name in previous:
                        sys.modules[name] = previous[name]
                    else:
                        sys.modules.pop(name, None)
        return check
    finally:
        for name in (package, *(f'{package}.{name}' for name in modules)):
            sys.modules.pop(name, None)


def verify_native_attempt(directory, checker, scene_checker=None, contact_checker=None):
    config, stored = read(directory / 'experiment_config.json'), read(directory / 'result.json')
    native = stored['native_result']
    text = (directory / 'launch.log').read_text()
    if extract_result(text) != native:
        raise ValueError('native terminal differs from launch log')
    validation, trace = stored['physical_validation'], read(directory / 'physical_trace.json')
    errors = execution_errors(native, validation, trace, stored['latest_physical_pose_age_s'],
                              stored['final_measured_joints'], stored['latest_joint_receipt_age_s'])
    if native.get('gripper_execution_policy') != config['gripper_execution_policy']:
        errors.append('native hand execution configuration differs from runtime')
    errors.extend(checker(native, native=True))
    if native.get('verify_execution_scene', False) != config.get('verify_execution_scene', False):
        errors.append('scene readback guard configuration differs from runtime')
    if native.get('payload_contact_policy', 'legacy') != config.get('payload_contact_policy', 'legacy'):
        errors.append('native payload contact configuration differs from runtime')
    if ('native_preclose_approach_policy' in config
            and native.get('native_preclose_approach_policy', 'none') != config['native_preclose_approach_policy']):
        errors.append('native planned-open configuration differs from runtime')
    if config.get('payload_contact_policy', 'legacy') != 'legacy':
        if contact_checker is None:
            raise ValueError('frozen contact verifier missing')
        errors.extend(contact_checker(native))
        if config.get('native_preclose_approach_policy') == 'planned_open_native_v1':
            if not hasattr(contact_checker, 'native_preclose_errors'):
                raise ValueError('frozen native preclose verifier missing')
            errors.extend(contact_checker.native_preclose_errors(native))
    if config.get('verify_execution_scene', False):
        if scene_checker is None:
            raise ValueError('frozen scene verifier missing')
        errors.extend(scene_checker(native))
    errors.extend(native_home_sidecar_errors(directory, stored, native, config))
    errors.extend(native_readback_errors(native))
    errors.extend(hand_goal_errors(native))
    errors.extend(model_input_errors(native, read(directory / 'model_inputs.json')))
    physical_state = 'FAILED' if errors else 'SUCCESS'
    cleanup = read(directory / 'cleanup.json')
    health = shutdown_report(text, cleanup['graceful_launch_exit'])
    health['gazebo_stop_acknowledged'] = cleanup['gazebo_stop_service']['acknowledged']
    health['verified'] = health['verified'] and health['gazebo_stop_acknowledged']
    if health != read(directory / 'shutdown_health.json'):
        raise ValueError('native shutdown health differs from launch evidence')
    if config['require_clean_shutdown'] and not health['verified']:
        errors.append('complete launch shutdown health was not verified')
    before, after = config['build_profile_before'], stored['build_profile_after']
    validate_stored_build(before, target_names=('mtc_manipulation_smoke',))
    if before != after:
        errors.append('native compiler/object/installed binary profile changed during capture')
    if (stored['errors'] != errors or stored['final_state'] != ('FAILED' if errors else 'SUCCESS')
            or stored['physical_execution_state'] != physical_state
            or stored['shutdown_health_verified'] is not health['verified']
            or stored['build_profile_unchanged'] is not (before == after)
            or cleanup['residual_owned_group'] is not False):
        raise ValueError('native development failure or lifecycle scope was reclassified')
    return dict(final_state=stored['final_state'], errors=errors,
                native_task_state=native['final_state'], independent_physical_state=validation['final_state'],
                lift_delta_m=validation['lift_delta_m'], place_error_m=validation['place_error_m'],
                final_tilt_deg=validation['final_tilt_deg'], strict_shutdown_verified=health['verified'],
                hand_controller_result_count=sum(e.get('event') == 'hand_controller_result'
                                                  for e in native['execution_events']))


def verify_attempt(directory, load_blob):
    config, manifest = read(directory / 'experiment_config.json'), read(directory / 'source_manifest.json')
    commit = config['source_commit']
    bindings = bind_source(manifest, commit, load_blob)
    if (config['gripper_execution_policy'] != 'shared_hand_execution_v1'
            or config['source_sha256'] != manifest['sha256']
            or config['require_clean_shutdown'] is not True
            or config['observe_home_feedback'] is not True
            or digest((directory / 'world.sdf').read_bytes()) != config['world_sha256']):
        raise ValueError('execution attempt configuration or world differs')
    checker = frozen_hand_checker(commit, manifest, load_blob)
    native = 'native_result' in read(directory / 'result.json')
    scene_checker = frozen_scene_checker(commit, manifest, load_blob) if config.get('verify_execution_scene') else None
    contact_checker = (frozen_contact_checker(commit, manifest, load_blob, native)
                       if config.get('payload_contact_policy', 'legacy') != 'legacy' else None)
    row = (verify_native_attempt(directory, checker, scene_checker, contact_checker) if native else
           verify_python(directory, execution_checker=checker, contact_checker=contact_checker))
    return dict(attempt=directory.name, framework='native' if native else 'python', source_commit=commit, **row), bindings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if (len({p.name for p in args.capture}) != len(args.capture)
            or args.output is not None and (args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines'))):
        parser.error('choose distinct captures and a new artifacts/baselines archive')
    blobs = {}

    def load_blob(commit, name):
        key = (commit, name)
        if key not in blobs:
            blobs[key] = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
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
                            if source.suffix == '.json' else '\n'.join(line.rstrip() for line in text.splitlines()) + '\n')
                    destination.write_text(text, encoding='utf-8')
                else:
                    shutil.copyfile(source, destination)
    metadata = dict(schema_version=1, scope='separate development attempts, not a paired reliability cohort',
                    attempts=rows, source_bindings_verified=len(bindings), frozen_hand_verifier_replayed=True,
                    paired_comparison_completed=False, stable_acceptance_completed=False, framework_ranking_supported=False)
    if args.output is not None:
        metadata.update(original_sha256=originals,
                        normalization='machine roots redacted; JSON formatted; trailing log whitespace removed; outcomes unchanged')
        for name, value in (('archive_manifest.json', metadata), ('source_bindings.json', bindings)):
            (args.output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in metadata.items() if k != 'original_sha256'}, allow_nan=False))


if __name__ == '__main__':
    main()
