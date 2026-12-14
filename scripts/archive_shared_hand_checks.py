#!/usr/bin/env python3
"""Retain nominal hand-goal development checks and the original release failure."""

import argparse
import json
from pathlib import Path
import re
import shutil
import subprocess

import run_gazebo_physics_benchmark as physics
from archive_conditioning_metrics import scrub
from archive_shared_grasp_checks import ROOT, bind_source, digest, read, verify_native
from panda_manipulation.geometry import pose_from_dict
from panda_manipulation.shared_grasp_candidates import shared_payload
from panda_manipulation.shared_hand_policy import native_readback_errors, python_readback_errors
from panda_manipulation.attachment_readback import (
    MAXIMUM_REQUESTS, ORIENTATION_TOLERANCE_RAD, POSITION_TOLERANCE_M,
    REQUIRED_PHASES, SERVICE_TIMEOUT_S, SETTLE_S, compare_attachment, loaded_phase,
)
from math import isfinite
from check_ros_graph_smoke import shutdown_report
from panda_manipulation.home_feedback import (
    verify_home_feedback,
)
from archive_conditioning_single_copy import validate_stored_build
from panda_manipulation.shared_hand_execution import readback_errors as hand_execution_errors


ATTEMPTS = (
    ('native', 'shared_hand_native_20261003'),
    ('python_initial', 'shared_hand_python_20261003'),
    ('python_place_fix', 'shared_hand_python_place_fix_20261003'),
)
INITIAL_COMMIT = '706df8fa05fd505c7a7f621e30074eb617ee3c87'


def verify_attachment_readback(report, pipeline):
    expected = dict(audit='execution_attachment_readback', maximum_requests=MAXIMUM_REQUESTS,
                    service_timeout_s=SERVICE_TIMEOUT_S, settle_s=SETTLE_S,
                    position_tolerance_m=POSITION_TOLERANCE_M,
                    orientation_tolerance_rad=ORIENTATION_TOLERANCE_RAD,
                    execution_modified=False, collision_policy_modified=False,
                    scene_transactionally_locked=False, path_collision_proof=False,
                    pipeline_state=pipeline['final_state'])
    if any(type(report.get(key)) is not type(value) or report[key] != value for key, value in expected.items()):
        raise ValueError('attachment readback bounds or scope differ')
    records = report.get('records', [])
    count = report.get('requests')
    if (type(count) is not int or not 0 <= count <= MAXIMUM_REQUESTS
            or not isinstance(records, list) or len(records) != count
            or [r.get('request_id') for r in records] != list(range(1, count + 1))):
        raise ValueError('attachment readback request count/order differs')
    phases, required_errors = set(), []
    generations = report.get('candidate_generations')
    if type(generations) is not int or generations < 0:
        raise ValueError('invalid candidate generation count')
    for record in records:
        if (type(record.get('candidate_generation')) is not int
                or not 1 <= record['candidate_generation'] <= generations
                or not re.fullmatch('[0-9a-f]{64}', record.get('candidate_sha256', ''))
                or record.get('candidate_id') not in pipeline['shared_grasp_contract']['shared_grasp_ids']):
            raise ValueError('attachment execution candidate binding differs')
        if record.get('phase') != loaded_phase(record['step']):
            raise ValueError('attachment readback stage binding differs')
        elapsed = record['response_elapsed_s']
        if type(elapsed) not in (int, float) or not isfinite(elapsed) or elapsed < 0.:
            raise ValueError('invalid attachment readback response time')
        if record['superseded'] is True:
            if record['final_state'] != 'UNOBSERVED':
                raise ValueError('superseded attachment sample promoted')
            continue
        if record['superseded'] is not False or record['final_state'] not in ('SUCCESS', 'FAILED'):
            raise ValueError('invalid attachment sample state')
        if 'attachment' in record:
            observed = compare_attachment(dict(
                robot_state=dict(attached_collision_objects=[record['attachment']]),
                world=dict(collision_objects=[dict(id='target_cube')] if record['duplicate_world_object'] else []),
                allowed_collision_matrix=record['allowed_collision_matrix']), record['expected_pose'])
            if any(record.get(key) != value for key, value in observed.items()):
                raise ValueError('attachment geometry evidence differs on recomputation')
        if record['final_state'] == 'SUCCESS':
            if 'attachment' not in record or record['match'] is not True or elapsed > SERVICE_TIMEOUT_S:
                raise ValueError('unobserved or expired attachment sample promoted')
            phases.add(record['phase'])
        else:
            required_errors.append(f"{record['step']}: {record['reason']}")
    if sorted(phases) != report['phases']:
        raise ValueError('attachment readback phase coverage differs')
    if missing := sorted(REQUIRED_PHASES - phases):
        required_errors.append('missing live attachment phases: ' + ', '.join(missing))
    if pipeline['final_state'] != 'SUCCESS':
        required_errors.append('pipeline did not succeed')
    errors = report['errors']
    if (not isinstance(errors, list) or not all(isinstance(e, str) for e in errors)
            or any(e not in errors for e in required_errors)
            or report['final_state'] != ('FAILED' if errors else 'SUCCESS')):
        raise ValueError('attachment readback failure or coverage was reclassified')
    return report


def verify_lifecycle(directory, lifecycle, config, lines):
    if config.get('gazebo_server_backend') != 'native' or config.get('move_group_lifecycle_fix') is not True:
        raise ValueError('strict Python lifecycle lacks native backend configuration')
    cleanup = read(directory / 'cleanup.json')
    stored_health = read(directory / 'shutdown_health.json')
    if cleanup != lifecycle['cleanup'] or stored_health != lifecycle['shutdown_health']:
        raise ValueError('Python lifecycle differs from sidecar evidence')
    health = shutdown_report('\n'.join(lines), cleanup['graceful_launch_exit'])
    stop = cleanup['gazebo_stop_service']
    health['gazebo_stop_acknowledged'] = stop['acknowledged']
    health['verified'] = bool(health['verified'] and stop['acknowledged'] and stop['clean_exit_observed']
                              and cleanup['residual_owned_group'] is False
                              and cleanup['log_drain_completed'] and not cleanup['log_drain_errors'])
    if health != stored_health or lifecycle['strict_shutdown_verified'] is not health['verified']:
        raise ValueError('complete Python shutdown health differs from child exit log')
    if health['verified'] and (cleanup['launch_return_code'] != 0 or
                               any(s in cleanup['signals'] for s in ('SIGTERM', 'SIGKILL')) or
                               stop.get('requested') is not True or stop.get('return_code') != 0 or
                               stop.get('response') != 'data: true'):
        raise ValueError('strict shutdown was certified despite forced exit or missing Stop acknowledgement')
    return lifecycle


def verify_python(directory, execution_checker=None, contact_checker=None):
    result = read(directory / 'result.json')
    config = read(directory / 'experiment_config.json')
    lines = (directory / 'trial_001.log').read_text().splitlines()
    statuses = [value for line in lines if (value := physics.parse_pipeline_status(line)) is not None]
    pipeline = next((value for value in reversed(statuses) if value.get('final_state') in ('SUCCESS', 'FAILED')), {})
    physical = [value for line in lines if (value := physics.parse_validation(line)) is not None]
    perception = [value for line in lines if (value := physics.parse_perception_validation(line)) is not None]
    if not physical or not perception or pipeline != result['pipeline_result']:
        raise ValueError('Python terminal log or independent validator evidence differs')
    row = physics.validation_to_row(1, physics.merge_perception_validation(physical[-1], perception[-1], 'rgbd'),
                                     result['physical_row']['elapsed_s'])
    row['planner_id'] = 'RRTConnectkConfigDefault'
    if config.get('observe_attachment_readback') is True:
        reports = [value for line in lines if (value := physics.parse_attachment_readback(line)) is not None]
        report = result['physical_row'].get('attachment_readback')
        if len(reports) != 1 or report != reports[0]:
            raise ValueError('attachment readback differs from independent observer log')
        row['attachment_readback'] = verify_attachment_readback(report, pipeline)
    if config.get('observe_home_feedback') is True:
        reports = [value for line in lines if (value := physics.parse_home_feedback(line)) is not None]
        report = result['physical_row'].get('home_feedback')
        if len(reports) != 1 or report != reports[0]:
            raise ValueError('home feedback differs from independent observer log')
        row['home_feedback'] = verify_home_feedback(report, pipeline)
    strict_verified = False
    if config.get('require_clean_shutdown') is True:
        row['lifecycle'] = verify_lifecycle(directory, result['physical_row']['lifecycle'], config, lines)
        strict_verified = row['lifecycle']['strict_shutdown_verified']
    if row != result['physical_row']:
        raise ValueError('Python physical row differs from independent validator logs')
    errors = python_readback_errors(pipeline)
    if 'prediction_build_profile_before' in config:
        before = config['prediction_build_profile_before']
        after = result.get('prediction_build_profile_after')
        validate_stored_build(before, target_names=('payload_prediction_server',))
        validate_stored_build(after, target_names=('payload_prediction_server',))
        unchanged = before == after
        if result.get('prediction_build_profile_unchanged') is not unchanged:
            raise ValueError('prediction build profile parity was reclassified')
        if not unchanged:
            errors.append('private prediction compiler/object/installed binary profile changed during capture')
    if pipeline.get('gripper_execution_policy', 'legacy') != config.get('gripper_execution_policy', 'legacy'):
        raise ValueError('Python hand execution configuration differs from runtime')
    errors.extend((execution_checker or hand_execution_errors)(pipeline))
    if pipeline.get('payload_contact_policy', 'legacy') != config.get('payload_contact_policy', 'legacy'):
        errors.append('Python payload contact configuration differs from runtime')
    if pipeline.get('payload_recovery_policy', 'none') != config.get('payload_recovery_policy', 'none'):
        errors.append('Python payload recovery configuration differs from runtime')
    if ('recovery_preclose_approach_policy' in config
            and pipeline.get('recovery_preclose_approach_policy', 'none') != config['recovery_preclose_approach_policy']):
        errors.append('Python recovery preclose configuration differs from runtime')
    if config.get('recovery_probe_disturbance') is True:
        if contact_checker is None or not hasattr(contact_checker, 'recovery_disturbance_errors'):
            raise ValueError('frozen recovery physical disturbance verifier missing')
        if 'recovery_disturbance_profile' in config:
            profile = config['recovery_disturbance_profile']
            if (not hasattr(contact_checker, 'recovery_disturbance_report') or
                    contact_checker.recovery_disturbance_report(lines, pipeline, profile)
                    != result.get('physical_disturbance_report')):
                raise ValueError('frozen physical disturbance coverage report differs from raw evidence')
            errors.extend(contact_checker.recovery_disturbance_errors(lines, pipeline, profile))
        else:
            errors.extend(contact_checker.recovery_disturbance_errors(lines, pipeline))
    if config.get('payload_contact_policy', 'legacy') != 'legacy':
        if contact_checker is None:
            raise ValueError('frozen contact verifier missing')
        if config.get('private_prediction_source_policy') == 'authoritative_scene_snapshot_v1':
            if not hasattr(contact_checker, 'prediction_source_errors'):
                raise ValueError('frozen authoritative prediction source verifier missing')
            errors.extend(contact_checker.prediction_source_errors(pipeline))
        errors.extend(contact_checker(pipeline))
        if config.get('preclose_approach_policy') == 'planned_open_preclose_v1':
            if not hasattr(contact_checker, 'preclose_errors'):
                raise ValueError('frozen planned-open admission verifier missing')
            errors.extend(contact_checker.preclose_errors(pipeline))
    if config.get('observe_attachment_readback') is True and row['attachment_readback']['final_state'] != 'SUCCESS':
        errors.append('independent attachment readback did not pass')
    if config.get('observe_home_feedback') is True and row['home_feedback']['final_state'] != 'SUCCESS':
        errors.append('independent post-terminal home feedback did not pass')
    if config.get('require_clean_shutdown') is True and not strict_verified:
        errors.append('complete launch shutdown health was not verified')
    if row['final_state'] != 'SUCCESS' or pipeline.get('final_state') != 'SUCCESS':
        errors.append(row['reason'])
    if (result['errors'] != errors or result['final_state'] != ('FAILED' if errors else 'SUCCESS') or
            result['paired_comparison_completed'] is not False or result['strict_shutdown_verified'] is not strict_verified or
            config['strict_shutdown_verified'] is not False):
        raise ValueError('Python failure, command or shutdown scope was reclassified')
    contract = pipeline['shared_grasp_contract']
    expected = shared_payload(pose_from_dict(contract['target_center']), pose_from_dict(contract['place_center']))
    if (pipeline['grasp_candidate_policy'] != 'shared_palm_v1' or contract != expected['shared_grasp_contract'] or
            pipeline['selected_grasp_candidate_id'] not in contract['shared_grasp_ids']):
        raise ValueError('Python shared candidate contract differs')
    if digest((directory / 'world.sdf').read_bytes()) != config['world_sha256']:
        raise ValueError('Python world snapshot differs')
    return dict(final_state=result['final_state'], errors=errors,
                selected_id=pipeline['selected_grasp_candidate_id'], hand_command_count=len(pipeline['gripper_command_history']),
                literal_hand_goals_verified=not python_readback_errors(pipeline),
                independent_physical_state=row['final_state'], lift_delta_m=row['lift_delta_m'],
                place_error_m=row['place_error_m'], final_tilt_deg=row['final_tilt_deg'],
                strict_shutdown_verified=strict_verified, captured_build_profile_unchanged=None)


def verify(captures):
    rows, bindings, blobs = [], [], {}
    def load(commit, name):
        key = commit, name
        if key not in blobs:
            blobs[key] = subprocess.check_output(['git', 'show', f'{commit}:{name}'], cwd=ROOT, timeout=20)
        return blobs[key]
    for label, folder in ATTEMPTS:
        directory = captures / folder
        manifest, config = read(directory / 'source_manifest.json'), read(directory / 'experiment_config.json')
        commit = config['source_commit']
        if (config['source_sha256'] != manifest['sha256'] or
                config['gripper_command_policy'] != 'shared_hand_goals_v1' or config['grasp_candidate_policy'] != 'shared_palm_v1' or
                (label != 'python_place_fix' and commit != INITIAL_COMMIT) or
                (label == 'python_place_fix' and commit == INITIAL_COMMIT)):
            raise ValueError('frozen source or shared policy configuration differs')
        bindings.extend(dict(attempt=label, **entry) for entry in bind_source(manifest, commit, load))
        if label == 'native':
            row = verify_native(directory, True)
            result = read(directory / 'result.json')
            before, after = config['build_profile_before'], result['build_profile_after']
            if (native_readback_errors(result['native_result']) or before != after or result['build_profile_unchanged'] is not True or
                    before['build_type'] != 'Release' or set(before['targets']) != {'mtc_manipulation_smoke'} or
                    before['targets']['mtc_manipulation_smoke']['source'] not in manifest['files']):
                raise ValueError('native hand command or captured Release profile differs')
            row.update(literal_hand_goals_verified=True, hand_command_count=3, errors=[],
                       strict_shutdown_verified=True, captured_build_profile_unchanged=True)
        else:
            row = verify_python(directory)
            if label == 'python_initial' and (row['final_state'] != 'FAILED' or not any(
                    'tactile_release_check failed after retries' in error for error in row['errors'])):
                raise ValueError('original tactile-release failure must remain failed')
        rows.append(dict(attempt=label, source_commit=commit, **row))
    return rows, bindings


def verify_python_capture(directory):
    manifest = read(directory / 'source_manifest.json')
    config = read(directory / 'experiment_config.json')
    commit = config['source_commit']
    if (config['source_sha256'] != manifest['sha256']
            or config.get('diagnose_execution_descent') is not True
            or config['gripper_command_policy'] != 'shared_hand_goals_v1'
            or config['grasp_candidate_policy'] != 'shared_palm_v1'):
        raise ValueError('source-bound execution diagnostic configuration differs')
    bindings = bind_source(manifest, commit, lambda revision, name: subprocess.check_output(
        ['git', 'show', f'{revision}:{name}'], cwd=ROOT, timeout=20))
    row = verify_python(directory)
    pipeline = read(directory / 'result.json')['pipeline_result']
    reports = pipeline.get('rejected_execution_descent_diagnostics', [])
    logged = []
    for line in (directory / 'trial_001.log').read_text().splitlines():
        start = line.find('{')
        if start < 0:
            continue
        try:
            value = json.loads(line[start:])
        except json.JSONDecodeError:
            continue
        if value.get('diagnostic') == 'rejected_execution_descent_endpoint':
            logged.append(value)
    if reports != logged or len(reports) > 1:
        raise ValueError('execution endpoint diagnostic differs from its independent log entry')
    for report in reports:
        expected = dict(executed=False, collision_policy_modified=False, endpoint_only=True,
                        scene_transactionally_locked=False, maximum_service_calls=3,
                        service_timeout_s=2.0, measured_seed_max_age_s=0.5)
        if any(type(report.get(key)) is not type(value) or report[key] != value for key, value in expected.items()):
            raise ValueError('read-only endpoint scope or observation bounds changed')
        if report.get('original_failure_reason') != pipeline.get('failure_reason'):
            raise ValueError('original task failure was replaced by a diagnostic outcome')
    if str(pipeline.get('failure_reason', '')).startswith('cartesian_place_descent') and not reports:
        raise ValueError('actual descent rejection lacks its bounded observation')
    row.update(attempt='python_execution_descent', source_commit=commit,
               endpoint_diagnostic_count=len(reports),
               endpoint_contacts=[r.get('contacts', []) for r in reports],
               intermediate_path_cause_proven=False)
    return [row], [dict(attempt='python_execution_descent', **entry) for entry in bindings]


def verify_native_home_capture(directory):
    """Archive one passing source-bound native window, never a comparison cohort."""
    manifest = read(directory / 'source_manifest.json')
    config = read(directory / 'experiment_config.json')
    result = read(directory / 'result.json')
    expected = dict(observe_home_feedback=True, native_services=True, require_clean_shutdown=True,
                    grasp_candidate_policy='shared_palm_v1', gripper_command_policy='shared_hand_goals_v1')
    if (any(type(config.get(k)) is not type(v) or config[k] != v for k, v in expected.items())
            or config.get('source_sha256') != manifest['sha256']):
        raise ValueError('source-bound native home configuration differs')
    commit = config['source_commit']
    bindings = bind_source(manifest, commit, lambda revision, name: subprocess.check_output(
        ['git', 'show', f'{revision}:{name}'], cwd=ROOT, timeout=20))
    row = verify_native(directory, True)
    before, after = config['build_profile_before'], result['build_profile_after']
    validate_stored_build(before, target_names=('mtc_manipulation_smoke',))
    if (before != after or result.get('build_profile_unchanged') is not True
            or before['targets']['mtc_manipulation_smoke']['source'] not in manifest['files']
            or native_readback_errors(result['native_result'])):
        raise ValueError('native hand commands or captured Release provenance differs')
    cleanup = read(directory / 'cleanup.json')
    stop = cleanup['gazebo_stop_service']
    if (type(cleanup['launch_return_code']) is not int or cleanup['launch_return_code'] != 0
            or cleanup['signals'] != ['SIGINT']
            or cleanup['signal_targets'] != [dict(signal='SIGINT', target='launch_parent')]
            or any(type(stop.get(k)) is not type(v) or stop[k] != v for k, v in dict(
                requested=True, acknowledged=True, clean_exit_observed=True,
                return_code=0, response='data: true').items())):
        raise ValueError('strict native Stop/parent-only shutdown differs')
    report = result['independent_home_feedback']
    row.update(attempt='native_post_terminal_home', source_commit=commit, errors=[],
               home_window_verified=True, home_sample_count=len(report['samples']),
               home_observation_elapsed_s=report['observation_elapsed_s'],
               strict_shutdown_verified=True, captured_build_profile_unchanged=True,
               literal_hand_goals_verified=True)
    return [row], [dict(attempt='native_post_terminal_home', **entry) for entry in bindings]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--captures', type=Path, default=ROOT / 'artifacts/runs')
    single = parser.add_mutually_exclusive_group()
    single.add_argument('--python-capture', type=Path, help='one separately frozen execution diagnostic')
    single.add_argument('--native-home-capture', type=Path, help='one passing native post-terminal home check')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output is not None and (args.output.exists() or not args.output.resolve().is_relative_to(ROOT / 'artifacts/baselines')):
        parser.error('use a new artifacts/baselines archive')
    if args.native_home_capture is not None:
        rows, bindings = verify_native_home_capture(args.native_home_capture)
        captures = args.native_home_capture.parent
        attempts = (('native_post_terminal_home', args.native_home_capture.name),)
    elif args.python_capture is not None:
        rows, bindings = verify_python_capture(args.python_capture)
        captures = args.python_capture.parent
        attempts = (('python_execution_descent', args.python_capture.name),)
    else:
        rows, bindings = verify(args.captures)
        captures, attempts = args.captures, ATTEMPTS
    metadata = dict(schema_version=1, scope='development checks, not a paired reliability cohort',
                    attempts=rows, source_bindings_verified=len(bindings), paired_comparison_completed=False,
                    stable_acceptance_completed=False, framework_ranking_supported=False)
    if args.output is not None:
        originals = {}
        for _, folder in attempts:
            for source in (captures / folder).iterdir():
                if not source.is_file():
                    continue
                originals[folder + '/' + source.name] = digest(source.read_bytes())
                destination = args.output / 'capture' / folder / source.name
                destination.parent.mkdir(parents=True, exist_ok=True)
                if source.suffix in ('.log', '.json'):
                    value = scrub(source.read_text())
                    value = (json.dumps(json.loads(value), indent=2, sort_keys=True, allow_nan=False) + '\n'
                             if source.suffix == '.json' else '\n'.join(line.rstrip() for line in value.splitlines()) + '\n')
                    destination.write_text(value, encoding='utf-8')
                else:
                    shutil.copyfile(source, destination)
        metadata.update(original_sha256=originals,
                        normalization='machine roots redacted; JSON formatted; trailing log whitespace removed; outcomes unchanged')
        for name, value in (('archive_manifest.json', metadata), ('source_bindings.json', bindings)):
            (args.output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps({key: value for key, value in metadata.items() if key != 'original_sha256'}, allow_nan=False))


if __name__ == '__main__':
    main()
