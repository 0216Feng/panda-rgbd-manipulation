"""Archiving cannot turn a tactile failure into a physics or shutdown pass."""

import hashlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import archive_shared_hand_checks as archive
from test_shared_hand_policy import python_result
from test_shared_placement_goal import payload


def fixture(directory, failed=False):
    data = payload()
    pipeline = python_result()
    pipeline.update(final_state='FAILED' if failed else 'SUCCESS', grasp_candidate_policy='shared_palm_v1',
                    shared_grasp_contract=data['shared_grasp_contract'], selected_grasp_candidate_id=data['candidates'][8]['candidate_id'])
    physical = dict(final_state=pipeline['final_state'], pipeline_state=pipeline['final_state'],
                    initial_pose=[.52, 0., .76], max_z=.86, final_pose=[.45, -.08, .76],
                    lift_delta_m=None if failed else .1, place_error_m=None if failed else .001,
                    final_tilt_deg=None if failed else .01, reason='tactile release failure' if failed else 'physical verification')
    perception = dict(final_state='SUCCESS', samples=10, mean_error_m=.001)
    row = archive.physics.validation_to_row(1, archive.physics.merge_perception_validation(physical, perception, 'rgbd'), 50.)
    row['planner_id'] = 'RRTConnectkConfigDefault'
    result = dict(final_state=pipeline['final_state'], pipeline_result=pipeline, physical_row=row,
                  errors=[row['reason']] if failed else [], paired_comparison_completed=False, strict_shutdown_verified=False)
    world = b'frozen world'
    config = dict(strict_shutdown_verified=False, world_sha256=hashlib.sha256(world).hexdigest())
    log = '\n'.join(f'[{node}] {json.dumps(value)}' for node, value in (
        ('gazebo_pick_pipeline', pipeline), ('perception_validator', perception), ('gazebo_pick_validator', physical)))
    (directory / 'trial_001.log').write_text(log)
    (directory / 'world.sdf').write_bytes(world)
    for name, value in (('result.json', result), ('experiment_config.json', config)):
        (directory / name).write_text(json.dumps(value))
    return result


@pytest.mark.parametrize('failed', [False, True])
def test_recomputes_independent_physics_and_keeps_terminal_outcome(tmp_path, failed):
    result = fixture(tmp_path, failed)
    observed = archive.verify_python(tmp_path)
    assert observed['final_state'] == result['final_state']
    assert observed['errors'] == result['errors']
    assert observed['literal_hand_goals_verified'] is True
    assert observed['strict_shutdown_verified'] is False
    assert observed['captured_build_profile_unchanged'] is None


@pytest.mark.parametrize('change', ['state', 'errors', 'row', 'pipeline', 'shutdown', 'paired'])
def test_failed_capture_cannot_be_promoted_or_detached_from_logs(tmp_path, change):
    result = fixture(tmp_path, True)
    if change == 'state':
        result['final_state'] = 'SUCCESS'
    elif change == 'errors':
        result['errors'] = []
    elif change == 'row':
        result['physical_row']['place_error_m'] = .001
    elif change == 'pipeline':
        result['pipeline_result']['gripper_command_history'] = []
    elif change == 'shutdown':
        result['strict_shutdown_verified'] = True
    else:
        result['paired_comparison_completed'] = True
    (tmp_path / 'result.json').write_text(json.dumps(result))
    with pytest.raises(ValueError):
        archive.verify_python(tmp_path)


@pytest.mark.parametrize('missing', ['physical', 'perception', 'pipeline'])
def test_missing_independent_or_terminal_log_fails(tmp_path, missing):
    fixture(tmp_path)
    name = {'physical': 'gazebo_pick_validator', 'perception': 'perception_validator', 'pipeline': 'gazebo_pick_pipeline'}[missing]
    log = tmp_path / 'trial_001.log'
    log.write_text('\n'.join(line for line in log.read_text().splitlines() if name not in line))
    with pytest.raises(ValueError):
        archive.verify_python(tmp_path)


def test_changed_world_cannot_share_the_old_fingerprint(tmp_path):
    fixture(tmp_path)
    (tmp_path / 'world.sdf').write_bytes(b'other world')
    with pytest.raises(ValueError, match='world snapshot'):
        archive.verify_python(tmp_path)


def diagnostic_fixture(directory, monkeypatch):
    result = fixture(directory, True)
    pipeline = result['pipeline_result']
    pipeline['failure_reason'] = 'cartesian_place_descent_stage_6_of_6: fraction=0.750, required=0.980'
    report = dict(diagnostic='rejected_execution_descent_endpoint', executed=False,
                  collision_policy_modified=False, endpoint_only=True, scene_transactionally_locked=False,
                  maximum_service_calls=3, service_timeout_s=2.0, measured_seed_max_age_s=0.5,
                  original_failure_reason=pipeline['failure_reason'],
                  contacts=[dict(body_1='table', body_2='target_cube', depth_m=.0049)])
    pipeline['rejected_execution_descent_diagnostics'] = [report]
    source = b'bound source'
    name, commit = 'source.py', 'a' * 40
    checksum = hashlib.sha256(source).hexdigest()
    combined = hashlib.sha256(name.encode() + b'\0' + checksum.encode() + b'\n').hexdigest()
    manifest = dict(schema_version=1, source_commit=commit, files={name: checksum}, sha256=combined)
    config = archive.read(directory / 'experiment_config.json')
    config.update(source_commit=commit, source_sha256=combined, diagnose_execution_descent=True,
                  gripper_command_policy='shared_hand_goals_v1', grasp_candidate_policy='shared_palm_v1')
    log = (directory / 'trial_001.log').read_text().splitlines()
    log[0] = f'[gazebo_pick_pipeline] {json.dumps(pipeline)}'
    log.append(f'[gazebo_pick_pipeline] {json.dumps(report)}')
    (directory / 'trial_001.log').write_text('\n'.join(log))
    for filename, value in (('result.json', result), ('source_manifest.json', manifest), ('experiment_config.json', config)):
        (directory / filename).write_text(json.dumps(value))
    monkeypatch.setattr(archive.subprocess, 'check_output', lambda *args, **kwargs: source)
    return result, report


def test_single_diagnostic_keeps_physical_failure_and_endpoint_only_scope(tmp_path, monkeypatch):
    diagnostic_fixture(tmp_path, monkeypatch)
    rows, bindings = archive.verify_python_capture(tmp_path)
    assert len(bindings) == len(rows) == 1
    assert rows[0]['final_state'] == 'FAILED'
    assert rows[0]['endpoint_diagnostic_count'] == 1
    assert rows[0]['intermediate_path_cause_proven'] is False
    assert rows[0]['strict_shutdown_verified'] is False


@pytest.mark.parametrize('change', ['log', 'executed', 'policy', 'path_scope', 'bound', 'reason', 'config'])
def test_diagnostic_cannot_be_detached_promoted_or_have_scope_changed(tmp_path, monkeypatch, change):
    result, report = diagnostic_fixture(tmp_path, monkeypatch)
    if change == 'config':
        config = archive.read(tmp_path / 'experiment_config.json')
        config['diagnose_execution_descent'] = False
        (tmp_path / 'experiment_config.json').write_text(json.dumps(config))
    elif change == 'log':
        (tmp_path / 'trial_001.log').write_text((tmp_path / 'trial_001.log').read_text().rsplit('\n', 1)[0])
    else:
        key, value = {'executed': ('executed', True), 'policy': ('collision_policy_modified', True),
                      'path_scope': ('endpoint_only', False), 'bound': ('service_timeout_s', 10.),
                      'reason': ('original_failure_reason', 'SUCCESS')}[change]
        report[key] = value
        log = (tmp_path / 'trial_001.log').read_text().splitlines()
        log[0] = f"[gazebo_pick_pipeline] {json.dumps(result['pipeline_result'])}"
        log[-1] = f'[gazebo_pick_pipeline] {json.dumps(report)}'
        (tmp_path / 'trial_001.log').write_text('\n'.join(log))
        (tmp_path / 'result.json').write_text(json.dumps(result))
    with pytest.raises(ValueError):
        archive.verify_python_capture(tmp_path)
