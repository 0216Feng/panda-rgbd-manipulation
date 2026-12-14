from copy import deepcopy
import importlib.util
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/run_preclose_geometry_audit.py'


@pytest.fixture
def module(monkeypatch):
    import sys
    monkeypatch.syspath_prepend(str(SCRIPT.parent))
    spec = importlib.util.spec_from_file_location('preclose_geometry_audit_runner', SCRIPT)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


@pytest.fixture
def payload():
    return dict(schema_version=1, scope='isolated_relative_hand_object_geometry',
                controller_execution=False, physics_verified=False, model_frame='world',
                box_dimensions_m=[0.05, 0.05, 0.08], contact_limit=64, rows=[
                    dict(candidate_id='fixture', finger_position_m=finger, phase=phase,
                         measured_fixture_fingers_m=[finger, finger], collision=False,
                         contact_count=0, source_unchanged=True, contacts=[])
                    for finger in (0.035, 0.04) for phase in ('READY_WORLD', 'APPROACH_WORLD')])


def test_collision_free_fixture_is_diagnostic_only(module, payload):
    result = module.summarize(payload, ['fixture'])
    assert result['dataset_valid']
    assert result['rows'] == 4
    assert not result['physical_cause_proven']
    assert not result['physical_execution_verified']
    assert not result['stable_acceptance_completed']


def test_masked_finger_collision_is_retained_not_promoted(module, payload):
    row = payload['rows'][0]
    row.update(collision=True, contact_count=2, contacts=[
        dict(body1='target_cube', body2=side, depth_m=0.001) for side in module.FINGERS])
    result = module.summarize(payload, ['fixture'])
    assert result['dataset_valid']
    assert result['nominal_open_masked_candidates'] == 1
    assert result['comparisons'][0]['ready']['max_finger_penetration_m'] == 0.001
    assert not result['physical_cause_proven']


@pytest.mark.parametrize('defect', ['missing', 'duplicate', 'foreign', 'finger', 'private', 'truncated',
                                  'nan', 'negative', 'count', 'scope', 'collision', 'allowed'])
def test_corrupt_evidence_fails_closed(module, payload, defect):
    value = deepcopy(payload)
    row = value['rows'][0]
    if defect == 'missing': value['rows'].pop()
    if defect == 'duplicate': value['rows'].append(deepcopy(row))
    if defect == 'foreign': row['candidate_id'] = 'other'
    if defect == 'finger': row['measured_fixture_fingers_m'][0] = 0.04
    if defect == 'private': row['source_unchanged'] = False
    if defect == 'truncated': row['contact_count'] = 64
    if defect in ('nan', 'negative'):
        row.update(collision=True, contact_count=1, contacts=[
            dict(body1='target_cube', body2='panda_leftfinger',
                 depth_m=float('nan') if defect == 'nan' else -0.001)])
    if defect == 'count': row['contact_count'] = 1
    if defect == 'scope': value['physics_verified'] = True
    if defect == 'collision': row['collision'] = True
    if defect == 'allowed':
        row = value['rows'][1]
        row.update(collision=True, contact_count=1, contacts=[
            dict(body1='target_cube', body2='panda_leftfinger', depth_m=0.001)])
    assert not module.summarize(value, ['fixture'])['dataset_valid']
