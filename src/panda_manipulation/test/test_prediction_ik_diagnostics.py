from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation import prediction_ik_diagnostics as ik
from panda_manipulation.prediction_diagnostics import ARM


def record(available=True, collision=False):
    return dict(policy=ik.POLICY, scope=ik.SCOPE, available=available,
                validity_checks=3 if available else 0, bound_rejections=0,
                collision_rejections=1 if collision else 0,
                first_collision_body_a='panda_link5' if collision else '',
                first_collision_body_b='table' if collision else '', collision_details_error='',
                first_collision_joint_names=list(ARM) if collision else [],
                first_collision_joint_positions=[0.] * 7 if collision else [])


@pytest.mark.parametrize('available,collision', [(False, False), (True, False), (True, True)])
def test_ik_observation_is_not_a_solution_or_path_success(available, collision):
    value = record(available, collision); before = deepcopy(value)
    assert ik.errors(value, 0) == [] and value == before
    assert 'success' not in value


@pytest.mark.parametrize('mode', [1, 2, True, False, 0., '0'])
def test_available_ik_callback_cannot_be_used_for_other_modes(mode):
    assert ik.errors(record(), mode)


@pytest.mark.parametrize('mode', [0, 1, 2])
def test_unavailable_observation_has_no_invented_candidates(mode):
    assert ik.errors(record(False), mode) == []
    value = record(False); value['validity_checks'] = 1
    assert ik.errors(value, mode)


@pytest.mark.parametrize('damage', ['policy', 'scope', 'bool_count', 'negative', 'sum', 'cap',
                                   'missing_pair', 'names', 'nan', 'bool_position', 'ghost'])
def test_ik_evidence_tampering_is_rejected(damage):
    value = record(collision=True)
    if damage == 'policy': value['policy'] = 'cartesian_ik_validity_observation_v1'
    elif damage == 'scope': value['scope'] = 'full_path'
    elif damage == 'bool_count': value['validity_checks'] = True
    elif damage == 'negative': value['bound_rejections'] = -1
    elif damage == 'sum': value['bound_rejections'] = 3
    elif damage == 'cap': value['validity_checks'] = 4097
    elif damage == 'missing_pair': value['first_collision_body_a'] = ''
    elif damage == 'names': value['first_collision_joint_names'][-1] = 'unknown'
    elif damage == 'nan': value['first_collision_joint_positions'][0] = float('nan')
    elif damage == 'bool_position': value['first_collision_joint_positions'][0] = True
    else: value['collision_rejections'] = 0
    assert ik.errors(value, 0)


def test_response_copies_joint_arrays_and_preserves_numeric_types():
    value = record(collision=True)
    response = NS(ik_diagnostics_available=value['available'],
                  **{'ik_' + k: value[k] for k in ik.COUNTS + ik.DETAILS})
    found = ik.observation(response)
    assert found == value and ik.errors(found, 0) == []
    found['first_collision_joint_positions'][0] = .5
    assert response.ik_first_collision_joint_positions[0] == 0.
    response.ik_validity_checks = True
    assert ik.errors(ik.observation(response), 0)


def test_no_callback_is_not_evidence_that_the_target_is_unreachable():
    value = record(); value['validity_checks'] = 0
    assert ik.errors(value, 0) == []


def test_contact_lookup_failure_is_retained_without_promoting_candidate():
    value = record(collision=True)
    value.update(first_collision_body_a='', first_collision_body_b='',
                 collision_details_error='contact details unavailable')
    assert ik.errors(value, 0) == []


@pytest.mark.parametrize('mode,valid,stage,available', [
    (0, True, '', True), (0, False, 'ik', True), (0, False, 'start_state', False),
    (0, False, 'source_snapshot', False), (1, True, '', False), (2, True, '', False),
])
def test_callback_availability_is_bound_to_solver_stage(mode, valid, stage, available):
    audit = dict(valid=valid, failure_stage=stage)
    value = record(available)
    assert ik.errors(value, mode, audit) == []
    value['available'] = not available
    assert ik.errors(value, mode, audit)
@pytest.mark.parametrize('damage',[None,'bad_margin','wrong_phase','sent','failure_with_endpoint'])
def test_quality_ik_recomputes_conservative_margin_and_requires_private_scope(damage):
    response=NS(valid=True,solution=NS(joint_state=NS(
        name=ARM,position=[0.,0.,0.,-2.,0.,1.5,0.])))
    event=dict(service=ik.QUALITY_SERVICE,service_reason=ik.QUALITY_RESPONSE,mode=0,
        phase='READY_WORLD',source_phase='APPROACH_WORLD',executed=False,
        request=dict(mode=0,phase='READY_WORLD',source_phase='APPROACH_WORLD'),
        source_acquisition_report=dict(valid=True),grasp_ik_quality_margin=ik.quality_margin_record(response))
    if damage=='bad_margin':
        response.solution.joint_state.position[3]=.0175
        event['grasp_ik_quality_margin']=ik.quality_margin_record(response)
    elif damage=='wrong_phase':event['request']['phase']='ATTACHED_DESCENT'
    elif damage=='sent':event['executed']=True
    elif damage=='failure_with_endpoint':event['source_acquisition_report']['valid']=False
    assert bool(ik.quality_margin_errors(event)) is (damage is not None)
