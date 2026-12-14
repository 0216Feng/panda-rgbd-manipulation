"""Shared nominal geometry tests are not a matched physical comparison."""
from copy import deepcopy
import json
from pathlib import Path
import re

import pytest

from panda_manipulation.geometry import PoseSpec, Vector3, Quaternion
from panda_manipulation.shared_grasp_candidates import shared_payload, validate_shared_payload, native_parameters
from panda_manipulation.shared_nominal_geometry import POLICY, SPEC, VALUES, contract, native_readback_errors, python_readback_errors

ROOT = Path(__file__).resolve().parents[3]
TARGET = PoseSpec('panda_link0', Vector3(.52, 0., .04), Quaternion(0., 0., 0., 1.))
PLACE = PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.))


def test_cpp_and_python_exact_contract_and_candidate_family_agree():
    source = (ROOT/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/shared_nominal_geometry.hpp').read_text()
    value = json.loads(re.search(r'return R"\((.*?)\)";', source).group(1))
    assert value == SPEC
    payload = shared_payload(TARGET, PLACE, POLICY)
    assert len(validate_shared_payload(payload)) == 24
    assert [c['candidate_id'] for c in payload['candidates']] == native_parameters()['shared_grasp_ids']
    assert payload['shared_grasp_contract']['shared_geometry_contract'] == SPEC


def test_legacy_payload_keeps_exact_old_geometry_and_shape():
    payload = shared_payload(TARGET, PLACE)
    assert shared_payload(TARGET, PLACE, 'legacy') == payload
    assert 'task_geometry_policy' not in payload['shared_grasp_contract']
    assert contract('legacy') is None
    for candidate in payload['candidates']:
        assert candidate['lift_pose']['position']['z']-candidate['grasp_pose']['position']['z'] == pytest.approx(.1)


@pytest.mark.parametrize('candidate_index', range(24))
def test_all_nominal_candidates_use_absolute_lift_and_base_vertical_retreat(candidate_index):
    candidate = shared_payload(TARGET, PLACE, POLICY)['candidates'][candidate_index]
    grasp, lift = candidate['grasp_pose'], candidate['lift_pose']
    place, retreat = candidate['place_pose'], candidate['retreat_pose']
    assert lift['position']['x'] == grasp['position']['x']
    assert lift['position']['y'] == grasp['position']['y']
    assert lift['position']['z']-grasp['position']['z'] == pytest.approx(.12)
    assert retreat['position']['x'] == place['position']['x']
    assert retreat['position']['y'] == place['position']['y']
    assert retreat['position']['z']-place['position']['z'] == pytest.approx(.12)
    assert lift['orientation'] == grasp['orientation']
    assert retreat['orientation'] == place['orientation']


@pytest.mark.parametrize('damage', ['policy', 'lift', 'retreat', 'contract', 'frame'])
def test_wrong_geometry_cannot_enter_existing_shared_candidate_pipeline(damage):
    payload = shared_payload(TARGET, PLACE, POLICY)
    if damage == 'policy': payload['shared_grasp_contract']['task_geometry_policy']='other'
    elif damage == 'lift': payload['candidates'][0]['lift_pose']['position']['z'] += .01
    elif damage == 'retreat': payload['candidates'][0]['retreat_pose']['position']['x'] += .01
    elif damage == 'contract': payload['shared_grasp_contract']['shared_geometry_contract']['probe_m']=.04
    elif damage == 'frame': payload['shared_grasp_contract']['target_center']['frame_id']='world'
    with pytest.raises(ValueError): validate_shared_payload(payload)


def native_result():
    values = [('approach object', .08), ('cartesian_grasp_probe', .03), ('lift object', .09),
              ('lower object', .12), ('retreat', .12)]
    return dict(task_geometry_policy=POLICY, shared_nominal_geometry_contract=deepcopy(SPEC),
                nominal_geometry_audits=[dict(stage=stage, checkpoint=checkpoint, travel_m=distance,
                  requested_m=distance, axis_world=[0.,0.,-1.] if stage=='lower object' else [0.,0.,1.])
                  for checkpoint in ('planned','execution_retimed') for stage,distance in values])


@pytest.mark.parametrize('damage', [None,'stage','distance','axis','missing','nan'])
def test_native_requires_both_planned_and_executed_stage_geometry(damage):
    result = native_result()
    if damage == 'stage': result['nominal_geometry_audits'][-1]['stage']='other'
    elif damage == 'distance': result['nominal_geometry_audits'][-1]['travel_m']=.14
    elif damage == 'axis': result['nominal_geometry_audits'][-1]['axis_world']=[1.,0.,0.]
    elif damage == 'missing': result['nominal_geometry_audits'].pop()
    elif damage == 'nan': result['nominal_geometry_audits'][0]['travel_m']=float('nan')
    assert bool(native_readback_errors(result)) is (damage is not None)


def test_python_active_parameters_and_candidate_contract_must_agree():
    result=dict(task_geometry_policy=POLICY, shared_nominal_geometry_contract=SPEC,
      shared_grasp_contract=shared_payload(TARGET,PLACE,POLICY)['shared_grasp_contract'],
      grasp_probe_lift_m=.03, pre_place_height_offset=.12, release_clearance_height=.12,
      cartesian_max_step=.005, cartesian_min_fraction=1.)
    assert not python_readback_errors(result)
    result['cartesian_min_fraction']=.98
    assert python_readback_errors(result)
    assert len(VALUES)==9


@pytest.mark.parametrize('damage',[None,'retimed','state','travel','scope'])
def test_first_arm_probe_geometry_is_explicitly_planned_only_and_cannot_pass_full_task(damage):
    result=native_result();result['nominal_geometry_audits']=result['nominal_geometry_audits'][:5]
    result.update(native_arm_cancel_probe=True,final_state='FAILED',execution_stage='move to pick',
        executed_stage_names=['open gripper'],execution_validated_arm_stages=1)
    scope='first_arm_prefix'
    if damage=='retimed':result['nominal_geometry_audits'][0]['checkpoint']='execution_retimed'
    elif damage=='state':result['final_state']='SUCCESS'
    elif damage=='travel':result['nominal_geometry_audits'][0]['travel_m']+=.002
    elif damage=='scope':scope='other'
    assert bool(native_readback_errors(result,scope=scope)) is (damage is not None)
    assert native_readback_errors(result)
