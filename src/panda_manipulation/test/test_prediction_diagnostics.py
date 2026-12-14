from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation.prediction_diagnostics import POLICY, SCOPE, ARM, observation, errors


def record(available=True, collision=False):
    return dict(policy=POLICY,scope=SCOPE,available=available,validity_checks=3 if available else 0,
        bound_rejections=0,collision_rejections=1 if collision else 0,
        first_collision_body_a='panda_link5' if collision else '',first_collision_body_b='table' if collision else '',
        collision_details_error='',first_collision_joint_names=list(ARM) if collision else [],
        first_collision_joint_positions=[0.]*7 if collision else [])


@pytest.mark.parametrize('available,collision',[(False,False),(True,False),(True,True)])
def test_well_formed_observations_do_not_assert_path_success(available,collision):
    value=record(available,collision);before=deepcopy(value)
    assert errors(value,1)==[] and value==before
    assert 'success' not in value


def test_detail_failure_preserves_rejected_candidate_without_inventing_a_pair():
    value=record(collision=True)
    value.update(first_collision_body_a='',first_collision_body_b='',collision_details_error='contact detail unavailable')
    assert errors(value,1)==[]


@pytest.mark.parametrize('damage',['policy','scope','availability','bool_count','negative','count_limit','sum',
    'invented','mode','pair_missing','wrong_names','nan_position','bool_position','extra_position','ghost_pair'])
def test_inconsistent_evidence_cannot_be_accepted(damage):
    value=record(collision=True);mode=1
    if damage=='policy':value['policy']='unknown'
    elif damage=='scope':value['scope']='full_path'
    elif damage=='availability':value['available']=1
    elif damage=='bool_count':value['validity_checks']=True
    elif damage=='negative':value['bound_rejections']=-1
    elif damage=='count_limit':value['validity_checks']=4097
    elif damage=='sum':value['bound_rejections']=3
    elif damage=='invented':value['available']=False
    elif damage=='mode':mode=0
    elif damage=='pair_missing':value['first_collision_body_a']=''
    elif damage=='wrong_names':value['first_collision_joint_names'][-1]='unknown'
    elif damage=='nan_position':value['first_collision_joint_positions'][0]=float('nan')
    elif damage=='bool_position':value['first_collision_joint_positions'][0]=True
    elif damage=='extra_position':value['first_collision_joint_positions'].append(0.)
    else:value['collision_rejections']=0
    assert errors(value,mode)


def test_observation_retains_first_collision_positions_and_does_not_coerce_count_types():
    response=NS(cartesian_diagnostics_available=True,cartesian_validity_checks=5,cartesian_bound_rejections=1,
        cartesian_collision_rejections=2,first_collision_body_a='panda_link5',first_collision_body_b='table',
        collision_details_error='',first_collision_joint_names=list(ARM),first_collision_joint_positions=[.1]*7)
    value=observation(response)
    assert value['first_collision_joint_positions']==[.1]*7 and errors(value,1)==[]
    response.cartesian_validity_checks=True
    assert errors(observation(response),1)
