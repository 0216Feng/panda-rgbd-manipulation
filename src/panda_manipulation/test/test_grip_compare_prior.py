from copy import deepcopy

import pytest

from panda_manipulation import grip_compare_prior as prior
from panda_manipulation.execution_profiles import readback_errors as formal_errors
from panda_manipulation.grasp_ik_prior import envelope
from panda_manipulation.home_feedback import HOME


def fixture():
    pose=dict(frame_id='panda_link0',position=dict(x=.55,y=0.,z=.15),
              orientation=dict(x=1.,y=0.,z=0.,w=0.))
    candidate=dict(candidate_id='shared_palm_v1_pitch-20_yaw00',grasp_pose=pose)
    value=envelope(dict(policy=prior.POLICY,model_sha256='a'*64,world_sha256='b'*64,
        candidate_id=candidate['candidate_id'],grasp_pose=pose,arm=HOME[:],
        origin=dict(source_commit='c'*40,result_sha256='d'*64,reverse_sequence=2,transfer_sequence=4)))
    return candidate,value


def test_seed_is_bound_to_world_model_and_current_grasp():
    candidate,value=fixture()
    assert prior.validate(value,model='a'*64,world='b'*64)==value
    assert prior.choose(value,candidate)==HOME
    for key in ('model','world'):
        with pytest.raises(ValueError,match='model, world'):
            prior.validate(value,**{key:'e'*64})
    shifted=deepcopy(candidate);shifted['grasp_pose']['position']['y']+=.003
    with pytest.raises(ValueError,match='candidate pose envelope'):
        prior.choose(value,shifted)


@pytest.mark.parametrize('damage',[None,'moving_other_branch','seed','closed','executed','wrong_slot'])
def test_historical_arm_is_only_an_initial_guess(monkeypatch,damage):
    candidate,value=fixture()
    state=dict(attached_collision_objects=[],joint_state=dict(
        name=list(prior.ARM+prior.FINGERS),position=HOME+[.035]*2))
    query=dict(sequence=1,phase='READY_WORLD',mode=0,executed=False,source_phase='APPROACH_WORLD',
               request=dict(start_state=state))
    attempt=dict(seed_index=0,ik=dict(private_prediction_sequence=1),**{prior.FIELD:value['prior_id']})
    audit=dict(candidate=candidate,attempts=[attempt],success=True,selected_seed_index=0)
    task=dict(grip_compare_ik_prior=value,enable_low_attitude_transfer=True,finger_contact_profile='flat_pad_v1',
        open_reverse_branch_audits=[audit],private_prediction_events=[query],
        selected_grasp_candidate_id=candidate['candidate_id'],gripper_command_history=[dict(stage='gripper_open')])
    if damage=='moving_other_branch':audit['selected_seed_index']=1
    elif damage=='seed':state['joint_state']['position'][0]=.1
    elif damage=='closed':state['joint_state']['position'][-1]=.024
    elif damage=='executed':query['executed']=True
    elif damage=='wrong_slot':attempt['seed_index']=1
    assert bool(prior.readback_errors(task)) is (damage is not None)
    assert 'grip comparison' in formal_errors({},task,'python')[0]
