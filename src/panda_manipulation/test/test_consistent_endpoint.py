from copy import deepcopy

import pytest
from panda_manipulation import endpoint_survey as survey,ik_consistency as consistency,wrist_seed
from test_wrist_seed import fixture as wrist_fixture,result
from test_ik_consistency import response as consistency_response


def fixture(valid_seeds=None,zero_callbacks=False):
    n,clock,scene=wrist_fixture(valid_seeds)
    n.endpoint_survey_policy=survey.CONSISTENT_POLICY;n.endpoint_survey_spec=survey.contract(survey.CONSISTENT_POLICY)
    wrist_seed.initialize(n)
    original=n.call_place_precheck_service
    def service(client,query,success,failed,timeout_s=10.):
        if client is n.precheck_scene_client:return original(client,query,success,failed,timeout_s)
        def receive(response):
            window=query.ik_joint7_consistency_rad
            if window:
                values=dict(zip(query.start_state.joint_state.name,query.start_state.joint_state.position))
                raw=consistency_response(True,response.valid,values['panda_joint7'],values['panda_joint7'])
                for key,value in vars(raw).items():setattr(response,key,value)
                if zero_callbacks and not response.valid:
                    response.ik_validity_checks=response.ik_collision_rejections=0
                    response.ik_first_collision_body_a=response.ik_first_collision_body_b=''
                    response.ik_first_collision_joint_names=[];response.ik_first_collision_joint_positions=[]
            success(response)
        return original(client,query,receive,failed,timeout_s)
    n.call_place_precheck_service=service
    return n,clock,scene


def test_only_guided_seed_queries_request_consistency_and_all_caps_stay_original():
    n,_,_=fixture();survey.Survey(n).start();data=result(n)
    assert n.endpoint_survey_completed and len(n.private_prediction_events)==12
    assert survey.readback_errors(data)==[]
    for face in n.endpoint_survey_reports:
        for attempt in face['attempts']:
            event=n.private_prediction_events[attempt['private_prediction_sequence']-1]
            assert event['request']['ik_joint7_consistency_rad']==(.05 if attempt['seed_index'] else 0.)
            assert event['ik_consistency']['applied'] is bool(attempt['seed_index'])
    assert n.failures==[survey.STOP] and not n.arm_timing_events and not n.gripper_command_history


def test_zero_collision_callbacks_remain_unobserved_proposals_not_false_solutions():
    n,_,_=fixture(zero_callbacks=True);survey.Survey(n).start();data=result(n)
    assert survey.readback_errors(data)==[]
    constrained=[e for e in n.private_prediction_events if e['request']['ik_joint7_consistency_rad']]
    assert len(constrained)==8 and all(e['ik_diagnostics']['validity_checks']==0 for e in constrained)
    assert all(e['ik_consistency']['solution_delta_rad'] is None and not e['ik_consistency']['verified'] for e in constrained)
    assert all(a['endpoint_valid'] is False for f in n.endpoint_survey_reports for a in f['attempts'])


def test_actual_returned_endpoint_is_bound_to_verified_consistency_scalar():
    n,_,_=fixture({0:1,1:1,2:1,3:1});survey.Survey(n).start();data=result(n)
    assert survey.readback_errors(data)==[] and len(n.private_prediction_events)==8
    assert data['final_state']=='FAILED' and data['failure_reason']==survey.STOP
    face=data['endpoint_survey_reports'][0];attempt=face['attempts'][-1]
    attempt['solution_joint_positions'][6]+=.01
    assert survey.readback_errors(data)


@pytest.mark.parametrize('damage',['missing','seed0','guided','applied','limits','seed','delta','verified','available'])
def test_independent_consistency_evidence_is_required_and_cannot_be_rebound(damage):
    n,_,_=fixture();survey.Survey(n).start();data=result(n)
    event=data['private_prediction_events'][1];obs=event['ik_consistency']
    if damage=='missing':del event['ik_consistency']
    elif damage=='seed0':data['private_prediction_events'][0]['request']['ik_joint7_consistency_rad']=.05
    elif damage=='guided':event['request']['ik_joint7_consistency_rad']=0.
    elif damage=='applied':obs['applied']=False
    elif damage=='limits':obs['limits'][-1]=.1
    elif damage=='seed':obs['seed_joint7']+=.01
    elif damage=='delta':obs['solution_delta_rad']=0.
    elif damage=='verified':obs['verified']=True
    else:obs['solution_available']=True
    assert survey.readback_errors(data)


def test_no_hidden_consistency_is_allowed_in_the_original_v2_observation():
    n,_,_=wrist_fixture();survey.Survey(n).start();data=result(n)
    assert survey.readback_errors(data)==[]
    data['private_prediction_events'][1]['request']['ik_joint7_consistency_rad']=.05
    assert survey.readback_errors(data)


def test_v3_source_purpose_is_fresh_and_v1_v2_plans_stay_unchanged():
    from panda_manipulation import wrist_endpoint_probe as v2,consistent_endpoint_probe as v3
    import capture_controlled_rgbd_snapshot as capture
    old=v2.plan('a'*40,'1'*32);before=deepcopy(old);new=v3.plan('a'*40,'1'*32)
    scene=new['body']['sources'][0]['scene_id'];binding=capture.planned_source_binding(new,scene,'a'*40)
    assert old==before and old['plan_id']!=new['plan_id']
    assert binding['guided_joint7_consistency_rad']==.05 and binding['seed0_consistency_rad']==0.
    assert binding['endpoint_survey_policy']==survey.CONSISTENT_POLICY
    assert binding['qualification_input_allowed'] is False
