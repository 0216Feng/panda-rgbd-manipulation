from copy import deepcopy

import pytest

from panda_manipulation import endpoint_survey as survey
from test_endpoint_survey import fixture as original_fixture,result
from test_upright_grasp import payload


def fixture(seeds=None):
    node,clock,scene=original_fixture(seeds)
    node.endpoint_survey_policy=survey.CONTACT_POLICY
    node.endpoint_survey_spec=survey.contract(survey.CONTACT_POLICY)
    return node,clock,scene


def test_contact_screen_preserves_all_original_poses_and_admits_all_three_face_aligned_pitches():
    candidates=payload()['candidates'];before=deepcopy(candidates)
    accepted=[i for i,c in enumerate(candidates) if survey.screen(c,survey.CONTACT_POLICY)['admitted']]
    assert accepted==list(range(0,24,2)) and candidates==before
    assert [i for i,c in enumerate(candidates) if survey.screen(c,survey.POLICY)['admitted']]==[0,2,4,6]
    assert {candidates[i]['grasp_pitch_offset_deg'] for i in accepted}=={0.,-20.,20.}
    assert survey.SPEC['maximum_queries']==12 and survey.CONTACT_SPEC['maximum_queries']==36
    assert survey.CONTACT_SPEC['original_budget_s']==survey.SPEC['original_budget_s']==40.


@pytest.mark.parametrize('seeds',[None,{i:0 for i in range(12)},{1:1,4:2,8:0,11:1}])
def test_complete_contact_observation_retains_twelve_faces_original_seeds_and_failed_task(seeds):
    node,_,_=fixture(seeds);before=deepcopy(node.grasp_candidate_prevalidation_candidates)
    survey.Survey(node).start();data=result(node)
    assert survey.readback_errors(data)==[]
    assert data['final_state']=='FAILED' and data['failure_reason']==survey.STOP
    assert node.endpoint_survey_completed and len(node.endpoint_survey_reports)==12
    assert node.grasp_candidate_prevalidation_candidates==before
    assert len(node.private_prediction_events)==sum((seeds or {}).get(i,2)+1 for i in range(12))
    assert not node.arm_timing_events and not node.gripper_command_history
    assert all(e['request']['ik_joint7_consistency_rad']==0. for e in node.private_prediction_events)


@pytest.mark.parametrize('damage',['truncate','corner','pitch_removed','goal','window','seed','source','action',
    'limit','query_cap','tool_down','success'])
def test_contact_replay_rejects_geometry_scope_budget_motion_and_completion_tampering(damage):
    node,_,_=fixture();survey.Survey(node).start();data=result(node)
    if damage=='truncate':data['endpoint_survey_reports'].pop()
    elif damage=='corner':data['endpoint_survey_reports'][4]['inventory_index']=9
    elif damage=='pitch_removed':data['endpoint_survey_screen'][8]['admitted']=False
    elif damage=='goal':data['private_prediction_events'][12]['request']['waypoints'][0]['position']['z']+=.01
    elif damage=='window':data['private_prediction_events'][12]['request']['ik_joint7_consistency_rad']=.05
    elif damage=='seed':data['private_prediction_events'][13]['request']['start_state']['joint_state']['position'][6]+=.01
    elif damage=='source':data['private_prediction_events'][12]['source_phase']='ATTACHED_TRANSFER'
    elif damage=='action':data['endpoint_survey_action_block_events']=[dict(commanded=False)]
    elif damage=='limit':data['computation_budget']['limit_s']=80.
    elif damage=='query_cap':data['endpoint_survey_spec']['maximum_queries']=72
    elif damage=='tool_down':data['endpoint_survey_spec']['tool_down_required']=True
    else:data['final_state']='SUCCESS'
    assert survey.readback_errors(data)


def test_original_budget_expiry_stops_contact_observation_before_the_next_query():
    node,clock,_=fixture();call=node.call_place_precheck_service
    def service(client,query,accepted,rejected,timeout_s=10.):
        if client is node.precheck_scene_client:return call(client,query,accepted,rejected,timeout_s)
        def reply(response):
            clock[0]=42.;accepted(response)
        return call(client,query,reply,rejected,timeout_s)
    node.call_place_precheck_service=service
    survey.Survey(node).start()
    assert len(node.private_prediction_events)==1 and node.failures
    assert not node.endpoint_survey_completed and not node.arm_timing_events


def test_contact_source_purpose_is_distinct_and_original_protocol_unchanged():
    from panda_manipulation import endpoint_survey_probe as parent,contact_endpoint_probe as probe
    import capture_controlled_rgbd_snapshot as capture
    old=parent.plan('a'*40,'1'*32);before=deepcopy(old);new=probe.plan('a'*40,'1'*32)
    binding=capture.planned_source_binding(new,new['body']['sources'][0]['scene_id'],'a'*40)
    assert old==before and old['plan_id']!=new['plan_id']
    assert binding['endpoint_survey_spec']==survey.CONTACT_SPEC
    assert binding['manipulation_action_forbidden'] is True and binding['qualification_input_allowed'] is False
    assert binding['tool_down_required'] is False and binding['conditioned_wrist_seed'] is False


@pytest.mark.parametrize('backend',['python','native'])
def test_contact_observation_never_qualifies_a_normal_manipulation_cohort(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(endpoint_survey_policy=survey.CONTACT_POLICY)
    assert profiles.readback_errors(config,config,backend,profiles.FULL_RESET)


def test_contact_cli_admits_policy_but_refuses_incomplete_execution_setup(monkeypatch,tmp_path,capsys):
    import sys
    import run_shared_hand_python_smoke as collector
    out=tmp_path/'never_created'
    monkeypatch.setattr(sys,'argv',['probe','--output-dir',str(out),'--endpoint-survey-policy',survey.CONTACT_POLICY])
    monkeypatch.setattr(collector.physics,'run_trial',lambda *a,**k:pytest.fail('incomplete diagnostic dispatched'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'endpoint survey requires' in capsys.readouterr().err
    assert not out.exists()
