"""Explicit initialization is not a fabricated failure or an executed reverse path."""
from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from panda_manipulation import upright_grasp as upright,open_reverse_branch as reverse,pick_plan_pipeline as pipeline
from panda_manipulation.shared_payload_contact import phase_acm
from test_upright_grasp import payload
from test_open_reverse_branch import fixture as reverse_fixture,fake_client,HOME,ARM,FINGERS,PRECLOSE
from test_placement_precheck import method


def fixture(monkeypatch,mode_fail=None):
    node,_,_,response,clock=reverse_fixture();data=payload();candidate=deepcopy(data['candidates'][0])
    node.upright_grasp_policy=upright.SEED_FIRST_POLICY;node.private_prediction_events=[]
    node.payload_contact_session.phase='READY_WORLD'
    node.payload_contact_session.expected['allowed_collision_matrix']=phase_acm(
        node.payload_contact_session.expected['allowed_collision_matrix'],'READY_WORLD')
    node.grasp_candidate_prevalidation_index=0;node.grasp_candidate_cartesian_prevalidation_index=0
    node.grasp_candidate_cartesian_prevalidation=[];node.initial_completed=[];node.phase1_continued=[];node.phase2_continued=[]
    node.upright_grasp_inventory=[(c['orientation_yaw_offset_deg'],deepcopy(c)) for c in data['candidates']]
    remaining=node.computation_budget.admit('upright_grasp_geometry_screen')
    node.upright_grasp_screen_events=[dict(index=0,decision=upright.classify(candidate),remaining_original_budget_s=remaining,
        budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s'])]
    node.complete_grasp_candidate_prevalidation=node.initial_completed.append
    node.prevalidate_next_grasp_candidate=lambda:node.phase1_continued.append(True)
    node.prevalidate_next_grasp_cartesian_candidate=lambda:node.phase2_continued.append(True)
    node.end_state_from_trajectory=lambda trajectory:deepcopy(node.grasp_candidate_prevalidation_start_state)
    actual=method('accept_open_reverse_connection',joint_trajectory_quality_metrics=pipeline.joint_trajectory_quality_metrics,
        joint_path_length=pipeline.joint_path_length,normalized_joint_limit_margin=pipeline.normalized_joint_limit_margin)
    node.accept_open_reverse_connection=lambda *args,**kw:actual(node,*args,**kw)
    client,queries=fake_client(node,response,mode_fail);monkeypatch.setattr(reverse,'call_prediction',client)
    return node,candidate,clock,queries,data


def forward(node,candidate,success):
    search=node.open_reverse_branch_search;result=search.result
    query=deepcopy(node.private_prediction_events[0]['request']);query['mode']=1
    query['start_state']['joint_state']['position']=HOME+[.035,.035]
    query['waypoints']=[dict(position=candidate[k]['position'],orientation=candidate[k]['orientation']) for k in ('pre_grasp_pose','grasp_pose')]
    sequence=len(node.private_prediction_events)+1
    node.private_prediction_events.append(dict(sequence=sequence,mode=1,phase='READY_WORLD',executed=False,
        request=query,fraction=1. if success else .2,errors=[] if success else ['private Cartesian path incomplete'],
        source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[],wall_time_s=.01,
        source_acquisition_report=dict(valid=success,failure_stage='' if success else 'cartesian')))
    check=dict(PRECLOSE,success=success,executed=False,fraction=1. if success else .2,reason='synthetic actual forward reply',
        private_prediction_sequence=sequence,endpoint_joint_names=list(ARM+FINGERS),endpoint_joint_positions=HOME+[.035,.035],
        trajectory_end_names=list(ARM),trajectory_end_positions=HOME)
    result['preclose_approach_check']=check;result['preclose_approach_attempts'].append(check)
    result.update(feasible=success,preclose_approach_valid=success,place_endpoint_valid=success,loaded_path_valid=success)
    return result


def test_first_private_prefix_is_queued_for_fresh_forward_checks_not_execution(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert [q.mode for q in queries]==[0,1,2]
    assert len(node.grasp_candidate_cartesian_prevalidation)==1 and node.grasp_candidate_prevalidation_index==1
    assert node.phase1_continued==[True] and not node.phase2_continued and not node.completed
    search=node.open_reverse_branch_search
    assert search.awaiting_forward and search.prefix_queued and search.audit['original_rejection_check'] is None
    assert search.result['preclose_approach_attempts']==[] and node.open_reverse_branch_search_count==1
    result=forward(node,candidate,True);search.forward_complete()
    assert node.completed==[result] and search.audit['success'] is True


@pytest.mark.parametrize('mode',(0,1,2))
def test_initial_failure_finishes_phase_one_without_cartesian_cursor_advance(monkeypatch,mode):
    node,candidate,_,queries,_=fixture(monkeypatch,mode)
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert len(queries)==3*(mode+1) and len(node.initial_completed)==1
    assert not node.completed and not node.grasp_candidate_cartesian_prevalidation and not node.phase2_continued
    assert node.open_reverse_branch_search is None


def test_new_prefix_after_forward_rejection_replaces_phase_two_without_advancing_phase_one(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    search=node.open_reverse_branch_search;forward(node,candidate,False);search.forward_complete()
    assert len(queries)==6 and node.grasp_candidate_prevalidation_index==1
    assert len(node.grasp_candidate_cartesian_prevalidation)==1 and node.phase1_continued==[True]
    assert node.phase2_continued==[True] and search.index==1 and search.awaiting_forward
    result=forward(node,candidate,True);search.forward_complete()
    assert search.audit['selected_seed_index']==1 and len(result['preclose_approach_attempts'])==2


@pytest.mark.parametrize('fault',('v1','second','unscreened','index','phase','budget'))
def test_seed_first_admission_is_versioned_owned_and_still_bounded(monkeypatch,fault):
    node,candidate,clock,queries,_=fixture(monkeypatch)
    if fault=='v1':node.upright_grasp_policy=upright.POLICY
    elif fault=='second':node.open_reverse_branch_search_count=1
    elif fault=='unscreened':node.upright_grasp_screen_events=[]
    elif fault=='index':node.grasp_candidate_prevalidation_index=2
    elif fault=='phase':node.payload_contact_session.phase='ATTACHED_LIFT'
    else:clock[0]=51.
    result=reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert not queries and not node.grasp_candidate_cartesian_prevalidation
    if fault in ('v1','second'):assert result is False
    else:assert result is True and node.failures


def evidence(monkeypatch):
    node,candidate,clock,_,data=fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    rows=[]
    for index,(_,item) in enumerate(node.upright_grasp_inventory[1:],1):
        clock[0]+=.001;remaining=node.computation_budget.admit('upright_grasp_geometry_screen')
        decision=upright.classify(item)
        node.upright_grasp_screen_events.append(dict(index=index,decision=decision,remaining_original_budget_s=remaining,
            budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s']))
        if not decision['admitted']:rows.append(dict(candidate_id=item['candidate_id'],feasible=False,
            upright_inventory_index=index,upright_geometry_screen=decision))
    result=forward(node,candidate,True);node.open_reverse_branch_search.forward_complete();rows.append(result)
    clock[0]=11.;node.computation_budget.finish(False)
    return dict(upright_grasp_policy=upright.SEED_FIRST_POLICY,upright_grasp_spec=upright.contract(upright.SEED_FIRST_POLICY),
        upright_grasp_inventory=node.upright_grasp_inventory,upright_grasp_screen_events=node.upright_grasp_screen_events,
        shared_grasp_contract=data['shared_grasp_contract'],grasp_candidate_prevalidation_results=rows,
        computation_budget=node.computation_budget.snapshot(),grasp_candidate_policy='shared_palm_v1',
        loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',open_reverse_branch_policy=reverse.POLICY,
        open_reverse_branch_search_count=1,open_reverse_branch_audits=node.open_reverse_branch_audits,
        private_prediction_events=node.private_prediction_events,grasp_candidate_prevalidation_min_joint_limit_margin=.01,
        execute_trajectories=True,visualize_only_execution=False,post_lift_refresh_policy='none',final_state='FAILED')


def test_seed_first_and_real_forward_history_have_independent_readback(monkeypatch):
    task=evidence(monkeypatch)
    assert upright.readback_errors(task)==[]
    assert reverse.readback_errors(task)==[]
    assert task['final_state']=='FAILED'  # Component proof does not grant task success.


@pytest.mark.parametrize('fault',('failure','version','geometry','prefix_state','index','history'))
def test_seed_first_readback_rejects_fake_rejection_or_lost_initialization_binding(monkeypatch,fault):
    task=evidence(monkeypatch);audit=task['open_reverse_branch_audits'][0]
    if fault=='failure':audit['original_rejection_check']={}
    elif fault=='version':task['upright_grasp_policy']=upright.POLICY
    elif fault=='geometry':audit['candidate']['grasp_pose']['position']['x']+=.001
    elif fault=='prefix_state':audit['initial_joint_positions'][0]+=.01
    elif fault=='index':audit['initial_inventory_index']=1
    else:task['grasp_candidate_prevalidation_results'][-1]['preclose_approach_attempts']=[]
    assert reverse.readback_errors(task)


def test_margin_rejected_reverse_paths_remain_numeric_evidence(monkeypatch):
    node,candidate,_,_,_=fixture(monkeypatch)
    assert reverse.try_start_initial(node,candidate,lambda *args:0.)
    assert len(node.initial_completed)==1
    for attempt in node.open_reverse_branch_audits[0]['attempts']:
        assert attempt['reverse']['joint_positions'] and attempt['reverse']['joint_limit_margin']==0.
        assert attempt['reverse'].get('success') is not True


def test_seed_first_source_purpose_does_not_mutate_v1_declarations():
    from panda_manipulation import upright_seed_first_probe as v2,upright_grasp_probe as v1
    import capture_controlled_rgbd_snapshot as capture
    first=v1.plan('a'*40,'1'*32);second=v2.plan('a'*40,'1'*32)
    assert first['body']['upright_grasp_policy']==upright.POLICY
    assert first['body']['upright_grasp_spec']==upright.SPEC
    scene=second['body']['sources'][0]['scene_id'];binding=capture.planned_source_binding(second,scene,'a'*40)
    assert binding['upright_grasp_policy']==upright.SEED_FIRST_POLICY
    assert binding['upright_grasp_spec']['prior_failure_required'] is False
    assert binding['qualification_input_allowed'] is False and first['plan_id']!=second['plan_id']


@pytest.mark.parametrize('backend',('python','native'))
def test_seed_first_remains_diagnostic_only_for_default_profile_readers(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(upright_grasp_policy=upright.SEED_FIRST_POLICY)
    assert 'separate diagnostic' in profiles.readback_errors(config,dict(config),backend,profiles.FULL_RESET)[0]


def test_unknown_search_entry_is_refused_before_audit_or_work(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    with pytest.raises(ValueError,match='unknown'):
        reverse.Search(node,candidate,{},pipeline.normalized_joint_limit_margin,entry='unregistered')
    assert not queries and not node.open_reverse_branch_audits


def test_pending_seed_first_reentry_does_not_fall_through_to_public_planning(monkeypatch):
    node,candidate,_,_,_=fixture(monkeypatch);pending=[]
    monkeypatch.setattr(reverse,'call_prediction',lambda *args:pending.append(args))
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert len(pending)==1 and node.open_reverse_branch_search_count==1


@pytest.mark.parametrize('fault',('foreign_result','foreign_candidate','second_queue','wrong_cursor'))
def test_initial_prefix_handoff_rejects_foreign_or_duplicate_queueing(monkeypatch,fault):
    node,candidate,_,_,_=fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    search=node.open_reverse_branch_search;result=search.result
    response=NS(trajectory=deepcopy(result['pre_grasp_trajectory']))
    if fault=='foreign_result':result={}
    elif fault=='foreign_candidate':candidate=deepcopy(candidate);candidate['grasp_pose']['position']['x']+=.01
    elif fault=='wrong_cursor':node.grasp_candidate_prevalidation_index=2
    node.accept_open_reverse_connection(result,candidate,response,initial=True)
    assert node.failures and len(node.grasp_candidate_cartesian_prevalidation)==1
