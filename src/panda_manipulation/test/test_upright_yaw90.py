"""One predeclared alternate original face, not an expanded retry search."""
from copy import deepcopy

import pytest
from panda_manipulation import upright_grasp as upright,open_reverse_branch as reverse,pick_plan_pipeline as pipeline
from test_upright_seed_first import fixture as initial_fixture,forward
from test_placement_precheck import method


def fixture(monkeypatch,mode_fail=None):
    node,_,clock,queries,data=initial_fixture(monkeypatch,mode_fail)
    node.upright_grasp_policy=upright.YAW90_POLICY
    candidate=deepcopy(data['candidates'][2]);node.grasp_candidate_prevalidation_index=2
    for index in (1,2):
        clock[0]+=.001;remaining=node.computation_budget.admit('upright_grasp_geometry_screen')
        node.upright_grasp_screen_events.append(dict(index=index,
            decision=upright.classify(data['candidates'][index]),remaining_original_budget_s=remaining,
            budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s']))
    return node,candidate,clock,queries,data


def test_only_original_yaw90_slot_gets_the_one_private_initialization(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    before=deepcopy(candidate)
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert candidate==before and [q.mode for q in queries]==[0,1,2]
    assert node.grasp_candidate_prevalidation_index==3 and node.phase1_continued==[True]
    assert node.open_reverse_branch_search_count==1 and len(node.open_reverse_branch_audits)==1
    search=node.open_reverse_branch_search
    assert search.audit['initial_inventory_index']==2 and search.audit['original_rejection_check'] is None
    assert search.audit['candidate_id']==candidate['candidate_id']
    result=forward(node,candidate,True);search.forward_complete()
    assert node.completed==[result]


def test_earlier_admitted_pose_keeps_public_route_without_consuming_private_budget(monkeypatch):
    node,_,_,queries,data=fixture(monkeypatch)
    node.grasp_candidate_prevalidation_index=0
    assert reverse.try_start_initial(node,data['candidates'][0],pipeline.normalized_joint_limit_margin) is False
    assert not queries and not node.failures and node.open_reverse_branch_search_count==0


@pytest.mark.parametrize('damage',('skipped','unscreened','foreign_pose','phase','budget'))
def test_yaw90_entry_cannot_skip_ownership_geometry_or_budget(monkeypatch,damage):
    node,candidate,clock,queries,_=fixture(monkeypatch)
    if damage=='skipped':node.grasp_candidate_prevalidation_index=4
    elif damage=='unscreened':node.upright_grasp_screen_events.pop()
    elif damage=='foreign_pose':candidate['grasp_pose']['position']['x']+=.001
    elif damage=='phase':node.payload_contact_session.phase='ATTACHED_LIFT'
    else:clock[0]=51.
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert node.failures and not queries


@pytest.mark.parametrize('mode',(0,1,2))
def test_same_three_seed_limit_and_phase_one_exhaustion(monkeypatch,mode):
    node,candidate,_,queries,_=fixture(monkeypatch,mode)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert len(queries)==3*(mode+1) and len(node.initial_completed)==1
    assert node.grasp_candidate_prevalidation_index==2 and not node.phase2_continued
    assert len(node.open_reverse_branch_audits[0]['attempts'])==3


def test_yaw90_forward_retry_does_not_double_advance_phase_one(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    search=node.open_reverse_branch_search;forward(node,candidate,False);search.forward_complete()
    assert node.grasp_candidate_prevalidation_index==3 and len(queries)==6
    assert len(node.grasp_candidate_cartesian_prevalidation)==1 and node.phase2_continued==[True]


def test_pending_yaw90_request_is_consumed_once(monkeypatch):
    node,candidate,_,_,_=fixture(monkeypatch);pending=[]
    monkeypatch.setattr(reverse,'call_prediction',lambda *args:pending.append(args))
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    assert len(pending)==1 and node.open_reverse_branch_search_count==1


def test_prior_public_candidate_does_not_consume_or_replace_yaw90_search(monkeypatch):
    node,candidate,_,queries,_=fixture(monkeypatch)
    earlier=object();node.grasp_candidate_cartesian_prevalidation=[earlier]
    node.grasp_candidate_prevalidation_results=[]
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    search=node.open_reverse_branch_search;prior_result=dict(candidate_id='earlier-public',feasible=False)
    complete=method('complete_grasp_cartesian_candidate')
    complete(node,prior_result)
    assert node.grasp_candidate_prevalidation_results==[prior_result]
    assert node.grasp_candidate_cartesian_prevalidation_index==1
    assert search.index==0 and search.awaiting_forward and search.result['preclose_approach_attempts']==[]
    forward(node,candidate,False);search.forward_complete()
    assert len(queries)==6 and node.grasp_candidate_cartesian_prevalidation[0] is earlier
    assert node.grasp_candidate_cartesian_prevalidation[1][1]==candidate
    assert node.grasp_candidate_prevalidation_index==3


def evidence(monkeypatch):
    node,candidate,clock,_,data=fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    for index in range(3,24):
        clock[0]+=.001;remaining=node.computation_budget.admit('upright_grasp_geometry_screen')
        node.upright_grasp_screen_events.append(dict(index=index,
            decision=upright.classify(data['candidates'][index]),remaining_original_budget_s=remaining,
            budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s']))
    rows=[dict(candidate_id=data['candidates'][e['index']]['candidate_id'],feasible=False,
        upright_inventory_index=e['index'],upright_geometry_screen=e['decision'])
        for e in node.upright_grasp_screen_events if not e['decision']['admitted']]
    result=forward(node,candidate,True);node.open_reverse_branch_search.forward_complete();rows.append(result)
    clock[0]=11.;node.computation_budget.finish(False)
    return dict(upright_grasp_policy=upright.YAW90_POLICY,upright_grasp_spec=upright.contract(upright.YAW90_POLICY),
        upright_grasp_inventory=node.upright_grasp_inventory,upright_grasp_screen_events=node.upright_grasp_screen_events,
        shared_grasp_contract=data['shared_grasp_contract'],grasp_candidate_prevalidation_results=rows,
        computation_budget=node.computation_budget.snapshot(),grasp_candidate_policy='shared_palm_v1',
        loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',open_reverse_branch_policy=reverse.POLICY,
        open_reverse_branch_search_count=1,open_reverse_branch_audits=node.open_reverse_branch_audits,
        private_prediction_events=node.private_prediction_events,grasp_candidate_prevalidation_min_joint_limit_margin=.01,
        execute_trajectories=True,visualize_only_execution=False,post_lift_refresh_policy='none',final_state='FAILED')


def test_independent_yaw90_readback_preserves_failed_task_classification(monkeypatch):
    task=evidence(monkeypatch)
    assert upright.readback_errors(task)==[] and reverse.readback_errors(task)==[]
    assert task['final_state']=='FAILED'


def test_completed_screening_cannot_drop_the_designated_search_audit(monkeypatch):
    task=evidence(monkeypatch)
    task['open_reverse_branch_audits']=[];task['open_reverse_branch_search_count']=0
    assert upright.readback_errors(task)


@pytest.mark.parametrize('damage',('v2','index','candidate','spec','fake_failure'))
def test_independent_yaw90_readback_rejects_policy_or_slot_rebinding(monkeypatch,damage):
    task=evidence(monkeypatch);audit=task['open_reverse_branch_audits'][0]
    if damage=='v2':task['upright_grasp_policy']=upright.SEED_FIRST_POLICY
    elif damage=='index':audit['initial_inventory_index']=0
    elif damage=='candidate':audit['candidate']=deepcopy(task['upright_grasp_inventory'][0][1])
    elif damage=='spec':task['upright_grasp_spec']['initial_inventory_index']=0
    else:audit['original_rejection_check']={}
    assert upright.readback_errors(task) or reverse.readback_errors(task)


def test_yaw90_source_is_distinct_and_keeps_v2_declaration_unchanged():
    from panda_manipulation import upright_yaw90_probe as v3,upright_seed_first_probe as v2
    import capture_controlled_rgbd_snapshot as capture
    old=v2.plan('a'*40,'1'*32);before=deepcopy(old);new=v3.plan('a'*40,'1'*32)
    scene=new['body']['sources'][0]['scene_id']
    binding=capture.planned_source_binding(new,scene,'a'*40)
    assert old==before and new['plan_id']!=old['plan_id']
    assert binding['upright_grasp_policy']==upright.YAW90_POLICY
    assert binding['upright_grasp_spec']['initial_inventory_index']==2
    assert binding['qualification_input_allowed'] is False
    assert binding['upright_grasp_spec']['reverse_seeds']==3
    assert binding['upright_grasp_spec']['original_budget_s']==40.


@pytest.mark.parametrize('backend',('python','native'))
def test_yaw90_policy_needs_separate_diagnostic_reader_admission(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(upright_grasp_policy=upright.YAW90_POLICY)
    assert 'separate diagnostic' in profiles.readback_errors(config,dict(config),backend,profiles.FULL_RESET)[0]
