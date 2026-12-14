"""Geometry/queue/conditioning checks; synthetic fixtures are not physics trials."""
from copy import deepcopy
from types import SimpleNamespace as NS
import pytest

from panda_manipulation import upright_grasp as upright,open_reverse_branch as reverse
from panda_manipulation.computation_budget import ComputationBudget
from panda_manipulation.shared_grasp_candidates import shared_payload
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion


def payload():
    pose=lambda x,y:PoseSpec('panda_link0',Vector3(x,y,.04),Quaternion(0.,0.,0.,1.))
    return shared_payload(pose(.55,0.),pose(.5,-.3),'shared_nominal_geometry_v1')


def fixture():
    data=payload();clock=[0.];budget=ComputationBudget(lambda:clock[0]);budget.start();clock[0]=1.
    node=NS(active=True,upright_grasp_policy=upright.POLICY,upright_grasp_inventory=None,upright_grasp_screen_events=[],
        shared_grasp_contract=deepcopy(data['shared_grasp_contract']),
        grasp_candidate_prevalidation_candidates=[(c['orientation_yaw_offset_deg'],deepcopy(c)) for c in data['candidates']],
        grasp_candidate_prevalidation_index=0,grasp_candidate_prevalidation_results=[],computation_budget=budget,failures=[])
    node.finish_failed=lambda why:(node.failures.append(why),setattr(node,'active',False))
    return node,clock


def screened(finish=True, fixed=None):
    node,clock=fixture();before=deepcopy(node.grasp_candidate_prevalidation_candidates)
    node.fixed_grasp_planning_candidate_id=fixed
    while node.grasp_candidate_prevalidation_index<24 and node.active:
        if upright.screen_queue(node):
            c=node.grasp_candidate_prevalidation_candidates[node.grasp_candidate_prevalidation_index][1]
            node.grasp_candidate_prevalidation_results.append(dict(candidate_id=c['candidate_id'],feasible=True))
            node.grasp_candidate_prevalidation_index+=1
        clock[0]+=.001
    assert not node.failures and before==node.grasp_candidate_prevalidation_candidates
    if finish:
        clock[0]+=1.;node.computation_budget.finish(False)
    task=dict(upright_grasp_policy=upright.POLICY,upright_grasp_spec=deepcopy(upright.SPEC),
        upright_grasp_inventory=node.upright_grasp_inventory,upright_grasp_screen_events=node.upright_grasp_screen_events,
        shared_grasp_contract=node.shared_grasp_contract,grasp_candidate_prevalidation_results=node.grasp_candidate_prevalidation_results,
        computation_budget=node.computation_budget.snapshot(),grasp_candidate_policy='shared_palm_v1',
        open_reverse_branch_policy=reverse.POLICY,loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
        execute_trajectories=True,visualize_only_execution=False,post_lift_refresh_policy='none',final_state='FAILED')
    if fixed is not None:
        task.update(fixed_grasp_planning_candidate_id=fixed,enable_geometric_hint_lift_screen=True,
                    grasp_selection_policy='diagnostic_fixed_upright_yaw0_v1')
    return node,task


def test_real_shared_inventory_retains_four_gravity_and_face_aligned_candidates():
    data=payload();before=deepcopy(data);selected=[c for c in data['candidates'] if upright.classify(c)['admitted']]
    assert len(selected)==4 and [c['orientation_yaw_offset_deg'] for c in selected]==[0.,90.,180.,270.]
    assert all(c['grasp_pitch_offset_deg']==0. for c in selected) and data==before


@pytest.mark.parametrize('fault',('frame','nan','zero_quaternion','pitch_bool','missing_object','identity'))
def test_bad_geometry_is_not_a_silently_filtered_valid_candidate(fault):
    candidate=deepcopy(payload()['candidates'][0])
    if fault=='frame':candidate['grasp_pose']['frame_id']='camera'
    elif fault=='nan':candidate['grasp_pose']['position']['x']=float('nan')
    elif fault=='zero_quaternion':candidate['grasp_pose']['orientation']=dict(x=0.,y=0.,z=0.,w=0.)
    elif fault=='pitch_bool':candidate['grasp_pitch_offset_deg']=False
    elif fault=='missing_object':del candidate['object_pose']
    else:candidate['candidate_id']=''
    with pytest.raises((ValueError,KeyError)):upright.classify(candidate)


def test_iterative_screening_retains_all_denominators_and_charges_original_budget():
    node,task=screened()
    assert len(task['upright_grasp_screen_events'])==len(task['grasp_candidate_prevalidation_results'])==24
    assert sum(e['decision']['admitted'] for e in task['upright_grasp_screen_events'])==4
    assert len([r for r in task['grasp_candidate_prevalidation_results'] if 'upright_geometry_screen' in r])==20
    assert len([e for e in node.computation_budget.events if e['kind']=='start'])==1
    assert upright.readback_errors(task)==[] and task['final_state']=='FAILED'


def test_fixed_hint_plans_only_declared_grasp_without_hiding_inventory():
    identifier='shared_palm_v1_pitch+0_yaw00'
    node,task=screened(fixed=identifier)
    events=task['upright_grasp_screen_events']
    assert len(events)==len(task['grasp_candidate_prevalidation_results'])==24
    assert sum(row['decision']['admitted'] for row in events)==4
    assert [row['decision']['candidate_id'] for row in events if row['planning_admitted']]==[identifier]
    assert not upright.screened_candidate(node,payload()['candidates'][2])
    assert not upright.readback_errors(task)
    events[2]['planning_admitted']=True
    assert upright.readback_errors(task)


@pytest.mark.parametrize('fault',('inventory','yaw','index','budget','modified_after_start','end_skipped','boolean_cursor'))
def test_screening_fails_before_any_planning_for_invalid_inventory_or_budget(fault):
    node,clock=fixture()
    if fault=='inventory':node.grasp_candidate_prevalidation_candidates.pop()
    elif fault=='yaw':node.grasp_candidate_prevalidation_candidates[0]=(99.,node.grasp_candidate_prevalidation_candidates[0][1])
    elif fault=='index':node.grasp_candidate_prevalidation_index=1
    elif fault=='budget':clock[0]=41.
    elif fault=='end_skipped':node.grasp_candidate_prevalidation_index=24
    elif fault=='boolean_cursor':node.grasp_candidate_prevalidation_index=True
    else:
        assert upright.screen_queue(node)
        node.grasp_candidate_prevalidation_candidates[0][1]['grasp_pose']['position']['x']+=.001
    assert not upright.screen_queue(node) and node.failures


@pytest.mark.parametrize('fault',('inventory','decision','index','budget','hidden','promoted','refresh','route','selected','partial'))
def test_independent_screening_replay_rejects_changed_or_missing_evidence(fault):
    _,task=screened()
    if fault=='inventory':task['upright_grasp_inventory'].pop()
    elif fault=='decision':task['upright_grasp_screen_events'][0]['decision']['admitted']=False
    elif fault=='index':task['upright_grasp_screen_events'][0]['index']=True
    elif fault=='budget':task['upright_grasp_screen_events'][0]['remaining_original_budget_s']=40.
    elif fault=='hidden':task['grasp_candidate_prevalidation_results']=[r for r in task['grasp_candidate_prevalidation_results'] if not r.get('upright_inventory_index')==1]
    elif fault=='promoted':next(r for r in task['grasp_candidate_prevalidation_results'] if 'upright_geometry_screen' in r)['feasible']=True
    elif fault=='refresh':task['post_lift_refresh_policy']='python_post_lift_owned_refresh_v1'
    elif fault=='route':task['loaded_reverse_branch_policy']='none'
    elif fault=='selected':task.update(final_state='SUCCESS',selected_grasp_candidate_id='shared_palm_v1_pitch-20_yaw00')
    else:task.update(final_state='SUCCESS',selected_grasp_candidate_id=task['upright_grasp_screen_events'][0]['decision']['candidate_id']);task['upright_grasp_screen_events'].pop()
    assert upright.readback_errors(task)


def test_default_reader_refuses_unrequested_screening():
    assert upright.readback_errors({})==[]
    assert upright.readback_errors(dict(upright_grasp_inventory=[]))
    assert upright.readback_errors(dict(upright_grasp_screen_events=[{}]))


def test_real_published_schema_replays_without_internal_candidate_copies():
    from panda_manipulation.pick_plan_pipeline import grasp_candidate_report
    _,task=screened()
    task['grasp_candidate_prevalidation_results']=[grasp_candidate_report(row) for row in task['grasp_candidate_prevalidation_results']]
    assert all('candidate' not in row for row in task['grasp_candidate_prevalidation_results'])
    assert upright.readback_errors(task)==[]
    filtered=next(row for row in task['grasp_candidate_prevalidation_results'] if 'upright_inventory_index' in row)
    filtered['upright_inventory_index']+=1
    assert upright.readback_errors(task)


def test_internal_candidate_if_present_still_must_match_frozen_inventory():
    _,task=screened()
    filtered=next(row for row in task['grasp_candidate_prevalidation_results'] if 'upright_inventory_index' in row)
    filtered['candidate']['grasp_pose']['position']['x']+=.001
    assert upright.readback_errors(task)


def bind_screening(node):
    _,task=screened()
    node.upright_grasp_inventory=deepcopy(task['upright_grasp_inventory'])
    node.upright_grasp_screen_events=deepcopy(task['upright_grasp_screen_events'])
    candidate=payload()['candidates'][0]
    if hasattr(node,'private_prediction_events'):
        node.private_prediction_events[0]['request']['header']['frame_id']=candidate['grasp_pose']['frame_id']
        node.private_prediction_events[0]['request']['waypoints']=[dict(position=candidate[k]['position'],orientation=candidate[k]['orientation'])
            for k in ('pre_grasp_pose','grasp_pose')]


@pytest.mark.parametrize('fault',('none','default','tilt','diagonal','source','second'))
def test_upright_geometry_uses_same_typed_one_shot_reverse_gate(fault):
    from test_open_reverse_branch import fixture as reverse_fixture
    node,_,result,_,_=reverse_fixture();candidate=deepcopy(payload()['candidates'][0])
    node.upright_grasp_policy=upright.POLICY
    bind_screening(node)
    if fault=='default':node.upright_grasp_policy='none'
    elif fault=='tilt':candidate=deepcopy(payload()['candidates'][8])
    elif fault=='diagonal':candidate=deepcopy(payload()['candidates'][1])
    elif fault=='source':node.private_prediction_events[0]['source_validation_errors']=['changed']
    elif fault=='second':node.open_reverse_branch_search_count=1
    assert reverse.eligible(node,candidate,result) is (fault=='none')


def test_upright_search_preserves_seed_cap_fingers_and_forward_revalidation(monkeypatch):
    from test_open_reverse_branch import fixture as reverse_fixture,fake_client
    node,_,result,response,_=reverse_fixture();candidate=deepcopy(payload()['candidates'][0])
    node.upright_grasp_policy=upright.POLICY;result['candidate_id']=candidate['candidate_id']
    bind_screening(node)
    client,queries=fake_client(node,response);monkeypatch.setattr(reverse,'call_prediction',client)
    assert reverse.try_start(node,candidate,result,lambda *args:.2)
    assert [q.mode for q in queries]==[0,1,2] and not node.completed
    assert node.open_reverse_branch_search.awaiting_forward
    assert node.open_reverse_branch_audits[0]['upright_grasp_policy']==upright.POLICY
    assert node.open_reverse_branch_search_count==1


def test_new_source_purpose_binds_geometry_policy_without_claiming_qualification():
    from panda_manipulation import upright_grasp_probe as protocol
    import capture_controlled_rgbd_snapshot as capture
    frozen=protocol.plan('a'*40,'1'*32);scene=frozen['body']['sources'][0]['scene_id']
    binding=capture.planned_source_binding(frozen,scene,'a'*40)
    assert len(frozen['body']['sources'])==len(frozen['body']['tasks'])==1
    assert binding['upright_grasp_policy']==upright.POLICY and binding['post_lift_refresh_policy']=='none'
    assert binding['qualification_input_allowed'] is False
    bad=deepcopy(frozen);bad['body']['upright_grasp_spec']['reverse_seeds']=4
    with pytest.raises(ValueError):protocol.source_capture_binding(bad,scene)


@pytest.mark.parametrize('backend',('native','python'))
def test_normal_profile_readers_do_not_inherit_upright_admission(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(upright_grasp_policy=upright.POLICY)
    assert 'separate diagnostic' in profiles.readback_errors(config,dict(config),backend,profiles.FULL_RESET)[0]


def test_existing_private_reader_admission_cannot_accept_upright_policy(tmp_path):
    import run_fixed_regression as reader
    from panda_manipulation import resumable_experiment as flow
    for name,value in (('result.json',{}),('source_manifest.json',{}),('cleanup.json',{}),
            ('experiment_config.json',dict(upright_grasp_policy=upright.POLICY,upright_grasp_spec=upright.SPEC))):
        flow.atomic(tmp_path/name,value)
    result=reader.grade_capture(tmp_path,'python','a'*40,{},allow_open_reverse=True,allow_private_loaded=True)
    assert not result['passed'] and any('upright grasp cannot qualify' in error for error in result['errors'])


def test_valid_current_slot_is_not_screened_twice_or_given_a_new_budget():
    node,_=fixture();assert upright.screen_queue(node)
    events=deepcopy(node.upright_grasp_screen_events)
    assert upright.screen_queue(node) and node.upright_grasp_screen_events==events
    assert sum(e['kind']=='start' for e in node.computation_budget.events)==1


def test_boolean_contract_cannot_relabel_search_limits():
    value=deepcopy(upright.SPEC);value['reverse_activations']=True
    assert not upright.spec_matches(value)


def test_inactive_screening_does_not_append_or_plan():
    node,_=fixture();node.active=False
    assert not upright.screen_queue(node) and not node.upright_grasp_screen_events


@pytest.mark.parametrize('fault',('pose','unscreened','filtered','metadata'))
def test_conditioning_cannot_change_geometry_or_bypass_the_recorded_screen(fault):
    node,_=fixture();bind_screening(node);candidate=deepcopy(payload()['candidates'][0])
    if fault=='pose':candidate['grasp_pose']['position']['x']+=.001
    elif fault=='unscreened':node.upright_grasp_screen_events=[]
    elif fault=='filtered':candidate=deepcopy(payload()['candidates'][8])
    else:candidate['orientation_yaw_offset_deg']=90.
    assert not upright.screened_candidate(node,candidate)


def test_upright_gate_rejects_a_failure_from_another_candidate_waypoint():
    from test_open_reverse_branch import fixture as reverse_fixture
    node,_,result,_,_=reverse_fixture();node.upright_grasp_policy=upright.POLICY;bind_screening(node)
    candidate=deepcopy(payload()['candidates'][0])
    assert reverse.eligible(node,candidate,result)
    node.private_prediction_events[0]['request']['waypoints'][0]['position']['x']+=.001
    assert not reverse.eligible(node,candidate,result)


def test_complete_upright_conditioning_has_independent_geometry_and_reverse_readback(monkeypatch):
    from test_open_reverse_branch import fixture as reverse_fixture,fake_client,HOME,PRECLOSE,ARM,FINGERS
    node,_,result,response,clock=reverse_fixture();data=payload();candidate=deepcopy(data['candidates'][0])
    inventory=[(c['orientation_yaw_offset_deg'],deepcopy(c)) for c in data['candidates']]
    node.upright_grasp_policy=upright.POLICY;node.upright_grasp_inventory=inventory;node.upright_grasp_screen_events=[]
    rows=[]
    for index,(_,item) in enumerate(inventory):
        clock[0]+=.001;remaining=node.computation_budget.admit('upright_grasp_geometry_screen');decision=upright.classify(item)
        node.upright_grasp_screen_events.append(dict(index=index,decision=decision,remaining_original_budget_s=remaining,
            budget_checked_monotonic_s=node.computation_budget.events[-1]['monotonic_s']))
        if not decision['admitted']:
            rows.append(dict(candidate_id=item['candidate_id'],candidate=deepcopy(item),feasible=False,upright_inventory_index=index,upright_geometry_screen=decision))
    first=node.private_prediction_events[0]['request']
    first['header']['frame_id']='panda_link0'
    first['waypoints']=[dict(position=candidate[k]['position'],orientation=candidate[k]['orientation']) for k in ('pre_grasp_pose','grasp_pose')]
    result['candidate_id']=candidate['candidate_id'];node.complete_grasp_cartesian_candidate=rows.append
    client,_=fake_client(node,response);monkeypatch.setattr(reverse,'call_prediction',client)
    assert reverse.try_start(node,candidate,result,lambda *args:.2)
    query=deepcopy(first);query['start_state']['joint_state']['position']=HOME+[.035,.035]
    sequence=len(node.private_prediction_events)+1
    node.private_prediction_events.append(dict(sequence=sequence,mode=1,phase='READY_WORLD',executed=False,
        fraction=1.,request=query,errors=[],source_validation_errors=[],source_acquisition_report=dict(valid=True)))
    check=dict(PRECLOSE,success=True,executed=False,fraction=1.,reason='complete synthetic forward check',private_prediction_sequence=sequence,
        endpoint_joint_names=list(ARM+FINGERS),endpoint_joint_positions=HOME+[.035,.035],trajectory_end_names=list(ARM),trajectory_end_positions=HOME)
    result['preclose_approach_check']=check;result['preclose_approach_attempts'].append(check)
    result.update(feasible=True,preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True)
    node.open_reverse_branch_search.forward_complete();clock[0]=11.;node.computation_budget.finish(False)
    task=dict(upright_grasp_policy=upright.POLICY,upright_grasp_spec=deepcopy(upright.SPEC),upright_grasp_inventory=inventory,
        upright_grasp_screen_events=node.upright_grasp_screen_events,shared_grasp_contract=data['shared_grasp_contract'],
        grasp_candidate_prevalidation_results=rows,computation_budget=node.computation_budget.snapshot(),
        grasp_candidate_policy='shared_palm_v1',loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',
        open_reverse_branch_policy=reverse.POLICY,open_reverse_branch_search_count=1,open_reverse_branch_audits=node.open_reverse_branch_audits,
        private_prediction_events=node.private_prediction_events,grasp_candidate_prevalidation_min_joint_limit_margin=.01,
        execute_trajectories=True,visualize_only_execution=False,post_lift_refresh_policy='none',final_state='FAILED')
    assert upright.readback_errors(task)==[]
    assert reverse.readback_errors(task)==[]


def test_repeated_slot_still_cannot_admit_work_after_original_budget_exhaustion():
    node,clock=fixture();assert upright.screen_queue(node)
    clock[0]=41.
    assert not upright.screen_queue(node) and node.failures


@pytest.mark.parametrize('index,allowed',((0,True),(1,False),(8,False)))
def test_every_physical_or_recovery_close_requires_gravity_and_face_alignment(index,allowed):
    node,_=screened(finish=False);node.candidate=deepcopy(payload()['candidates'][index]);node.gripper_command_history=[]
    node.upright_grasp_execution_checks=[]
    assert upright.before_close(node,'gripper_closed') is allowed
    assert bool(node.failures) is not allowed
    assert node.upright_grasp_execution_checks[0]['decision']['admitted'] is allowed


def test_unrequested_physical_geometry_checks_are_not_ignored():
    assert upright.readback_errors(dict(upright_grasp_execution_checks=[{}]))


def test_physical_close_cannot_skip_the_initial_inventory_screen():
    node,_=fixture();node.candidate=deepcopy(payload()['candidates'][0]);node.gripper_command_history=[]
    node.upright_grasp_execution_checks=[]
    assert not upright.before_close(node,'gripper_closed') and node.failures


@pytest.mark.parametrize('fault',('none','missing','index','candidate','stage','rejected'))
def test_physical_close_history_is_independently_bound_to_actual_grasp_geometry(fault):
    node,task=screened(finish=False);node.candidate=deepcopy(payload()['candidates'][0])
    node.gripper_command_history=[dict(stage='gripper_open')];node.upright_grasp_execution_checks=[]
    assert upright.before_close(node,'gripper_closed')
    node.gripper_command_history.append(dict(stage='gripper_closed'))
    clock=node.computation_budget.clock;node.computation_budget.clock=lambda:clock()+1.
    node.computation_budget.finish(False)
    task.update(upright_grasp_execution_checks=node.upright_grasp_execution_checks,
        gripper_command_history=node.gripper_command_history,computation_budget=node.computation_budget.snapshot(),
        final_state='SUCCESS',selected_grasp_candidate_id=node.candidate['candidate_id'])
    check=task['upright_grasp_execution_checks'][0]
    if fault=='missing':task['upright_grasp_execution_checks']=[]
    elif fault=='index':check['command_history_index']=0
    elif fault=='candidate':check['candidate']['grasp_pose']['orientation']=dict(x=0.,y=0.,z=0.,w=1.)
    elif fault=='stage':check['stage']='gripper_open'
    elif fault=='rejected':check['errors']=['rejected']
    errors=upright.readback_errors(task)
    assert bool(errors) is (fault!='none')
