from copy import deepcopy
from hashlib import sha256
from pathlib import Path

import pytest

from panda_manipulation import grasp_ik_prior as prior,open_reverse_branch as reverse,pick_plan_pipeline as pipeline
from test_upright_grasp import payload
from test_upright_seed_first import fixture as task_fixture,forward

HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]


def value(candidate=None,model='a'*64):
    positions=HOME[:];positions[2]=.25
    return prior.envelope(dict(policy=prior.POLICY,spec=deepcopy(prior.SPEC),model_sha256=model,joint_names=prior.ARM[:],
        positions=positions,candidate=deepcopy(candidate or payload()['candidates'][0]),origin=dict(source_commit='b'*40,
            task_sha256='c'*64,ik_sequence=1,reverse_sequence=2,original_task_state='FAILED')))


def test_prior_is_a_bounded_initial_guess_not_feedback_or_an_executable_state():
    original=value();checked=prior.validate(original,model_sha256='a'*64)
    assert checked==original and checked is not original
    positions=prior.choose(checked,checked['body']['candidate']);positions[0]=1.
    assert checked['body']['positions'][0]==0.
    assert prior.SPEC['historical_feedback'] is False and prior.SPEC['prior_state_executed'] is False
    assert prior.SPEC['maximum_seeds']==3 and prior.SPEC['seed_slot']==1


@pytest.mark.parametrize('damage',['hash','model','count','bool','nan','bound','joints','tilt','origin','spec','frame'])
def test_invalid_or_stale_prior_never_supplies_seed_positions(damage):
    item=value();body=item['body'];model='a'*64
    if damage=='hash':item['prior_id']='0'*64
    elif damage=='model':model='d'*64
    elif damage=='count':body['positions'].pop()
    elif damage=='bool':body['positions'][0]=True
    elif damage=='nan':body['positions'][0]=float('nan')
    elif damage=='bound':body['positions'][0]=10.
    elif damage=='joints':body['joint_names'][0]='panda_joint2'
    elif damage=='tilt':body['candidate']['grasp_pitch_offset_deg']=20.
    elif damage=='origin':body['origin']['reverse_sequence']=False
    elif damage=='spec':body['spec']['prior_state_executed']=True
    else:body['candidate']['grasp_pose']['frame_id']='world'
    if damage not in ('hash','nan'):item=prior.envelope(body)
    with pytest.raises((ValueError,TypeError)):prior.validate(item,model_sha256=model)


@pytest.mark.parametrize('delta,used',[(.009,True),(.011,False)])
def test_prior_is_used_only_inside_its_declared_pose_domain(delta,used):
    item=value();candidate=deepcopy(item['body']['candidate']);candidate['grasp_pose']['position']['x']+=delta
    assert (prior.choose(item,candidate) is not None) is used
    candidate['candidate_id']='foreign'
    assert prior.choose(item,candidate) is None


def captured_task(monkeypatch):
    node,candidate,_,_,_=task_fixture(monkeypatch)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    return dict(final_state='FAILED',open_reverse_branch_audits=node.open_reverse_branch_audits,
        private_prediction_events=node.private_prediction_events)


def test_origin_extraction_preserves_original_task_failure_and_only_accepted_kinematics(monkeypatch):
    task=captured_task(monkeypatch);before=deepcopy(task)
    item=prior.from_task(task,model_sha256='a'*64,source_commit='b'*40,task_sha256='c'*64,attempt_index=0)
    assert task==before and item['body']['origin']['original_task_state']=='FAILED'
    assert item['body']['positions']==HOME


@pytest.mark.parametrize('damage',['rpc','target','state','finger','reverse_start','unaccepted'])
def test_origin_must_bind_accepted_empty_hand_ik_and_reverse_start(monkeypatch,damage):
    task=captured_task(monkeypatch);attempt=task['open_reverse_branch_audits'][0]['attempts'][0]
    event=task['private_prediction_events'][1]
    if damage=='rpc':event['errors']=['service timed out']
    elif damage=='target':event['request']['waypoints'][0]['position']['x']+=.01
    elif damage=='state':event['request']['start_state']['attached_collision_objects']=[{}]
    elif damage=='finger':event['request']['start_state']['joint_state']['position'][-1]=.04
    elif damage=='reverse_start':attempt['reverse']['joint_positions'][0][0]+=.1
    else:attempt['reverse']['success']=False
    with pytest.raises((ValueError,KeyError)):prior.from_task(task,model_sha256='a'*64,source_commit='b'*40,task_sha256='c'*64,attempt_index=0)


def exercised(monkeypatch):
    node,candidate,clock,queries,_=task_fixture(monkeypatch);node.upright_ik_prior=value(candidate)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    first=deepcopy(queries[0]);forward(node,candidate,False);node.open_reverse_branch_search.forward_complete()
    return node,candidate,clock,queries,first


def test_actual_search_preserves_first_seed_and_uses_prior_only_for_second_private_ik(monkeypatch):
    node,_,_,queries,first=exercised(monkeypatch)
    assert len(queries)==6 and list(first.start_state.joint_state.position[:7])==HOME
    second=queries[3];values=dict(zip(second.start_state.joint_state.name,second.start_state.joint_state.position))
    assert [values[name] for name in prior.ARM]==node.upright_ik_prior['body']['positions']
    assert [values[name] for name in ('panda_finger_joint1','panda_finger_joint2')]==[.035,.035]
    assert not second.start_state.attached_collision_objects
    report=node.open_reverse_branch_audits[0]['attempts'][1]
    assert report['ik_seed_origin']==prior.POLICY and report['ik_seed_prior_id']==node.upright_ik_prior['prior_id']
    task=dict(prior.REQUIRED,upright_grasp_policy=node.upright_grasp_policy,upright_ik_prior=node.upright_ik_prior,
        open_reverse_branch_audits=node.open_reverse_branch_audits,private_prediction_events=node.private_prediction_events)
    assert prior.readback_errors(task)==[]
    sequence=report['ik']['private_prediction_sequence']
    task['private_prediction_events'][sequence-1]['request']['start_state']['joint_state']['position'][0]+=.01
    assert prior.readback_errors(task)


def test_prior_cannot_reset_exhausted_budget_or_add_a_fourth_seed(monkeypatch):
    node,candidate,clock,queries,_=task_fixture(monkeypatch);node.upright_ik_prior=value(candidate)
    reverse.try_start_initial(node,candidate,pipeline.normalized_joint_limit_margin)
    clock[0]=51.;forward(node,candidate,False);node.open_reverse_branch_search.forward_complete()
    assert node.failures and len(queries)==3 and node.computation_budget.exhausted


@pytest.mark.parametrize('damage',['label','identity','slot','request_mode','source_phase','sequence'])
def test_independent_prior_reader_rejects_hidden_or_foreign_query_use(monkeypatch,damage):
    node,_,_,_,_=exercised(monkeypatch);report=node.open_reverse_branch_audits[0]['attempts'][1]
    event=node.private_prediction_events[report['ik']['private_prediction_sequence']-1]
    task=dict(prior.REQUIRED,upright_grasp_policy=node.upright_grasp_policy,upright_ik_prior=node.upright_ik_prior,
        open_reverse_branch_audits=node.open_reverse_branch_audits,private_prediction_events=node.private_prediction_events)
    if damage=='label':report.pop('ik_seed_origin')
    elif damage=='identity':report['ik_seed_prior_id']='d'*64
    elif damage=='slot':report['seed_index']=2
    elif damage=='request_mode':event['request']['mode']=2
    elif damage=='source_phase':event['request']['source_phase']='APPROACH_WORLD'
    else:event['sequence']=0
    assert prior.readback_errors(task)


def test_frozen_profiles_do_not_admit_historical_initial_guesses():
    from panda_manipulation import execution_profiles
    assert 'explicit diagnostic' in execution_profiles.readback_errors({},dict(upright_ik_prior=value()),'python')[0]


def test_unrequested_hint_cannot_hide_in_an_unlabelled_audit():
    assert prior.readback_errors(dict(open_reverse_branch_audits=[dict(ik_prior_id=None,
        attempts=[dict(ik_seed_origin=prior.POLICY,ik_seed_prior_id='a'*64)])]))


def test_incomplete_prior_cli_refuses_before_any_launch(monkeypatch,tmp_path,capsys):
    import sys
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
        '--upright-ik-prior-file',str(tmp_path/'not_read.json')])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded prior capture launched'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'IK prior requires guarded controlled capture' in capsys.readouterr().err


@pytest.mark.parametrize('damage',[None,'unqueued','foreign','source_validation'])
def test_continued_seed_uses_acknowledged_approach_source_not_a_fake_ready_phase(monkeypatch,damage):
    node,_,_,_,_=exercised(monkeypatch);audit=node.open_reverse_branch_audits[0]
    report=audit['attempts'][1];event=node.private_prediction_events[report['ik']['private_prediction_sequence']-1]
    event['source_phase']=event['request']['source_phase']='APPROACH_WORLD'
    assert audit['prefix_queued'] is True
    if damage=='unqueued':audit['prefix_queued']=False
    elif damage=='foreign':event['source_phase']=event['request']['source_phase']='ATTACHED_TRANSFER'
    elif damage=='source_validation':event['source_validation_errors']=['owner changed']
    task=dict(prior.REQUIRED,upright_grasp_policy=node.upright_grasp_policy,upright_ik_prior=node.upright_ik_prior,
        open_reverse_branch_audits=node.open_reverse_branch_audits,private_prediction_events=node.private_prediction_events)
    assert bool(prior.readback_errors(task)) is (damage is not None)


def test_collector_canonical_prior_reaches_launch_without_changing_default_commands(monkeypatch,tmp_path):
    from test_benchmark_telemetry import capture_launch
    import run_gazebo_physics_benchmark as runner
    import panda_manipulation.controlled_target_snapshot as snapshot
    monkeypatch.setattr(runner,'stop_gazebo_world',lambda _:None)
    monkeypatch.setattr(snapshot,'load_snapshot',lambda *args:dict(body=dict(world_sha256=sha256(runner.DEFAULT_WORLD_PATH.read_bytes()).hexdigest())))
    model=Path(__file__).resolve().parents[1]/'urdf/panda_balanced.urdf.xacro'
    item=value(model=sha256(model.read_bytes()).hexdigest());encoded=prior.canonical(item)
    options=dict(prior.REQUIRED,upright_grasp_policy='gravity_box_face_seed_first_v2',
        upright_ik_prior_json=encoded,controlled_target_snapshot_file=str(tmp_path/'snapshot.json'),require_clean_shutdown=True,
        gripper_execution_policy='shared_hand_execution_v1',gripper_command_policy='shared_hand_goals_v1',
        grasp_candidate_policy='shared_palm_v1',loaded_path_precheck=True,observe_home_feedback=True,
        perception_mode='rgbd',arm_timing_policy='shared_arm_timing_v1',owned_execute_trajectory=True,
        ompl_pre_place_diagnostic=True,timeout_s=240.)
    command=capture_launch(runner,monkeypatch,tmp_path,False,**options)
    assert command.count('upright_ik_prior_json:='+encoded)==1
