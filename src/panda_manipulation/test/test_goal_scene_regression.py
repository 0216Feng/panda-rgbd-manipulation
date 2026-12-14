"""Protocol fixtures only; do not count these as robot observations."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
from panda_manipulation import goal_scene_regression as goal,prospective_scene_regression as old,execution_profiles as profiles
from panda_manipulation import resumable_experiment as flow,object_placement_goal
from test_prospective_scene_suite import RUNTIME,COMMIT,source_grade as legacy_source_grade
from test_random_regression import task_grade

ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'scripts'))
import run_explicit_goal_suite as cli
import run_prospective_scene_suite as legacy
import capture_controlled_rgbd_snapshot as collector


def source_grade(store,row,code=0):
    value=legacy_source_grade(SimpleNamespace(base=store.base['body']['parent_plan']),row,code)
    value['input_binding']['acquisition_binding']=goal.source_capture_binding(store.base,row['scene_id'])
    return value


@pytest.mark.parametrize('family,count',(('fixed',20),('obstacle',60)))
def test_separate_plan_binds_goal_without_changing_old_schedule_or_limits(family,count):
    before=old.plan(COMMIT,family,'cohort','1'*32)
    new=goal.plan(COMMIT,family,'cohort','1'*32)
    assert old.plan(COMMIT,family,'cohort','1'*32)==before
    assert new['body']['parent_plan']==before and new['plan_id']!=before['plan_id']
    assert new['body']['tasks']==before['body']['tasks'] and len(new['body']['tasks'])==count
    assert new['body']['placement_goal_xy']==[.5,-.3]
    new['body']['placement_goal_xy'][0]=.45
    with pytest.raises(ValueError):goal.initial_journal(new)


def test_collector_accepts_new_purpose_and_rejects_old_goal_or_commit():
    p=goal.plan(COMMIT,'obstacle');scene=p['body']['sources'][0]['scene_id']
    binding=collector.planned_source_binding(p,scene,COMMIT)
    assert binding==goal.source_capture_binding(p,scene) and binding['placement_goal_xy']==[.5,-.3]
    with pytest.raises(ValueError):collector.planned_source_binding(p,scene,'b'*40)


def test_commands_bind_same_goal_in_both_backends_and_no_goal_in_source_capture(tmp_path):
    store=cli.Session.create(tmp_path/'goal',cli.plan(COMMIT,'obstacle','qualification','1'*32,RUNTIME))
    reader=cli.Adapter(store)
    assert '--placement-goal-xy' not in reader.command(store,'sources',store.rows['sources'][0],tmp_path/'source')
    for row in store.rows['tasks']:
        command=reader.command
        # Frozen corpus lookup is unrelated to the argument forwarding under test.
        from unittest.mock import patch
        with patch.object(legacy.runner,'command',return_value=['unit_command']):
            assert command(store,'tasks',row,tmp_path/'out')==['unit_command','--placement-goal-xy','0.5','-0.3']


def test_corpus_retains_actual_goal_bound_inputs_without_mutating_legacy_projection(tmp_path):
    store=cli.Session.create(tmp_path/'goal',cli.plan(COMMIT,'obstacle','qualification','1'*32,RUNTIME))
    store.begin_segment(RUNTIME)
    for row in store.rows['sources']:
        directory=store.begin('sources',row['scene_id']);directory.mkdir(parents=True)
        flow.atomic(directory/'fixture.json',dict(unit_fixture=True))
        store.terminal('RECORDED',verdict=source_grade(store,row),return_code=0)
    journal=store.project();before=deepcopy(journal)
    corpus=goal.make_corpus(store.base,journal,RUNTIME)
    assert journal==before and len(corpus['body']['inputs'])==3
    assert all(v['acquisition_binding']['policy']==goal.SOURCE_BINDING_POLICY for v in corpus['body']['inputs'])
    bad=deepcopy(journal);bad['sources'][0]['verdict']['input_binding']['acquisition_binding']['placement_goal_xy']=[.45,-.08]
    with pytest.raises(ValueError):goal.make_corpus(store.base,bad,RUNTIME)


def test_real_dispatch_loop_can_pause_resume_goal_session_without_repeating_results(tmp_path,monkeypatch):
    store=cli.Session.create(tmp_path/'goal',cli.plan(COMMIT,'fixed','qualification','1'*32,RUNTIME));reader=cli.Adapter(store)
    calls=[]
    monkeypatch.setattr(reader,'current_identity',lambda *a:deepcopy(RUNTIME))
    monkeypatch.setattr(reader,'grade',lambda store,group,row,output,code:source_grade(store,row,code) if group=='sources' else task_grade(row,code))
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);flow.atomic(output/'result.json',dict(unit_fixture=True));log.write_text('unit result')
        calls.append(output)
        if len(calls)==2:store.request_pause('boundary','unit pause');pause()
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(legacy.runner,'run_collector',invoke)
    assert legacy.runner.run(store,adapter=reader)==75
    assert legacy.runner.run(store,resume=True,adapter=reader)==0
    assert len(calls)==len(set(calls))==3 and store.state=='COMPLETED'
    assert {v['gate'] for v in store.summary()['backends'].values()}=={'DEVELOPMENT_PASS_GOAL'}
    assert store.summary()['stable_acceptance_completed'] is store.summary()['prospective_suite_limits_met'] is False


@pytest.mark.parametrize('backend',('native','python'))
def test_three_dimensional_settling_error_cannot_be_replaced_by_xy(backend):
    admitted=object_placement_goal.admit(ROOT/'src/panda_manipulation/worlds/panda_table.sdf',ROOT/'src/panda_manipulation/urdf/panda_gz.urdf.xacro',[.5,-.3])
    assert admitted['settled_center_world']==[.5,-.3,.76]
    task={'place_goal_base_m':[.5,-.3,.041]} if backend=='native' else {'shared_grasp_contract':{'place_center':{'position':dict(x=.5,y=-.3,z=.041)}}}
    physical=dict(final_pose=[.5,-.3,.763],place_error_m=.003) if backend=='native' else dict(final_x=.5,final_y=-.3,final_z=.763,place_error_m=.003)
    assert not object_placement_goal.readback_errors(backend,admitted,task,physical)
    physical['place_error_m']=0.
    assert object_placement_goal.readback_errors(backend,admitted,task,physical)


def test_old_reader_cannot_consume_new_session(tmp_path):
    store=cli.Session.create(tmp_path/'goal',cli.plan(COMMIT,'fixed','qualification','1'*32,RUNTIME))
    with pytest.raises(ValueError):legacy.Session(store.root)
    with pytest.raises(ValueError):cli.Session.create(tmp_path/'bad',legacy.plan(COMMIT,'fixed','qualification','1'*32,RUNTIME))


def test_cohort_failure_denominator_and_new_gate_never_award_legacy_gate(tmp_path):
    reference=dict(directory='/unit/qualification',plan_id='2'*64,head_event_id='3'*64)
    store=cli.Session.create(tmp_path/'cohort',cli.plan(COMMIT,'fixed','cohort','1'*32,RUNTIME,qualification=reference))
    store.begin_segment(RUNTIME)
    for row in store.rows['sources']:
        output=store.begin('sources',row['scene_id']);output.mkdir(parents=True)
        flow.atomic(output/'fixture.json',dict(unit_fixture=True))
        store.terminal('RECORDED',verdict=source_grade(store,row),return_code=0)
    corpus=goal.make_corpus(store.base,store.project(),RUNTIME);flow.atomic(store.root/'corpus.json',corpus);store.append('CORPUS',corpus)
    failed=False
    while store.next_slot():
        group,key=store.next_slot();row=store.row(group,key)
        code=1 if row['backend']=='python' and not failed else 0
        if code:failed=True
        output=store.begin(group,key);output.mkdir(parents=True);flow.atomic(output/'fixture.json',dict(unit_fixture=True))
        store.terminal('RECORDED',verdict=task_grade(row,code),return_code=code)
    store.append('COMPLETED',{});result=store.summary()
    assert result['planned_tasks']==result['recorded_tasks']==20 and result['backends']['python']['failures']==1
    assert result['explicit_goal_suite_limits_met'] is True
    assert result['prospective_suite_limits_met'] is result['formal_random_gate_passed'] is result['old_v1_gate_awarded'] is result['stable_acceptance_completed'] is False


def test_independent_qualification_replay_requires_all_records(tmp_path,monkeypatch):
    store=cli.Session.create(tmp_path/'qual',cli.plan(COMMIT,'fixed','qualification','1'*32,RUNTIME));reader=cli.Adapter(store)
    monkeypatch.setattr(reader,'current_identity',lambda *a:deepcopy(RUNTIME))
    fake_grade=lambda store,group,row,output,code:source_grade(store,row,code) if group=='sources' else task_grade(row,code)
    monkeypatch.setattr(reader,'grade',fake_grade)
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);flow.atomic(output/'result.json',dict(unit_fixture=True));log.write_text('unit only')
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(legacy.runner,'run_collector',invoke)
    assert legacy.runner.run(store,adapter=reader)==0
    calls=[]
    monkeypatch.setattr(legacy.runner,'verify_inputs',lambda *a:None)
    def replay(self,store,group,row,output,code):
        calls.append(group);return fake_grade(store,group,row,output,code)
    monkeypatch.setattr(cli.Adapter,'grade',replay)
    assert cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET,'fixed')['plan_id']==store.plan['plan_id']
    assert calls==['sources','tasks','tasks']
    with pytest.raises(ValueError):cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET,'obstacle')
    monkeypatch.setattr(cli.Adapter,'grade',lambda *a:dict(passed=False))
    with pytest.raises(ValueError):cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET,'fixed')
