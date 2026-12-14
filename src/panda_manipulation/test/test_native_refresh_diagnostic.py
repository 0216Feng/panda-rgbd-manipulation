"""Bounded diagnostic orchestration fixtures, not physical refresh observations."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
from panda_manipulation import native_refresh_diagnostic as protocol,resumable_experiment as flow
from test_goal_scene_regression import source_grade as goal_source_grade
from test_prospective_scene_suite import COMMIT,RUNTIME
from test_random_regression import task_grade
ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'scripts'))
import run_native_refresh_diagnostic as cli
import capture_controlled_rgbd_snapshot as capture


def source_grade(store,row):
    value=goal_source_grade(SimpleNamespace(base=store.base['body']['parent_plan']),row)
    value['input_binding']['acquisition_binding']=protocol.source_capture_binding(store.base,row['scene_id'])
    return value


def create(tmp_path):return cli.Session.create(tmp_path/'diag',cli.plan(COMMIT,'1'*32,RUNTIME))


def record(store,refresh=0):
    group,key=store.next_slot();row=store.row(group,key);out=store.begin(group,key);out.mkdir(parents=True)
    flow.atomic(out/'fixture.json',dict(unit_fixture=True))
    v=source_grade(store,row) if group=='sources' else dict(task_grade(row,0),native_refresh_count=refresh,refresh_branch_verified=refresh==1)
    store.terminal('RECORDED',verdict=v,return_code=0)


def acquire(store):
    for _ in range(3):record(store)
    corpus=protocol.make_corpus(store.base,store.project(),RUNTIME)
    flow.atomic(store.root/'corpus.json',corpus);store.append('CORPUS',corpus)


def test_matrix_is_fixed_three_sources_three_native_tasks_no_qualification():
    frozen=protocol.plan(COMMIT,'1'*32);b=frozen['body']
    assert len(b['sources'])==len(b['tasks'])==3 and {r['backend'] for r in b['tasks']}=={'native'}
    assert {s['scenario'] for s in b['sources']}=={'positive_y_barrier'}
    assert [s['repetition'] for s in b['sources']]==[1,2,3]
    assert b['qualification_input_allowed'] is b['replacements_allowed'] is False
    binding=capture.planned_source_binding(frozen,b['sources'][0]['scene_id'],COMMIT)
    assert binding['mode']=='diagnostic' and binding['qualification_input_allowed'] is False


@pytest.mark.parametrize('counts,verified',(([0,0,0],0),([0,1,0],1)))
def test_zero_count_success_never_claims_refresh_and_denominator_never_shrinks(tmp_path,counts,verified):
    store=create(tmp_path);store.begin_segment(RUNTIME);acquire(store)
    for count in counts:record(store,count)
    store.append('COMPLETED',{});summary=store.summary()
    assert summary['planned_tasks']==summary['recorded_tasks']==3
    assert summary['backends']['native']['successes']==3 and summary['refresh_verified_trials']==verified
    assert summary['formal_random_gate_passed'] is summary['stable_acceptance_completed'] is False
    assert summary['qualification_input_allowed'] is False and summary['diagnostic_complete'] is True


def test_task_command_is_refresh_diagnostic_only_and_old_source_reuse_fails(tmp_path,monkeypatch):
    store=create(tmp_path);reader=cli.Adapter(store)
    monkeypatch.setattr(cli.base.base.runner,'command',lambda *a:['unit_command'])
    command=reader.command(store,'tasks',store.rows['tasks'][0],tmp_path/'task')
    assert command==['unit_command','--placement-goal-xy','0.5','-0.3','--native-calibration-refresh-policy',protocol.REFRESH]
    row=store.rows['sources'][0];binding=source_grade(store,row)['input_binding']
    binding['acquisition_binding']['mode']='qualification'
    with pytest.raises(ValueError):protocol.validate_binding(binding,row,COMMIT,RUNTIME['selected_sensor_runtime'],store.base)


def test_no_tasks_before_all_sources_and_no_retry_of_recorded_tasks(tmp_path):
    store=create(tmp_path);store.begin_segment(RUNTIME)
    with pytest.raises(ValueError):store.begin('tasks',store.rows['tasks'][0]['case_id'])
    acquire(store);record(store,1)
    with pytest.raises(ValueError):store.begin('tasks',store.rows['tasks'][0]['case_id'])
    journal=store.project();journal['tasks'][0]['verdict']['native_refresh_count']=0
    with pytest.raises(ValueError):protocol.validate_journal(store.base,journal)


def test_real_boundary_pause_resume_skips_finished_source_and_task(tmp_path,monkeypatch):
    store=create(tmp_path);reader=cli.Adapter(store);calls=[]
    monkeypatch.setattr(reader,'current_identity',lambda *a:deepcopy(RUNTIME))
    def grade(store,group,row,out,code):
        return source_grade(store,row) if group=='sources' else dict(task_grade(row,0),native_refresh_count=1,refresh_branch_verified=True)
    monkeypatch.setattr(reader,'grade',grade)
    def invoke(command,cwd,out,log,tag,pause):
        out.mkdir(parents=True);flow.atomic(out/'result.json',dict(unit_fixture=True));log.write_text('unit result')
        calls.append(out)
        if len(calls)==4:store.request_pause('boundary','unit boundary');pause()
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli.base.base.runner,'run_collector',invoke)
    assert cli.base.base.runner.run(store,adapter=reader)==75
    assert cli.base.base.runner.run(store,resume=True,adapter=reader)==0
    assert len(calls)==len(set(calls))==6


def test_missing_terminal_count_is_retained_as_unknown_failure_not_zero_or_retried(tmp_path):
    store=create(tmp_path);store.begin_segment(RUNTIME);acquire(store)
    group,key=store.next_slot();out=store.begin(group,key);out.mkdir(parents=True)
    flow.atomic(out/'fixture.json',dict(unit_incomplete_terminal=True))
    value=dict(task_grade(store.row(group,key),1),passed=False,integrity_verified=False,
        native_refresh_count=None,refresh_branch_verified=False)
    store.terminal('RECORDED',verdict=value,return_code=1)
    store.append('HALTED',dict(reason='unit missing terminal retained'))
    summary=store.summary()
    assert summary['recorded_tasks']==1 and summary['task_unrun']==2 and summary['refresh_verified_trials']==0
    assert store.row(group,key)['verdict']['native_refresh_count'] is None
