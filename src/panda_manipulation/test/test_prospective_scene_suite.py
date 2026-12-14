"""Preregistered orchestration fixtures; none are physical observations."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import sys

import pytest
from panda_manipulation import prospective_scene_regression as protocol,regression_scene as scene
from panda_manipulation import regression_cohorts as original,sensor_regression,execution_profiles as profiles,resumable_experiment as flow
from test_random_regression import RUNTIME as BASE_RUNTIME,task_grade

ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'scripts'))
import run_prospective_scene_suite as cli
COMMIT='a'*40
RUNTIME=dict(deepcopy(BASE_RUNTIME),source_commit=COMMIT,dirty='')
REFERENCE=dict(directory='/unit/qualification',plan_id='2'*64,head_event_id='3'*64)


def source_grade(store,row,code=0):
    sensor=RUNTIME['selected_sensor_runtime'];definition=scene.definition(row['scene_id'])
    record=dict(definition,policy=scene.POLICY,parent_protocol_id=sensor_regression.protocol_manifest()['manifest_id'],
        base_world_sha256=original.SPEC['fixed_world_sha256'],scene_world_sha256='c'*64,
        setup_truth_used_for_planner_target=False,formal_cohort_qualified=False)
    context=protocol.envelope(dict(policy=scene.CAPTURE_POLICY,scene=record,snapshot_id='d'*64,
        derived_world_sha256='e'*64,sensor_runtime=deepcopy(sensor),source_capture_commit=COMMIT,
        scope='single development capture; unchanged limits, no random/obstacle gate awarded'),'context_id')
    binding=dict(scene_id=row['scene_id'],snapshot_id='d'*64,world_sha256='e'*64,context=context,
        files_sha256={name:'f'*64 for name in protocol.SOURCE_FILES},acquisition_binding=protocol.source_capture_binding(store.base,row['scene_id']))
    return dict(passed=code==0,integrity_verified=True,errors=[] if code==0 else ['fixture source failed'],input_binding=binding)


def make(tmp_path,family='fixed',mode='qualification',qualification=None):
    return cli.Session.create(tmp_path/'session',cli.plan(COMMIT,family,mode,'1'*32,RUNTIME,qualification=qualification))


def record(store,code=0):
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    flow.atomic(output/'result.json',dict(unit_fixture=True))
    row=store.row(group,slot);verdict=source_grade(store,row,code) if group=='sources' else task_grade(row,code)
    store.terminal('RECORDED',verdict=verdict,return_code=code)


def acquire(store):
    while store.next_slot() and store.next_slot()[0]=='sources':record(store)
    corpus=protocol.make_corpus(store.base,store.project(),RUNTIME);flow.atomic(store.root/'corpus.json',corpus);store.append('CORPUS',corpus)


@pytest.mark.parametrize('family,sources,tasks',(('fixed',10,20),('obstacle',30,60)))
def test_cohort_counts_order_limits_and_qualification_are_declared_before_dispatch(family,sources,tasks):
    value=protocol.plan(COMMIT,family,'cohort','1'*32)
    assert len(value['body']['sources'])==sources and len(value['body']['tasks'])==tasks
    expected=original.matrix(family)
    assert [r['case_id'] for r in value['body']['tasks']]==[r['case_id'] for r in expected]
    numeric=value['body']['protocol']['body']['numeric_spec']
    for key in ('fixed_required','obstacle_per_backend','obstacle_family_required','minimum_lift_m',
            'maximum_place_error_m','maximum_final_tilt_deg','maximum_unverified_cleanup','maximum_unexplained_controller_failures'):
        assert numeric[key]==original.SPEC[key]
    qualifier=protocol.plan(COMMIT,family,'qualification','2'*32)
    assert len(qualifier['body']['sources'])==(1 if family=='fixed' else 3)
    assert len(qualifier['body']['tasks'])==(2 if family=='fixed' else 6)
    assert qualifier['plan_id']!=value['plan_id']


@pytest.mark.parametrize('family',protocol.FAMILIES)
def test_completed_qualification_is_a_development_gate_only(tmp_path,family):
    store=make(tmp_path,family);store.begin_segment(RUNTIME);acquire(store)
    while store.next_slot():record(store)
    store.append('COMPLETED',{});value=store.summary()
    assert {r['gate'] for r in value['backends'].values()}=={'DEVELOPMENT_PASS_SCENE'}
    assert value['prospective_suite_limits_met'] is value['formal_random_gate_passed'] is value['old_v1_gate_awarded'] is False


@pytest.mark.parametrize('family,failures,expected',(('fixed',1,True),('fixed',2,False),('obstacle',1,True),('obstacle',2,False)))
def test_planned_denominators_and_per_family_limits_never_shrink(tmp_path,family,failures,expected):
    store=make(tmp_path,family,'cohort',REFERENCE);store.begin_segment(RUNTIME);acquire(store)
    count=0
    while store.next_slot():
        group,slot=store.next_slot();row=store.row(group,slot)
        fail=row['backend']=='python' and row['scenario']==store.rows['tasks'][0]['scenario'] and count<failures
        record(store,1 if fail else 0)
        if fail:count+=1
    store.append('COMPLETED',{});value=store.summary()
    assert value['planned_tasks']==(20 if family=='fixed' else 60)
    assert value['recorded_tasks']==value['planned_tasks'] and value['backends']['python']['failures']==failures
    assert value['prospective_suite_limits_met'] is expected
    assert value['stable_acceptance_completed'] is value['formal_random_gate_passed'] is value['resumable_v2_gate_passed'] is False


@pytest.mark.parametrize('reference',(None,{},dict(REFERENCE,plan_id='wrong'),dict(REFERENCE,extra='unexpected')))
def test_cohort_plan_cannot_defer_missing_or_malformed_readiness(reference):
    with pytest.raises(ValueError,match='qualification reference'):
        cli.plan(COMMIT,'fixed','cohort','1'*32,RUNTIME,qualification=reference)


def test_purpose_bound_source_cannot_be_reused_across_mode_run_or_family():
    for family in protocol.FAMILIES:
        a=protocol.plan(COMMIT,family,'qualification','1'*32);b=protocol.plan(COMMIT,family,'cohort','2'*32)
        left=protocol.source_capture_binding(a,a['body']['sources'][0]['scene_id'])
        right=protocol.source_capture_binding(b,b['body']['sources'][0]['scene_id'])
        assert left!=right and left['family']==family and left['mode']=='qualification'
    fixed=protocol.plan(COMMIT,'fixed')
    with pytest.raises(ValueError):protocol.source_capture_binding(fixed,'obstacle.center_tall_barrier.01')


def test_all_sources_pass_before_corpus_or_tasks_and_sensor_pin_is_not_relaxed(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME)
    with pytest.raises(ValueError):protocol.make_corpus(store.base,store.project(),RUNTIME)
    with pytest.raises(ValueError):store.begin('tasks',store.rows['tasks'][0]['case_id'])
    record(store);bad=deepcopy(RUNTIME);bad['selected_sensor_runtime']['selected_sensor']['sha256']='b'*64
    with pytest.raises(ValueError):protocol.make_corpus(store.base,store.project(),bad)
    corpus=protocol.make_corpus(store.base,store.project(),RUNTIME)
    assert len(corpus['body']['inputs'])==1
    with pytest.raises(ValueError,match='matching execution source'):
        protocol.make_corpus(store.base,store.project(),dict(RUNTIME,source_commit='b'*40))


@pytest.mark.parametrize('damage',('purpose','context','scene','world','runtime','files','truth'))
def test_source_binding_mutations_cannot_pass(tmp_path,damage):
    store=make(tmp_path);row=store.rows['sources'][0];binding=source_grade(store,row)['input_binding']
    if damage=='purpose':binding['acquisition_binding']['mode']='cohort'
    elif damage=='context':binding['context']['context_id']='0'*64
    elif damage=='scene':binding['scene_id']='fixed.nominal.02'
    elif damage=='world':binding['world_sha256']='0'*64
    elif damage=='runtime':binding['context']['body']['sensor_runtime']['sdk_sha256']='b'*64
    elif damage=='files':binding['files_sha256'].pop(protocol.SOURCE_FILES[0])
    else:binding['context']['body']['scene']['setup_truth_used_for_planner_target']=True
    with pytest.raises(ValueError):protocol.validate_binding(binding,row,COMMIT,RUNTIME['selected_sensor_runtime'],store.base)


def test_boundary_pause_resume_does_not_repeat_completed_task(tmp_path,monkeypatch):
    store=make(tmp_path);adapter=cli.Adapter(store);calls=[]
    monkeypatch.setattr(adapter,'current_identity',lambda *args:deepcopy(RUNTIME))
    monkeypatch.setattr(adapter,'grade',lambda store,group,row,output,code:source_grade(store,row,code) if group=='sources' else task_grade(row,code))
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);flow.atomic(output/'result.json',dict(unit_fixture=True));log.write_text('unit completed')
        calls.append(output)
        if store.active[0]=='tasks' and len(calls)==2:store.request_pause('boundary','unit boundary');pause()
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli.runner,'run_collector',invoke)
    assert cli.runner.run(store,adapter=adapter)==75 and store.summary()['recorded_tasks']==1
    assert cli.runner.run(store,resume=True,adapter=adapter)==0
    assert len(calls)==3 and len(set(calls))==3 and store.state=='COMPLETED'


def test_qualification_reference_is_replayed_and_cannot_borrow_other_family(tmp_path,monkeypatch):
    store=make(tmp_path);store.begin_segment(RUNTIME);acquire(store)
    while store.next_slot():record(store)
    store.append('COMPLETED',{})
    monkeypatch.setattr(cli.runner,'verify_inputs',lambda *args:None)
    monkeypatch.setattr(cli.Adapter,'grade',lambda self,store,group,row,output,code:source_grade(store,row,code) if group=='sources' else task_grade(row,code))
    assert cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET,'fixed')['plan_id']==store.plan['plan_id']
    for source,family,runtime in (('b'*40,'fixed',RUNTIME),(COMMIT,'obstacle',RUNTIME),(COMMIT,'fixed',dict(RUNTIME,dirty='changed'))):
        with pytest.raises(ValueError):cli.qualification_reference(store.root,source,runtime,profiles.FULL_RESET,family)


@pytest.mark.parametrize('moment', ('unchanged','before_replay','during_replay'))
def test_qualification_replay_checks_sealed_package_versions_at_both_ends(tmp_path,monkeypatch,moment):
    from panda_manipulation import qualification_package_inventory as packages

    original=packages._record('example\t1.0\tinstalled\n')
    changed=packages._record('example\t1.1\tinstalled\n')
    monkeypatch.setitem(RUNTIME,packages.KEY,original)
    store=make(tmp_path);store.begin_segment(RUNTIME);acquire(store)
    while store.next_slot():record(store)
    store.append('COMPLETED',{})
    current=[changed if moment=='before_replay' else original]
    monkeypatch.setattr(packages,'capture',lambda:current[0])
    monkeypatch.setattr(cli.runner,'verify_inputs',lambda *args:None)
    calls=[]

    def grade(_self,store,group,row,output,code):
        calls.append(group)
        if moment=='during_replay':current[0]=changed
        return source_grade(store,row,code) if group=='sources' else task_grade(row,code)

    monkeypatch.setattr(cli.Adapter,'grade',grade)

    def replay():
        return cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET,'fixed')

    if moment=='unchanged':
        assert replay()['plan_id']==store.plan['plan_id']
    else:
        with pytest.raises(ValueError,match='dpkg package inventory changed'):replay()
    assert calls==([] if moment=='before_replay' else ['sources','tasks','tasks'])


def test_cli_plan_only_controls_and_acquisition_dispatch_are_explicit(tmp_path,monkeypatch):
    root=tmp_path/'repo';(root/'artifacts/runs').mkdir(parents=True)
    monkeypatch.setattr(cli,'ROOT',root);monkeypatch.setattr(cli.runner.old,'runtime_identity',lambda:deepcopy(RUNTIME))
    monkeypatch.setattr(cli.runner,'run_collector',lambda *args:pytest.fail('unexpected physics'))
    assert cli.main(['--family','fixed','--output-dir',str(root/'artifacts/runs/plan')])==0
    store=cli.Session(root/'artifacts/runs/plan')
    assert store.state=='READY' and not store.events
    with pytest.raises(SystemExit):cli.main(['--resume','--family','fixed','--output-dir',str(store.root)])
    with pytest.raises(SystemExit):cli.main(['--status','--execute','--output-dir',str(store.root)])
    with pytest.raises(SystemExit):cli.main(['--family','fixed','--mode','cohort','--output-dir',str(root/'artifacts/runs/no_qual')])
    command=cli.Adapter(store).command(store,'sources',store.rows['sources'][0],store.root/'source')
    assert '--acquisition-plan-file' in command and 'fixed.nominal.01' in command
