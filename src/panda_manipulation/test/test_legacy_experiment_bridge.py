"""Synthetic migration fixtures and metadata-gate tests, never physical evidence."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
from panda_manipulation import legacy_experiment_bridge as bridge,resumable_experiment as flow,random_regression as old
from panda_manipulation import execution_profiles as profiles
from test_random_regression import COMMIT,RUNTIME as BASE_RUNTIME,drive,task_grade

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
NEW='b'*40


def fixture_origin(tmp_path):
    base,journal,_,_,_=drive('cohort',profiles.FULL_RESET)
    runtime=dict(deepcopy(BASE_RUNTIME),source_commit=COMMIT,dirty='')
    failed=journal['tasks'][1]
    failed['verdict']=task_grade(failed,1);failed['collector_return_code']=1
    for index,row in enumerate(journal['tasks']):
        if index>=24:
            row.update(status='RUNNING' if index==24 else 'UNRUN',verdict=None)
            row.pop('collector_return_code',None)
    corpus=old.make_corpus(base,journal,runtime);journal['corpus_id']=corpus['corpus_id']
    legacy=tmp_path/'legacy';qualified=tmp_path/'qualified';pause=tmp_path/'pause'
    for folder in (legacy,qualified,pause):folder.mkdir()
    for name,value in [('plan.json',base),('journal.json',journal),('corpus.json',corpus),('runtime_identity.json',runtime)]:
        flow.atomic(legacy/name,value)
    for source in journal['sources']:
        directory=legacy/'sources'/source['scene_id'];directory.mkdir(parents=True)
        flow.atomic(directory/'snapshot.json',dict(snapshot_id=source['verdict']['input_binding']['snapshot_id'],
            body=dict(source_commit=COMMIT,unit_fixture=True)))
    for row in journal['tasks'][:25]:
        directory=legacy/'captures'/row['case_id'];directory.mkdir(parents=True)
        if row['status']=='RECORDED':flow.atomic(directory/'result.json',dict(final_state='SUCCESS' if row['verdict']['passed'] else 'FAILED'))
        else:(directory/'partial.log').write_text('explicit user interruption; no producer terminal')
    flow.atomic(qualified/'fixture.json',dict(unit_fixture=True,physical_qualification_claimed=False))
    checkpoint=dict(state='PAUSED_BY_USER',owned_processes_stopped=True,source_commit=COMMIT,
        original_results_rewritten=False,interrupted_capture_producer_finalization_complete=False,
        plan_id=base['plan_id'],corpus_id=corpus['corpus_id'],recorded_tasks=24,
        interrupted_case=journal['tasks'][24]['case_id'],unrun_tasks=35)
    flow.atomic(pause/'checkpoint.json',checkpoint)
    origin=dict(plan=base,journal=journal,corpus=corpus,runtime=runtime,pause=checkpoint,
        code_files={'unit_controller.py':sha256(b'unit bytes').hexdigest()},
        model_assets={'package://unit_description/mesh.stl':sha256(b'unit mesh').hexdigest()},
        cohort_files=flow.inventory(legacy),qualification_files=flow.inventory(qualified),pause_files=flow.inventory(pause))
    return origin,dict(deepcopy(runtime),source_commit=NEW),legacy,qualified,pause


def imported(tmp_path):
    origin,runtime,legacy,qualified,pause=fixture_origin(tmp_path)
    store=bridge.import_session(tmp_path/'bridge',bridge.plan(NEW,runtime,origin),legacy_dir=legacy,
        qualification_dir=qualified,pause_dir=pause)
    return store,runtime,origin,legacy


def record_task(store,code=0):
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    flow.atomic(output/'result.json',dict(unit_fixture=True))
    store.terminal('RECORDED',verdict=task_grade(store.row(group,slot),code),return_code=code)
    return output


def test_import_preserves_24_verdicts_interruption_35_unrun_and_original_files(tmp_path):
    store,runtime,origin,legacy=imported(tmp_path)
    assert store.state=='PAUSED' and store.segment==0
    assert store.summary()['recorded_tasks']==24 and store.summary()['imported_recorded_tasks']==24
    assert store.summary()['new_recorded_tasks']==0 and store.summary()['task_unrun']==35
    assert store.summary()['task_interrupted_slots']==1 and store.summary()['task_attempts']==25
    assert store.summary()['user_interrupted_attempts']==1
    assert store.next_slot()==('tasks',origin['pause']['interrupted_case'])
    for row in origin['journal']['tasks'][:24]:
        assert store.row('tasks',row['case_id'])['verdict']==row['verdict']
    assert flow.inventory(legacy)==origin['cohort_files']
    store.verify_evidence()


def test_continuation_uses_attempt_two_without_repeating_imported_failure(tmp_path):
    store,runtime,origin,legacy=imported(tmp_path);store.begin_segment(runtime,resume=True)
    failed=store.rows['tasks'][1];saved=deepcopy(failed)
    with pytest.raises(ValueError):store.begin('tasks',failed['case_id'])
    output=record_task(store)
    assert output.name=='attempt_002' and store.rows['tasks'][1]==saved
    assert (store.root/'legacy/captures'/origin['pause']['interrupted_case']/'partial.log').read_text().startswith('explicit')
    store.append('PAUSED',dict(reason='bounded smoke'))
    resumed=bridge.BridgeSession(store.root);resumed.begin_segment(runtime,resume=True)
    assert resumed.next_slot()[1]==origin['journal']['tasks'][25]['case_id']
    assert resumed.summary()['recorded_tasks']==25 and resumed.summary()['new_recorded_tasks']==1
    assert flow.inventory(legacy)==origin['cohort_files']


def test_completed_bridge_has_distinct_gate_and_all_61_attempts(tmp_path):
    store,runtime,origin,_=imported(tmp_path);store.begin_segment(runtime,resume=True)
    while store.next_slot():record_task(store)
    store.append('COMPLETED',{})
    value=store.summary()
    assert value['recorded_tasks']==value['planned_tasks']==60
    assert value['task_attempts']==61 and value['new_recorded_tasks']==36
    assert value['bridge_aggregate_gate_passed'] is True
    assert value['formal_random_gate_passed'] is value['old_v1_gate_awarded'] is value['resumable_v2_gate_passed'] is False
    assert value['backends']['python']['failures']==1 and value['backends']['native']['successes']==30
    assert value['backends']['python']['gate']==value['backends']['native']['gate']=='PASS_BRIDGE'


@pytest.mark.parametrize('damage',('source','order','count','user_pause','terminal','controller','integrity','runtime','limits'))
def test_invalid_origin_or_execution_equivalence_is_refused(tmp_path,damage):
    origin,runtime,*_=fixture_origin(tmp_path)
    if damage=='source':origin['runtime']['source_commit']='c'*40
    elif damage=='order':origin['journal']['tasks'][0]['status']='UNRUN';origin['journal']['tasks'][0]['verdict']=None
    elif damage=='count':origin['pause']['recorded_tasks']=23
    elif damage=='user_pause':origin['pause']['owned_processes_stopped']=False
    elif damage=='terminal':origin['cohort_files'][f"captures/{origin['pause']['interrupted_case']}/result.json"]='d'*64
    elif damage=='controller':origin['journal']['tasks'][0]['verdict']['controller_failure']=True
    elif damage=='integrity':origin['journal']['tasks'][0]['verdict']['integrity_verified']=False
    elif damage=='runtime':runtime['selected_sensor_runtime']['sdk_sha256']='e'*64
    else:origin['plan']['body']['protocol']['body']['spec']['random_required']=26
    with pytest.raises(ValueError):bridge.plan(NEW,runtime,origin)


@pytest.mark.parametrize('folder',('legacy','legacy_qualification','legacy_pause'))
def test_any_imported_copy_change_prevents_resume(tmp_path,folder):
    store,runtime,*_=imported(tmp_path)
    path=next(p for p in (store.root/folder).rglob('*') if p.is_file());path.write_bytes(path.read_bytes()+b'changed')
    with pytest.raises(ValueError):bridge.BridgeSession(store.root).begin_segment(runtime,resume=True)


def test_embedded_old_verdict_cannot_disagree_with_copied_raw_journal(tmp_path):
    origin,runtime,legacy,qualified,pause=fixture_origin(tmp_path)
    origin['journal']['tasks'][1]['verdict']['passed']=True
    with pytest.raises(ValueError,match='embedded legacy'):
        bridge.import_session(tmp_path/'bad',bridge.plan(NEW,runtime,origin),legacy_dir=legacy,
            qualification_dir=qualified,pause_dir=pause)


def test_v2_reader_cannot_silently_accept_a_bridge_as_a_new_v2_session(tmp_path):
    store,*_=imported(tmp_path)
    with pytest.raises(ValueError,match='not a v2'):flow.Session(store.root)
    with pytest.raises(ValueError):store.append('IMPORT_LEGACY',dict(origin_sha256=flow.digest(store.plan['body']['origin'])))


def test_historical_source_coverage_uses_historical_git_not_new_metadata_modules(tmp_path,monkeypatch):
    import run_legacy_random_bridge as cli
    repo=tmp_path/'repo';repo.mkdir();controller=repo/'controller.py';controller.write_text('unit original')
    def git(*args):return subprocess.check_output(['git','-c','user.name=Unit','-c','user.email=unit@example.invalid',*args],cwd=repo)
    git('init','-q');git('add','.');git('commit','-qm','original');commit=git('rev-parse','HEAD').decode().strip()
    monkeypatch.setattr(cli,'ROOT',repo)
    files=cli.git_blobs(commit,['controller.py'])
    monkeypatch.setattr(cli,'required_historical_files',lambda value:{'controller.py'})
    digest=sha256(b'controller.py\0'+files['controller.py'].encode()+b'\n').hexdigest()
    check=cli.historical_checker(commit,files)
    check(dict(files=files,sha256=digest),dict(source_commit=commit,source_sha256=digest),commit)
    (repo/'metadata.py').write_text('unit new tooling')
    cli.equivalent_files(files)
    controller.write_text('changed physical code')
    with pytest.raises(ValueError,match='bytes changed'):cli.equivalent_files(files)
    with pytest.raises(ValueError):check(dict(files={},sha256='0'*64),dict(source_commit=commit,source_sha256='0'*64),commit)


def test_only_metadata_input_commit_is_translated_and_snapshot_remains_identical(tmp_path):
    import run_legacy_bridge_capture as bootstrap
    store,runtime,origin,_=imported(tmp_path);store.begin_segment(runtime,resume=True)
    group,slot=store.next_slot();store.begin(group,slot);row=store.row(group,slot)
    snapshot=dict(snapshot_id='f'*64,body=dict(source_commit=COMMIT,unit_fixture=True));saved=deepcopy(snapshot);calls=[]
    def original(scene,value,world,commit):calls.append((scene,deepcopy(value),world,commit))
    gate=bootstrap.input_gate(original,store,row,snapshot)
    gate(row['scene_id'],snapshot,b'unchanged world',NEW)
    assert calls==[(row['scene_id'],saved,b'unchanged world',COMMIT)] and snapshot==saved
    with pytest.raises(ValueError):gate(row['scene_id'],snapshot,b'unchanged world',COMMIT)
    with pytest.raises(ValueError):gate('wrong-scene',snapshot,b'unchanged world',NEW)
    changed=deepcopy(snapshot);changed['body']['unit_fixture']=False
    with pytest.raises(ValueError):gate(row['scene_id'],changed,b'unchanged world',NEW)


def test_unauthorized_bootstrap_never_imports_a_producer(tmp_path,monkeypatch):
    import run_legacy_bridge_capture as bootstrap
    store,*_=imported(tmp_path)
    monkeypatch.delenv(bootstrap.TAG,raising=False)
    monkeypatch.setattr(bootstrap.importlib,'import_module',lambda *args:pytest.fail('producer import'))
    with pytest.raises(ValueError,match='live owning'):
        bootstrap.main(['--bridge-dir',str(store.root),'--case-id',store.next_slot()[1]])


@pytest.mark.parametrize('backend,model_mode',(('native','valid'),('native','missing'),('native','changed'),
    ('python','missing'),('python','valid'),('python','changed')))
def test_bridge_grader_checks_new_execution_commit_but_preserves_old_input_commit(tmp_path,monkeypatch,backend,model_mode):
    import run_legacy_random_bridge as cli
    store,runtime,origin,_=imported(tmp_path);store.begin_segment(runtime,resume=True)
    group,slot=store.next_slot();output=store.begin(group,slot);row=store.row(group,slot)
    row=dict(row,backend=backend)
    source=cli.runner.source_dir(store,row['scene_id']);snapshot=flow.read(source/'snapshot.json')
    monkeypatch.setattr(cli.old,'load_snapshot',lambda path:deepcopy(snapshot))
    calls=[]
    def verify(manifest,config,commit):calls.append(('execution',commit));assert commit==NEW
    monkeypatch.setattr(cli.old.reader,'verify_source',verify)
    def grade(output,backend,commit,snapshot,**kwargs):
        calls.append(('input',commit));assert commit==COMMIT
        kwargs['source_check']({},dict(source_commit=NEW),commit)
        return task_grade(row)
    monkeypatch.setattr(cli.old.reader,'grade_capture',grade)
    adapter=cli.Adapter(store);record=cli.lineage(store,row,snapshot)
    output.mkdir(parents=True)
    assets=[]
    monkeypatch.setattr(cli,'verify_model_assets',lambda value:assets.append(deepcopy(value)))
    if model_mode!='missing':
        flow.atomic(output/'model_inputs.json',dict(collision_mesh_files=origin['model_assets'] if model_mode=='valid' else {}))
    flow.atomic(adapter.lineage_path(store,row),record)
    if model_mode=='changed' or backend=='native' and model_mode=='missing':
        with pytest.raises((ValueError,FileNotFoundError)):adapter.grade(store,group,row,output,0)
        assert assets==[]
        return
    result=adapter.grade(store,group,row,output,0)
    assert calls==[('input',COMMIT),('execution',NEW)]
    assert result['bridge_execution_lineage']['execution_source_commit']==NEW
    assert result['bridge_execution_lineage']['input_capture_source_commit']==COMMIT
    assert assets==([origin['model_assets']] if backend=='python' else [])
    assert ('bridge_collision_asset_scope' in result)==(backend=='python')


def test_registered_collision_geometry_must_match_current_package_bytes(tmp_path,monkeypatch):
    import run_legacy_random_bridge as cli
    import ament_index_python.packages as index
    mesh=tmp_path/'mesh.stl';mesh.write_bytes(b'unit mesh')
    monkeypatch.setattr(index,'get_package_share_directory',lambda name:str(tmp_path))
    assets={'package://unit_description/mesh.stl':sha256(b'unit mesh').hexdigest()}
    cli.verify_model_assets(assets)
    mesh.write_bytes(b'changed geometry')
    with pytest.raises(ValueError,match='mesh changed'):cli.verify_model_assets(assets)
    with pytest.raises(ValueError):cli.verify_model_assets({'package://unit_description/../escape.stl':'a'*64})


def test_registered_execution_cannot_drop_historical_code_or_graders(tmp_path,monkeypatch):
    import run_legacy_random_bridge as cli
    origin,*_=fixture_origin(tmp_path)
    monkeypatch.setattr(cli,'required_historical_files',lambda commit:{'unit_controller.py'})
    monkeypatch.setattr(cli,'git_blobs',lambda commit,files:dict(files))
    calls=[]
    monkeypatch.setattr(cli,'equivalent_files',lambda files:calls.append(files))
    with pytest.raises(ValueError,match='coverage was reduced'):cli.verify_registered_execution(origin)
    assert calls==[]
    origin['code_files'].update({name:'f'*64 for name in cli.GRADERS})
    cli.verify_registered_execution(origin)
    assert len(calls)==1
    del origin['code_files']['unit_controller.py']
    with pytest.raises(ValueError,match='coverage was reduced'):cli.verify_registered_execution(origin)


@pytest.mark.parametrize('broken_import',(False,True))
def test_authorized_bootstrap_uses_original_producer_flags_and_restores_metadata_gate(tmp_path,monkeypatch,broken_import):
    import run_legacy_bridge_capture as bootstrap
    from types import SimpleNamespace
    store,runtime,origin,_=imported(tmp_path);store.begin_segment(runtime,resume=True)
    group,slot=store.next_slot();output=store.begin(group,slot);row=store.row(group,slot)
    monkeypatch.setattr(bootstrap.bridge.BridgeSession,'writer_active',lambda self:True)
    monkeypatch.setenv(bootstrap.TAG,store.plan['plan_id'])
    monkeypatch.setattr(bootstrap.bridge_runner.Adapter,'current_identity',lambda *args:runtime)
    monkeypatch.setattr(bootstrap.bridge_runner.old,'load_snapshot',lambda path:flow.read(path))
    snapshot=flow.read(bootstrap.bridge_runner.runner.source_dir(store,row['scene_id'])/'snapshot.json')
    expected=bootstrap.profiles.command(bootstrap.scene.command(row['backend'],row['scene_id'],output,
        bootstrap.bridge_runner.runner.source_dir(store,row['scene_id'])/'snapshot.json',sys.executable),
        row['backend'],store.plan['body']['execution_profile'])
    original=bootstrap.scene.require_task_input;previous=sys.argv;calls=[]
    def producer():
        calls.append(sys.argv[:])
        assert bootstrap.scene.require_task_input is not original
        return 0
    if broken_import:
        def broken(name):raise ImportError('unit producer import failed')
        monkeypatch.setattr(bootstrap.importlib,'import_module',broken)
        with pytest.raises(ImportError):bootstrap.main(['--bridge-dir',str(store.root),'--case-id',slot])
        assert calls==[]
    else:
        monkeypatch.setattr(bootstrap.importlib,'import_module',lambda name:SimpleNamespace(main=producer))
        assert bootstrap.main(['--bridge-dir',str(store.root),'--case-id',slot])==0
        assert calls==[[expected[1],*expected[2:]]]
    assert bootstrap.scene.require_task_input is original and sys.argv is previous
    assert flow.read(bootstrap.bridge_runner.Adapter(store).lineage_path(store,row))==bootstrap.bridge_runner.lineage(store,row,snapshot)


def test_bridge_dispatcher_resumes_only_interrupted_slot_and_pauses_after_one_task(tmp_path,monkeypatch):
    import run_legacy_random_bridge as cli
    store,runtime,origin,legacy=imported(tmp_path);calls=[]
    adapter=cli.Adapter(store)
    monkeypatch.setattr(adapter,'current_identity',lambda *args:deepcopy(runtime))
    monkeypatch.setattr(adapter,'qualification_reference',lambda *args:store.plan['body']['qualification'])
    monkeypatch.setattr(adapter,'grade',lambda store,group,row,output,code:task_grade(row,code))
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);flow.atomic(output/'result.json',dict(unit_fixture=True))
        log.write_text('unit completed')
        row=store.row(*store.active)
        flow.atomic(adapter.lineage_path(store,row),dict(unit_fixture=True))
        calls.append(output)
        store.request_pause('boundary','one-task migration test');pause()
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli.runner,'run_collector',invoke)
    assert cli.runner.run(store,resume=True,adapter=adapter)==75
    value=store.summary()
    assert value['state']=='PAUSED' and value['recorded_tasks']==25 and value['new_recorded_tasks']==1
    assert value['task_unrun']==35 and len(calls)==1 and calls[0].name=='attempt_002'
    assert store.rows['tasks'][1]['verdict']['passed'] is False
    store.verify_evidence()
    assert flow.inventory(legacy)==origin['cohort_files']
    sidecar=adapter.lineage_path(store,store.rows['tasks'][24]);sidecar.write_text('{}')
    with pytest.raises(ValueError):store.verify_evidence()
