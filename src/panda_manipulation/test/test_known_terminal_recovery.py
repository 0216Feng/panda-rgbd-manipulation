"""Synthetic new-ledger recovery fixtures; no physical acceptance or trial replacement."""
from copy import deepcopy
from pathlib import Path
import sys

import pytest
from panda_manipulation import known_terminal_recovery as recovery,resumable_experiment as flow
from panda_manipulation import legacy_experiment_bridge as bridge,random_regression as protocol
from test_legacy_bridge_terminal_audit import halted
from test_random_regression import task_grade
import audit_legacy_bridge_terminal as auditor
import run_known_terminal_recovery as cli

NEW='c'*40
AUDIT='d'*40
SOURCE_NAMES=('scripts/audit_legacy_bridge_terminal.py','scripts/run_legacy_random_bridge.py',
    'src/panda_manipulation/panda_manipulation/legacy_experiment_bridge.py',
    'src/panda_manipulation/panda_manipulation/resumable_experiment.py')


def fixture(tmp_path):
    parent,runtime,output,supervision,report=halted(tmp_path)
    row=parent.row(*parent.active)
    audit=dict(policy=recovery.AUDIT_POLICY,audit_source_commit=AUDIT,audit_dirty='',
        audit_source_files={name:'e'*64 for name in SOURCE_NAMES},parent_source_commit=runtime['source_commit'],
        parent_directory=str(parent.root),parent_plan_id=parent.plan['plan_id'],
        parent_head_event_id=parent.events[-1]['event_id'],parent_state='HALTED',parent_inventory=flow.inventory(parent.root),
        legacy_replay=dict(cohort=dict(sources=30,recorded_tasks=24),qualification=dict(sources=3,recorded_tasks=6)),
        sealed_continuation_replays=[parent.rows['tasks'][24]['case_id']],terminal_case=row['case_id'],terminal_attempt=1,
        supervision=report,terminal_verdict=task_grade(row),parent_files_unchanged=True,parent_ledger_modified=False,
        physical_retry_performed=False,current_process_proof=dict(boot_id='unit',preexisting_opaque=[]),
        owned_processes_remaining=[],visibility_error=None,audit_passed=True,retrospective_readback=True,
        original_v1_gate_awarded=False,formal_gate_awarded=False,recovery_or_continuation_authorized=False,
        scope='terminal evidence replay only; HALTED stays HALTED and no task is re-executed')
    current=deepcopy(audit);current['audit_source_commit']=NEW
    payload=dict(parent_plan=deepcopy(parent.plan),parent_events=deepcopy(parent.events),audit=audit,admission_audit=current)
    new_runtime=deepcopy(runtime);new_runtime['source_commit']=NEW
    return parent,payload,new_runtime


def imported(tmp_path):
    parent,payload,runtime=fixture(tmp_path);before=flow.inventory(parent.root)
    store=recovery.import_session(tmp_path/'recovered',recovery.plan(NEW,runtime,payload),parent)
    assert before==flow.inventory(parent.root)
    return store,parent,payload,runtime


def record(store,code=0):
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    flow.atomic(output/'result.json',dict(unit_fixture=True))
    store.terminal('RECORDED',verdict=task_grade(store.row(group,slot),code),return_code=code)


def test_import_retains_25_records_known_terminal_and_interrupted_attempt_without_dispatch(tmp_path):
    store,parent,payload,runtime=imported(tmp_path);value=store.summary()
    assert value['state']=='PAUSED' and value['recorded_tasks']==26 and value['task_unrun']==34
    assert value['task_attempts']==27 and value['user_interrupted_attempts']==1
    assert value['imported_recorded_tasks']==26 and value['new_recorded_tasks']==0
    assert value['original_legacy_recorded_tasks']==24 and value['recovered_known_terminal_tasks']==1
    assert value['backends']['python']['failures']==1
    assert parent.state=='HALTED' and parent.summary()['recorded_tasks']==25
    for new,old in zip(store.rows['tasks'][:25],parent.rows['tasks'][:25]):assert new['verdict']==old['verdict']
    terminal=store.rows['tasks'][25]
    assert terminal['verdict']==payload['audit']['terminal_verdict'] and len(terminal['attempts'])==1
    assert terminal['attempts'][0]['parent_status']=='RUNNING'
    assert terminal['attempts'][0]['known_terminal_readback_recovered'] is True
    assert store.next_slot()==('tasks',parent.rows['tasks'][26]['case_id'])
    store.verify_evidence()


def test_new_attempts_skip_imported_records_and_have_separate_directories(tmp_path):
    store,parent,payload,runtime=imported(tmp_path);store.begin_segment(runtime,resume=True)
    for row in store.rows['tasks'][:26]:
        with pytest.raises(ValueError):store.begin('tasks',row['case_id'])
    record(store);assert store.rows['tasks'][26]['attempts'][0]['directory'].startswith('tasks/')
    store.append('PAUSED',dict(reason='unit boundary'))
    loaded=recovery.RecoverySession(store.root);loaded.verify_evidence()
    assert loaded.summary()['recorded_tasks']==27 and loaded.summary()['new_recorded_tasks']==1
    assert loaded.next_slot()==('tasks',parent.rows['tasks'][27]['case_id'])


def test_complete_recovery_has_60_slots_61_attempts_and_its_own_gate(tmp_path):
    store,parent,payload,runtime=imported(tmp_path);store.begin_segment(runtime,resume=True)
    while store.next_slot():record(store)
    store.append('COMPLETED',{});value=store.summary()
    assert value['recorded_tasks']==60 and value['task_attempts']==61 and value['new_recorded_tasks']==34
    assert value['backends']['python']['failures']==1 and value['backends']['native']['successes']==30
    assert value['recovered_bridge_gate_passed'] is True
    assert {r['gate'] for r in value['backends'].values()}=={'PASS_RECOVERED_BRIDGE'}
    assert value['formal_random_gate_passed'] is value['resumable_v2_gate_passed'] is value['old_v1_gate_awarded'] is False


@pytest.mark.parametrize('damage',('audit_fail','dirty','source_coverage','prefix','head','terminal','controller',
    'exit_bool','forced','visibility','gate','fresh','commit','inventory','chain','cause','limits'))
def test_recovery_refuses_changed_audit_prefix_identity_limits_and_cleanup(tmp_path,damage):
    parent,payload,runtime=fixture(tmp_path);a=payload['audit']
    if damage=='audit_fail':a['audit_passed']=False
    elif damage=='dirty':a['audit_dirty']='M source'
    elif damage=='source_coverage':a['audit_source_files'].pop(SOURCE_NAMES[0])
    elif damage=='prefix':a['sealed_continuation_replays']=[]
    elif damage=='head':a['parent_head_event_id']='f'*64
    elif damage=='terminal':a['terminal_verdict']['passed']=False
    elif damage=='controller':a['terminal_verdict']['controller_failure']=True
    elif damage=='exit_bool':a['supervision']['return_code']=False
    elif damage=='forced':a['supervision']['cleanup']['forced']=True
    elif damage=='visibility':a['owned_processes_remaining']=None
    elif damage=='gate':a['formal_gate_awarded']=True
    elif damage=='fresh':payload['admission_audit']['terminal_verdict']['passed']=False
    elif damage=='commit':payload['admission_audit']['audit_source_commit']='f'*40
    elif damage=='inventory':a['parent_inventory']['../escape']='a'*64
    elif damage=='chain':payload['parent_events'][-1]['body']['previous']='f'*64
    elif damage=='cause':
        last=payload['parent_events'][-1];last['body']['value']['reason']='controller failure'
        payload['parent_events'][-1]=protocol.envelope(last['body'],'event_id')
    else:runtime['selected_sensor_runtime']['sdk_sha256']='e'*64
    with pytest.raises((ValueError,KeyError)):recovery.plan(NEW,runtime,payload)


@pytest.mark.parametrize('target',('parent','audit','admission'))
def test_copied_parent_and_both_audits_are_sealed_before_resume(tmp_path,target):
    store,parent,payload,runtime=imported(tmp_path)
    path=store.root/('parent/status.json' if target=='parent' else 'import_audit.json' if target=='audit' else 'admission_audit.json')
    path.write_bytes(path.read_bytes()+b'changed')
    with pytest.raises((ValueError,KeyError)):store.verify_evidence()


def test_frozen_parent_copy_cannot_bypass_directory_binding_for_execution(tmp_path):
    store,parent,payload,runtime=imported(tmp_path);view=recovery.FrozenParent(store.root/'parent')
    assert view.state=='HALTED'
    for operation in (view.lease,view.begin_segment,view.append,view.begin,view.terminal,view.request_pause):
        with pytest.raises(ValueError):operation()
    with pytest.raises(ValueError):bridge.BridgeSession(store.root/'parent')
    with pytest.raises(ValueError):bridge.BridgeSession(store.root)
    with pytest.raises(ValueError):flow.Session(store.root)


@pytest.mark.parametrize('damage',('failed_result','model_present','bad_exit'))
def test_import_checks_retained_raw_terminal_not_just_supplied_verdict(tmp_path,damage):
    parent,payload,runtime=fixture(tmp_path);row=parent.row(*parent.active);out=parent.root/row['attempts'][-1]['directory']
    if damage=='failed_result':flow.atomic(out/'result.json',dict(final_state='FAILED'),replace=True)
    elif damage=='model_present':flow.atomic(out/'model_inputs.json',{})
    else:flow.atomic(parent.root/'supervision'/f"tasks-{row['case_id']}-001.json",dict(return_code=1),replace=True)
    with pytest.raises(ValueError):recovery.import_session(tmp_path/'bad',recovery.plan(NEW,runtime,payload),parent)


def test_original_and_copied_prefix_cannot_be_relabelled_by_new_plan(tmp_path):
    parent,payload,runtime=fixture(tmp_path)
    last_record=next(e for e in payload['parent_events'] if e['body']['kind']=='RECORDED')
    last_record['body']['value']['verdict']['passed']=False
    with pytest.raises(ValueError):recovery.plan(NEW,runtime,payload)


def test_cli_refuses_execution_during_import_and_overlapping_evidence(tmp_path,monkeypatch):
    root=tmp_path/'repo';parent=root/'artifacts/runs/parent';parent.mkdir(parents=True)
    original=root/'artifacts/runs/original';original.mkdir()
    flow.atomic(parent/'plan.json',dict(body=dict(origin=dict(legacy_directory=str(original)))))
    monkeypatch.setattr(cli,'ROOT',root)
    monkeypatch.setattr(cli,'prepare',lambda *args:pytest.fail('unexpected preflight'))
    audit=root/'artifacts/runs/audit/audit.json'
    with pytest.raises(SystemExit):cli.main(['--output-dir',str(root/'artifacts/runs/new'),'--execute'])
    for output in (parent/'nested',original/'nested',audit.parent/'nested'):
        with pytest.raises(SystemExit):cli.main(['--output-dir',str(output),'--parent-dir',str(parent),'--audit-file',str(audit),'--import-data'])


def test_prepare_replays_saved_audit_and_freezes_actual_admission_version(tmp_path,monkeypatch):
    parent,payload,runtime=fixture(tmp_path);path=tmp_path/'audit.json';flow.atomic(path,payload['audit'])
    monkeypatch.setattr(cli.cli,'git_blobs',lambda commit,names:payload['audit']['audit_source_files'])
    monkeypatch.setattr(cli.cli,'equivalent_files',lambda files:None)
    monkeypatch.setattr(cli.auditor,'audit',lambda root:deepcopy(payload['admission_audit']))
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:deepcopy(runtime))
    actual,loaded,identity=cli.prepare(parent.root,path)
    assert actual.state=='HALTED' and loaded==payload and identity==runtime
    bad=deepcopy(payload['admission_audit']);bad['terminal_verdict']['passed']=False
    monkeypatch.setattr(cli.auditor,'audit',lambda root:bad)
    with pytest.raises(ValueError):cli.prepare(parent.root,path)


def test_recovered_dispatcher_runs_only_next_unrun_then_boundary_pause(tmp_path,monkeypatch):
    store,parent,payload,runtime=imported(tmp_path);adapter=cli.Adapter(store);calls=[]
    monkeypatch.setattr(adapter,'current_identity',lambda *args:deepcopy(runtime))
    monkeypatch.setattr(adapter,'qualification_reference',lambda *args:store.plan['body']['qualification'])
    monkeypatch.setattr(adapter,'grade',lambda store,group,row,output,code:task_grade(row,code))
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);flow.atomic(output/'result.json',dict(unit_fixture=True));log.write_text('unit completed')
        calls.append(output);store.request_pause('boundary','unit task boundary');pause()
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli.cli.runner,'run_collector',invoke)
    assert cli.cli.runner.run(store,resume=True,adapter=adapter)==75
    assert len(calls)==1 and calls[0].name=='attempt_001'
    assert store.summary()['recorded_tasks']==27 and parent.summary()['recorded_tasks']==25
    store.verify_evidence()


def test_unowned_recovery_bootstrap_never_imports_producer(tmp_path,monkeypatch):
    import run_recovered_bridge_capture as bootstrap
    store,*_=imported(tmp_path);monkeypatch.delenv(bootstrap.TAG,raising=False)
    monkeypatch.setattr(bootstrap.importlib,'import_module',lambda name:pytest.fail('unexpected producer'))
    with pytest.raises(ValueError):bootstrap.main(['--session-dir',str(store.root),'--case-id',store.next_slot()[1]])


@pytest.mark.parametrize('backend',('native','python'))
@pytest.mark.parametrize('broken_import',(False,True))
def test_owned_bootstrap_preserves_original_producer_flags_and_restores_gate(tmp_path,monkeypatch,backend,broken_import):
    import run_recovered_bridge_capture as bootstrap
    from types import SimpleNamespace
    store,parent,payload,runtime=imported(tmp_path);store.begin_segment(runtime,resume=True)
    if backend=='native':record(store)
    group,slot=store.next_slot();output=store.begin(group,slot);row=store.row(group,slot)
    assert row['backend']==backend
    monkeypatch.setattr(recovery.RecoverySession,'writer_active',lambda self:True)
    monkeypatch.setenv(bootstrap.TAG,store.plan['plan_id'])
    monkeypatch.setattr(bootstrap.runner.Adapter,'current_identity',lambda *args:runtime)
    monkeypatch.setattr(bootstrap.runner.cli.old,'load_snapshot',lambda path:flow.read(path))
    source=cli.cli.runner.source_dir(store,row['scene_id'])
    expected=bootstrap.profiles.command(bootstrap.scene.command(backend,row['scene_id'],output,
        source/'snapshot.json',sys.executable),backend,store.plan['body']['execution_profile'])
    original=bootstrap.scene.require_task_input;previous=sys.argv;calls=[]
    def producer():
        calls.append(sys.argv[:]);assert bootstrap.scene.require_task_input is not original
        return 0
    def module(name):
        assert name==('run_mtc_gazebo_smoke' if backend=='native' else 'run_shared_hand_python_smoke')
        if broken_import:raise ImportError('unit producer import failure')
        return SimpleNamespace(main=producer)
    monkeypatch.setattr(bootstrap.importlib,'import_module',module)
    if broken_import:
        with pytest.raises(ImportError):bootstrap.main(['--session-dir',str(store.root),'--case-id',slot])
        assert calls==[]
    else:
        assert bootstrap.main(['--session-dir',str(store.root),'--case-id',slot])==0
        assert calls==[[expected[1],*expected[2:]]]
    assert bootstrap.scene.require_task_input is original and sys.argv is previous
    lineage=flow.read(cli.Adapter(store).lineage_path(store,row))
    assert lineage['execution_source_commit']==NEW and lineage['input_capture_source_commit']==parent.plan['body']['origin']['runtime']['source_commit']


def test_identity_uses_frozen_parent_input_paths_and_refuses_runtime_change(tmp_path,monkeypatch):
    store,parent,payload,runtime=imported(tmp_path);adapter=cli.Adapter(store);paths=[]
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:deepcopy(runtime))
    monkeypatch.setattr(cli.cli,'verify_registered_execution',lambda origin:None)
    monkeypatch.setattr(cli.cli,'verify_model_assets',lambda assets:None)
    monkeypatch.setattr(cli.cli.old,'verify_inputs',lambda path,*args:paths.append(path))
    assert adapter.current_identity(store)==runtime
    assert paths==[store.root/'parent/legacy']
    changed=deepcopy(runtime);changed['selected_sensor_runtime']['sdk_sha256']='e'*64
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:changed)
    with pytest.raises(ValueError,match='source/runtime changed'):adapter.current_identity(store)


def test_qualification_replays_sealed_and_known_terminal_copies(tmp_path,monkeypatch):
    store,parent,payload,runtime=imported(tmp_path);calls=[]
    monkeypatch.setattr(cli.cli,'replay_legacy',lambda *args:deepcopy(payload['audit']['legacy_replay']))
    def grade(self,view,group,row,output,code):
        calls.append((row['case_id'],output));return task_grade(row,code)
    monkeypatch.setattr(cli.auditor.HistoricalAdapter,'grade',grade)
    reference=store.plan['body']['qualification']
    assert cli.Adapter(store).qualification_reference(reference['directory'],NEW,runtime,store.plan['body']['execution_profile'])==reference
    assert [case for case,path in calls]==[parent.rows['tasks'][24]['case_id'],parent.rows['tasks'][25]['case_id']]
    assert all(path.is_relative_to(store.root/'parent') for case,path in calls)
    monkeypatch.setattr(cli.auditor.HistoricalAdapter,'grade',lambda self,view,group,row,output,code:task_grade(row,1))
    with pytest.raises(ValueError,match='sealed parent verdict changed'):cli.replay_copy(store)
