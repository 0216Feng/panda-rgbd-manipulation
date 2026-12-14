"""Synthetic post-consumer-fault readback tests; never physical or recovery admission."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path

import pytest
from panda_manipulation import resumable_experiment as flow
from test_legacy_experiment_bridge import imported,record_task
from test_random_regression import task_grade
import audit_legacy_bridge_terminal as cli


def halted(tmp_path):
    store,runtime,origin,legacy=imported(tmp_path)
    store.begin_segment(runtime,resume=True);record_task(store)
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    flow.atomic(output/'result.json',dict(final_state='SUCCESS',unit_fixture=True))
    supervision=store.root/'supervision'/f'tasks-{slot}-001.json'
    report=dict(return_code=0,cancelled=False,producer_result_present=True,
        cleanup=dict(forced=False,remaining=[],visibility_error=None))
    flow.atomic(supervision,report)
    reason=f"FileNotFoundError: [Errno 2] No such file or directory: '{output/'model_inputs.json'}'"
    store.append('HALTED',dict(reason=reason))
    return store,runtime,output,supervision,report


def patched(tmp_path,monkeypatch):
    store,runtime,output,supervision,report=halted(tmp_path)
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:deepcopy(runtime))
    monkeypatch.setattr(cli.cli,'verify_registered_execution',lambda origin:None)
    monkeypatch.setattr(cli.cli,'verify_model_assets',lambda assets:None)
    monkeypatch.setattr(cli.cli,'replay_legacy',lambda *args:dict(unit_fixture=True))
    monkeypatch.setattr(cli.HistoricalAdapter,'grade',lambda self,store,group,row,output,code:task_grade(row,code))
    monkeypatch.setattr(cli,'visibility_proof',lambda previous:dict(boot_id='unit',preexisting_opaque=[]))
    monkeypatch.setattr(cli,'owned_processes',lambda tag:[])
    return store,runtime,output,supervision,report


def test_audit_replays_terminal_without_modifying_halt_or_reexecuting_any_slot(tmp_path,monkeypatch):
    store,runtime,*_=patched(tmp_path,monkeypatch)
    before=flow.inventory(store.root);head=store.summary()['head_event_id']
    value=cli.audit(store.root)
    assert value['audit_passed'] and value['terminal_verdict']['passed']
    assert value['sealed_continuation_replays']==[store.rows['tasks'][24]['case_id']]
    assert value['terminal_case']==store.rows['tasks'][25]['case_id']
    assert value['parent_ledger_modified'] is value['physical_retry_performed'] is False
    assert value['recovery_or_continuation_authorized'] is value['formal_gate_awarded'] is False
    assert store.summary()['recorded_tasks']==25 and store.summary()['head_event_id']==head
    assert store.state=='HALTED' and before==flow.inventory(store.root)
    with pytest.raises(ValueError):store.begin_segment(runtime,resume=True)


@pytest.mark.parametrize('damage',('model_exists','wrong_halt','native','nonzero_exit','cancelled','forced',
    'remaining','visibility','producer_missing','producer_failed','writer'))
def test_only_the_precise_stopped_consumer_fault_is_a_candidate(tmp_path,monkeypatch,damage):
    store,runtime,output,path,report=halted(tmp_path)
    if damage=='model_exists':flow.atomic(output/'model_inputs.json',{})
    elif damage=='wrong_halt':store.halt_reason='controller or source failure'
    elif damage=='native':store.row(*store.active)['backend']='native'
    elif damage=='nonzero_exit':report['return_code']=1
    elif damage=='cancelled':report['cancelled']=True
    elif damage=='forced':report['cleanup']['forced']=True
    elif damage=='remaining':report['cleanup']['remaining']=[dict(pid=99)]
    elif damage=='visibility':report['cleanup']['visibility_error']='unreadable'
    elif damage=='producer_missing':report['producer_result_present']=False
    elif damage=='producer_failed':flow.atomic(output/'result.json',dict(final_state='FAILED'),replace=True)
    else:monkeypatch.setattr(store,'writer_active',lambda:True)
    flow.atomic(path,report,replace=True)
    with pytest.raises(ValueError):cli.terminal_candidate(store)


def test_unknown_process_visibility_prevents_audit_admission(tmp_path,monkeypatch):
    store,*_=patched(tmp_path,monkeypatch)
    def unknown(previous):raise ValueError('unknown opaque process')
    monkeypatch.setattr(cli,'visibility_proof',unknown)
    value=cli.audit(store.root)
    assert value['terminal_verdict']['passed'] and value['audit_passed'] is False
    assert value['owned_processes_remaining'] is None and value['visibility_error']=='unknown opaque process'


def test_changed_sealed_verdict_cannot_be_hidden_by_successful_pending_capture(tmp_path,monkeypatch):
    store,*_=patched(tmp_path,monkeypatch)
    monkeypatch.setattr(cli.HistoricalAdapter,'grade',lambda self,store,group,row,output,code:task_grade(row,1))
    with pytest.raises(ValueError,match='sealed continuation verdict changed'):cli.audit(store.root)


def test_audit_refuses_runtime_change_and_parent_file_mutation(tmp_path,monkeypatch):
    store,runtime,output,*_=patched(tmp_path,monkeypatch)
    changed=deepcopy(runtime);changed['selected_sensor_runtime']['sdk_sha256']='e'*64
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:changed)
    with pytest.raises(ValueError,match='compiled runtime changed'):cli.audit(store.root)
    monkeypatch.setattr(cli.cli.old,'runtime_identity',lambda:runtime)
    def mutate(self,store,group,row,output,code):
        if row['status']=='RUNNING':flow.atomic(output/'unexpected_change.json',{})
        return task_grade(row,code)
    monkeypatch.setattr(cli.HistoricalAdapter,'grade',mutate)
    with pytest.raises(ValueError,match='changed during read-only'):cli.audit(store.root)


def test_historical_capture_uses_its_actual_git_coverage_not_new_audit_modules(monkeypatch):
    commit='c'*40;files={'controller.py':sha256(b'original').hexdigest()}
    digest=sha256(b'controller.py\0'+files['controller.py'].encode()+b'\n').hexdigest()
    monkeypatch.setattr(cli.cli,'git_blobs',lambda value,names:files)
    monkeypatch.setattr(cli.cli,'required_historical_files',lambda value:{'controller.py'})
    adapter=cli.HistoricalAdapter(None)
    adapter.verify_capture_source(dict(files=files,sha256=digest),dict(source_commit=commit,source_sha256=digest),commit)
    with pytest.raises(ValueError):
        adapter.verify_capture_source(dict(files={},sha256='0'*64),dict(source_commit=commit,source_sha256='0'*64),commit)


def test_audit_cli_cannot_write_inside_parent_or_dispatch(tmp_path,monkeypatch):
    root=tmp_path/'repo';parent=root/'artifacts/runs/parent';parent.mkdir(parents=True)
    monkeypatch.setattr(cli,'ROOT',root)
    monkeypatch.setattr(cli,'audit',lambda path:pytest.fail('unexpected audit'))
    with pytest.raises(SystemExit):cli.main(['--session-dir',str(parent),'--output-dir',str(parent/'nested')])
    with pytest.raises(SystemExit):cli.main(['--session-dir',str(parent),'--output-dir',str(parent.parent/'report'),'--execute'])


@pytest.mark.parametrize('name',('legacy_directory','qualification_directory','pause_directory'))
def test_audit_output_cannot_pollute_original_evidence(tmp_path,monkeypatch,name):
    root=tmp_path/'repo';parent=root/'artifacts/runs/parent';parent.mkdir(parents=True)
    protected=root/'artifacts/runs/original';protected.mkdir()
    flow.atomic(parent/'plan.json',dict(body=dict(origin={name:str(protected)})))
    monkeypatch.setattr(cli,'ROOT',root)
    monkeypatch.setattr(cli,'audit',lambda path:pytest.fail('unexpected audit'))
    with pytest.raises(SystemExit):cli.main(['--session-dir',str(parent),'--output-dir',str(protected/'new')])
