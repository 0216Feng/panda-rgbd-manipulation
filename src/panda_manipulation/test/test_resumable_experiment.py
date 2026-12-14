"""Offline protocol and real Linux subprocess tests, not robot/physics acceptance."""
from copy import deepcopy
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import pytest

from panda_manipulation import resumable_experiment as flow,random_regression as old,execution_profiles as profiles
from panda_manipulation.experiment_process import PauseSignals,run_collector,owned_processes,TAG,visibility_proof,ownership_scope
from test_random_regression import COMMIT,RUNTIME as BASE_RUNTIME,source_grade,task_grade

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
RUNTIME=dict(deepcopy(BASE_RUNTIME),source_commit=COMMIT,dirty='')


@pytest.fixture(autouse=True)
def exclude_only_preexisting_opaque_system_processes():
    with ownership_scope(visibility_proof()):yield


def make(tmp_path,mode='qualification'):
    return flow.Session.create(tmp_path/'session',flow.plan(COMMIT,mode,'1'*32,RUNTIME))


def finish_sources(store):
    for row in store.base['body']['sources']:
        output=store.begin('sources',row['scene_id']);output.mkdir(parents=True)
        (output/'sample.json').write_text('{}')
        store.terminal('RECORDED',verdict=source_grade(row,frozen=store.base),return_code=0)
    corpus=old.make_corpus(store.base,store.project(),RUNTIME)
    flow.atomic(store.root/'corpus.json',corpus);store.append('CORPUS',corpus)


def finish_task(store,code=0):
    group,slot=store.next_slot();assert group=='tasks'
    output=store.begin(group,slot);output.mkdir(parents=True)
    (output/'result.json').write_text(json.dumps({'final_state':'SUCCESS' if code==0 else 'FAILED'}))
    row=store.row(group,slot)
    store.terminal('RECORDED',verdict=task_grade(row,code),return_code=code)
    return slot


def test_completed_failure_survives_pause_and_resume_without_retry(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    failed=finish_task(store,1);snapshot=deepcopy(store.row('tasks',failed))
    store.append('PAUSED',dict(reason='lunch'))
    resumed=flow.Session(store.root);resumed.begin_segment(RUNTIME,resume=True)
    assert resumed.row('tasks',failed)==snapshot
    assert resumed.next_slot()[1]!=failed
    with pytest.raises(ValueError):resumed.begin('tasks',failed)
    while resumed.next_slot():finish_task(resumed)
    resumed.append('COMPLETED',{})
    assert resumed.summary()['state']=='COMPLETED'
    assert resumed.summary()['backends']['native']['failures']==1
    assert len(resumed.row('tasks',failed)['attempts'])==1
    assert resumed.summary()['formal_random_gate_passed'] is False


def test_interrupted_attempt_preserved_and_resumed_in_new_path_with_extra_count(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    group,slot=store.next_slot();first=store.begin(group,slot);first.mkdir(parents=True)
    (first/'partial.log').write_text('partial physics is not a pass')
    store.terminal('USER_INTERRUPTED',reason='explicit immediate user pause')
    store.append('PAUSED',dict(reason='user'))
    store=flow.Session(store.root);store.verify_evidence();store.begin_segment(RUNTIME,resume=True)
    second=store.begin(group,slot)
    assert first!=second and first.is_dir()
    assert (first/'partial.log').read_text()=='partial physics is not a pass'
    second.mkdir(parents=True);(second/'result.json').write_text('{}')
    store.terminal('RECORDED',verdict=task_grade(store.row(group,slot)),return_code=0)
    assert store.summary()['user_interrupted_attempts']==1
    assert len(store.row(group,slot)['attempts'])==2
    assert store.summary()['planned_tasks']==6
    assert store.summary()['total_attempts']==5  # Three sources plus two attempts of one task.


def test_second_interruption_cannot_create_unbounded_retries(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    group,slot=store.next_slot()
    for _ in range(2):
        store.begin(group,slot);store.terminal('USER_INTERRUPTED',reason='user')
        store.append('PAUSED',dict(reason='user'))
        store.begin_segment(RUNTIME,resume=True)
    with pytest.raises(ValueError,match='retry bound'):store.begin(group,slot)
    assert len(store.row(group,slot)['attempts'])==2


@pytest.mark.parametrize('damage',['code','runtime','dirty','input','extra_file','manifest','sidecar','plan','event','gap','corpus'])
def test_resume_rejects_changed_identity_or_evidence(tmp_path,damage):
    store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    finish_task(store);store.append('PAUSED',dict(reason='user'))
    identity=deepcopy(RUNTIME)
    if damage=='code':identity['source_commit']='b'*40
    elif damage=='runtime':identity['selected_sensor_runtime']['sdk_sha256']='e'*64
    elif damage=='dirty':identity['dirty']=' M src/controller.cpp'
    elif damage in ('input','extra_file'):
        directory=store.root/store.rows['sources'][0]['attempts'][0]['directory']
        (directory/('sample.json' if damage=='input' else 'untracked')).write_text('changed')
    elif damage=='manifest':
        path=next((store.root/'manifests').iterdir());value=flow.read(path);value['files']={};path.write_text(json.dumps(value))
    elif damage=='sidecar':
        # A linked attempt evidence path must never be followed into another directory.
        directory=store.root/store.rows['tasks'][0]['attempts'][0]['directory']
        (directory/'outside').symlink_to(tmp_path)
    elif damage=='plan':
        value=flow.read(store.root/'plan.json');value['body']['spec']['maximum_interrupted_attempts_per_slot']=5
        (store.root/'plan.json').write_text(json.dumps(value))
    elif damage=='event':
        path=next((store.root/'events').iterdir());value=flow.read(path);value['body']['kind']='COMPLETED';path.write_text(json.dumps(value))
    elif damage=='gap':next((store.root/'events').iterdir()).unlink()
    else:
        value=flow.read(store.root/'corpus.json');value['body']['inputs'][0]['snapshot_id']='f'*64
        (store.root/'corpus.json').write_text(json.dumps(value))
    with pytest.raises((ValueError,KeyError)):
        resumed=flow.Session(store.root);resumed.begin_segment(identity,resume=True)


def test_atomic_records_do_not_overwrite_or_accept_partial_files(tmp_path):
    path=tmp_path/'event.json';flow.atomic(path,{'old':True})
    with pytest.raises(FileExistsError):flow.atomic(path,{'new':True})
    assert flow.read(path)=={'old':True}
    store=make(tmp_path);(store.root/'events/00000001.json').write_text('{')
    with pytest.raises(ValueError):flow.Session(store.root)


def test_lease_excludes_second_writer_even_with_stale_lock_file(tmp_path):
    store=make(tmp_path)
    with store.lease():
        with pytest.raises(ValueError,match='another dispatcher'):
            with flow.Session(store.root).lease():pass
    with flow.Session(store.root).lease():pass


def test_source_phase_pause_does_not_reacquire_successful_sources(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME)
    row=store.rows['sources'][0];output=store.begin('sources',row['scene_id']);output.mkdir(parents=True)
    (output/'data').write_text('fixed')
    store.terminal('RECORDED',verdict=source_grade(row,frozen=store.base),return_code=0)
    store.append('PAUSED',dict(reason='user'));store.begin_segment(RUNTIME,resume=True)
    assert store.next_slot()==('sources',store.base['body']['sources'][1]['scene_id'])
    with pytest.raises(ValueError):store.begin('tasks',store.base['body']['tasks'][0]['case_id'])


@pytest.mark.parametrize('mode',('qualification','cohort'))
def test_all_slots_keep_original_limits_and_separate_v2_gate(tmp_path,mode):
    store=make(tmp_path,mode);store.begin_segment(RUNTIME);finish_sources(store)
    while store.next_slot():finish_task(store)
    store.append('COMPLETED',{})
    summary=store.summary()
    assert summary['planned_tasks']==(6 if mode=='qualification' else 60)
    assert all(r['gate']==('DEVELOPMENT_PASS_V2' if mode=='qualification' else 'PASS_V2') for r in summary['backends'].values())
    assert summary['old_v1_gate_awarded'] is summary['formal_random_gate_passed'] is False
    assert summary['resumable_v2_gate_passed'] is (mode=='cohort')
    assert store.base['body']['protocol']['body']['spec']==old.sensor_regression.SPEC


def test_halted_failure_cannot_be_resumed(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME)
    store.append('HALTED',dict(reason='unsafe control failure'))
    with pytest.raises(ValueError):store.begin_segment(RUNTIME,resume=True)


def test_pause_request_is_immutable_and_does_not_authorize_dispatch(tmp_path):
    store=make(tmp_path)
    with pytest.raises(ValueError):store.request_pause('boundary','user')
    store.begin_segment(RUNTIME)
    with pytest.raises(ValueError,match='not live'):store.request_pause('boundary','stale status')
    with store.lease():
        path=store.request_pause('boundary','user pause')
        with pytest.raises(FileExistsError):store.request_pause('boundary','replace')
        assert flow.read(path)['reason']=='user pause'
        cancel=store.request_pause('cancel','stop now')
        assert path!=cancel and store.summary()['recorded_tasks']==0


def test_boundary_pause_waits_for_real_subprocess_and_does_not_signal_it(tmp_path):
    command=[sys.executable,'-c','import time; time.sleep(.25); print("finished")']
    output=tmp_path/'out';output.mkdir()
    report=run_collector(command,tmp_path,output,tmp_path/'run.log','a'*64,
        lambda:dict(mode='boundary',reason='user'),poll_s=.02)
    assert report['return_code']==0 and report['cancelled'] is False
    assert report['cleanup']['forced'] is False and not owned_processes('a'*64)
    assert 'finished' in (tmp_path/'run.log').read_text()


def test_immediate_pause_allows_collector_finally_to_close_its_descendant(tmp_path):
    child=tmp_path/'child.py'
    child.write_text('import time\ntime.sleep(20)\n')
    collector=tmp_path/'collector.py'
    collector.write_text('import subprocess,sys,time\nfrom pathlib import Path\n'
        'p=subprocess.Popen([sys.executable,sys.argv[1]],start_new_session=True)\n'
        'try:\n Path("ready").write_text("ready")\n time.sleep(20)\n'
        'finally:\n p.terminate()\n p.wait()\n Path("closed").write_text("closed")\n')
    output=tmp_path/'out';output.mkdir()
    def pause():return dict(mode='cancel',reason='user') if (tmp_path/'ready').exists() else None
    report=run_collector([sys.executable,str(collector),str(child)],tmp_path,output,tmp_path/'run.log','b'*64,pause,
        cancel_grace_s=3.,poll_s=.02)
    assert report['cancelled'] is True and report['return_code']!=0
    assert (tmp_path/'closed').read_text()=='closed'
    assert report['cleanup']['forced'] is False and not owned_processes('b'*64)


def test_supervisor_sigint_is_a_pause_flag_not_keyboardinterrupt():
    with PauseSignals() as state:
        os.kill(os.getpid(),signal.SIGINT)
        assert state.mode=='boundary' and 'SIGINT' in state.reason


def test_collector_tag_does_not_match_other_sessions(tmp_path):
    other=subprocess.Popen([sys.executable,'-c','import time;time.sleep(10)'],
        env=dict(os.environ,**{TAG:'c'*64}),start_new_session=True)
    try:
        deadline=time.monotonic()+2
        while not owned_processes('c'*64) and time.monotonic()<deadline:time.sleep(.01)
        assert any(p['pid']==other.pid for p in owned_processes('c'*64))
        assert not owned_processes('d'*64)
    finally:other.terminate();other.wait()


def patch_cli(monkeypatch):
    import run_resumable_random_regression as cli
    monkeypatch.setattr(cli,'ROOT',ROOT)
    monkeypatch.setattr(cli.old,'runtime_identity',lambda:deepcopy(RUNTIME))
    monkeypatch.setattr(cli,'current_identity',lambda store,*args,**kwargs:deepcopy(RUNTIME))
    monkeypatch.setattr(cli,'verify_inputs',lambda store:None)
    monkeypatch.setattr(cli,'grade',lambda store,group,row,output,code:
        source_grade(row,code,store.base) if group=='sources' else task_grade(row,code))
    return cli


def test_dispatcher_boundary_pause_then_resume_skips_completed_attempt(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);calls=[]
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);(output/'result.json').write_text('{}');log.write_text('normal')
        calls.append(output)
        if len(calls)==1:
            store.request_pause('boundary','user request')
            assert pause()['mode']=='boundary'
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli,'run_collector',invoke)
    assert cli.run(store)==75 and store.state=='PAUSED'
    assert store.rows['sources'][0]['status']=='RECORDED'
    assert cli.run(store,resume=True)==0
    assert len(calls)==9 and len(set(calls))==9
    assert len(store.rows['sources'][0]['attempts'])==1
    store.verify_evidence()


def test_dispatcher_immediate_pause_preserves_partial_attempt_and_new_directory(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);calls=[]
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);log.write_text('started');calls.append(output)
        if len(calls)==1:
            store.request_pause('cancel','user immediate pause');pause()
            return dict(return_code=-2,cancelled=True,producer_result_present=False,cleanup=dict(forced=False,remaining=[]))
        (output/'result.json').write_text('{}')
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli,'run_collector',invoke)
    assert cli.run(store)==75
    assert cli.run(store,resume=True)==0
    assert len(calls)==10 and calls[0]!=calls[1]
    assert store.summary()['user_interrupted_attempts']==1


def test_crash_recovery_needs_acknowledgement_and_cannot_hide_terminal_failure(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);store.begin_segment(RUNTIME)
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    (output/'result.json').write_text('{"final_state":"FAILED"}')
    with pytest.raises(ValueError,match='acknowledge'):cli.run(store,resume=True)
    assert cli.run(store,resume=True,acknowledge='power loss')==1
    assert store.state=='HALTED' and store.row(group,slot)['status']=='RECORDED'
    assert store.row(group,slot)['verdict']['passed'] is False


def test_plan_only_and_legacy_audit_never_dispatch(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch)
    root=tmp_path/'repo';(root/'artifacts/runs').mkdir(parents=True)
    monkeypatch.setattr(cli,'ROOT',root)
    monkeypatch.setattr(cli,'run_collector',lambda *a,**k:pytest.fail('unexpected dispatch'))
    assert cli.main(['--output-dir',str(root/'artifacts/runs/planned')])==0
    store=flow.Session(root/'artifacts/runs/planned')
    assert store.state=='READY' and not store.events
    assert flow.read(store.root/'status.json')['state']=='READY'
    legacy=tmp_path/'legacy';legacy.mkdir()
    base=old.plan(COMMIT);journal=old.initial_journal(base)
    flow.atomic(legacy/'plan.json',base);flow.atomic(legacy/'journal.json',journal)
    assert cli.main(['--inspect-legacy',str(legacy)])==0
    assert cli.inspect_legacy(legacy)['dispatch_allowed'] is False


def test_derived_status_cannot_forge_completion(tmp_path):
    store=make(tmp_path)
    (store.root/'status.json').write_text('{"state":"COMPLETED","formal_random_gate_passed":true}')
    assert flow.Session(store.root).summary()['state']=='READY'
    assert flow.Session(store.root).summary()['formal_random_gate_passed'] is False


def test_copied_session_cannot_bypass_writer_lock_by_using_another_directory(tmp_path):
    store=make(tmp_path);copy=tmp_path/'copy'
    shutil.copytree(store.root,copy)
    with pytest.raises(ValueError,match='directory identity'):flow.Session(copy)


def test_failed_sources_cannot_complete_without_a_corpus_or_tasks(tmp_path):
    store=make(tmp_path);store.begin_segment(RUNTIME)
    for row in store.base['body']['sources']:
        output=store.begin('sources',row['scene_id']);output.mkdir(parents=True)
        store.terminal('RECORDED',verdict=source_grade(row,1,store.base),return_code=1)
    assert store.next_slot() is None
    with pytest.raises(ValueError,match='incomplete'):store.append('COMPLETED',{})
    assert store.summary()['recorded_tasks']==0


@pytest.mark.parametrize('damage',('number_bool','exit_bool','success_without_exit'))
def test_boolean_metadata_or_unknown_success_exit_is_rejected(tmp_path,damage):
    store=make(tmp_path)
    if damage=='number_bool':
        with pytest.raises(ValueError):store.append('SEGMENT',dict(number=True))
    else:
        store.begin_segment(RUNTIME);row=store.rows['sources'][0]
        output=store.begin('sources',row['scene_id']);output.mkdir(parents=True)
        with pytest.raises(ValueError):store.terminal('RECORDED',verdict=source_grade(row,frozen=store.base),
            return_code=False if damage=='exit_bool' else None)


def test_qualification_profile_cannot_be_borrowed(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    while store.next_slot():finish_task(store)
    store.append('COMPLETED',{})
    with pytest.raises(ValueError,match='qualification'):
        cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.LEGACY)
    assert cli.qualification_reference(store.root,COMMIT,RUNTIME,profiles.FULL_RESET)['plan_id']==store.plan['plan_id']


def test_resume_cannot_change_frozen_cli_flags(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch)
    with pytest.raises(SystemExit):cli.main(['--resume','--execute','--mode','cohort','--output-dir',str(tmp_path)])
    with pytest.raises(SystemExit):cli.main(['--acknowledge-interruption','oops','--output-dir',str(tmp_path)])


def test_unknown_opaque_process_and_reused_pid_are_not_excluded(tmp_path,monkeypatch):
    from panda_manipulation import experiment_process as process
    proc=tmp_path/'proc';(proc/'sys/kernel/random').mkdir(parents=True)
    (proc/'sys/kernel/random/boot_id').write_text('boot-A')
    entry=proc/'900';entry.mkdir();(entry/'status').write_text(f'Uid:\t{os.getuid()}\n')
    def stat(ticks):
        fields=['S','1','900']+['0']*16+[str(ticks)]
        (entry/'stat').write_text('900 (opaque agent) '+' '.join(fields))
    stat(12);(entry/'environ').write_bytes(b'')
    original=Path.read_bytes
    def unreadable(path):
        if path==entry/'environ':raise PermissionError('fixture opaque process')
        return original(path)
    monkeypatch.setattr(Path,'read_bytes',unreadable)
    proof=process.visibility_proof(proc_root=proc)
    with process.ownership_scope(proof):assert process.owned_processes('e'*64,proc_root=proc)==[]
    stat(13)
    with process.ownership_scope(proof),pytest.raises(ValueError):process.owned_processes('e'*64,proc_root=proc)
    with pytest.raises(ValueError):process.visibility_proof(proof,proc_root=proc)
    (proc/'sys/kernel/random/boot_id').write_text('boot-B')
    assert process.visibility_proof(proof,proc_root=proc)['preexisting_opaque'][0]['start_ticks']==13


def test_pid_reuse_between_probe_and_pidfd_send_never_receives_signal(monkeypatch):
    from panda_manipulation import experiment_process as process
    identity=dict(pid=100,start_ticks=20,pgid=100);calls=[];count=[0]
    def live(*args,**kwargs):
        count[0]+=1
        return [identity if count[0]==1 else dict(identity,start_ticks=21)]
    monkeypatch.setattr(process,'owned_processes',live)
    monkeypatch.setattr(process.os,'pidfd_open',lambda pid:123)
    monkeypatch.setattr(process.os,'close',lambda fd:None)
    monkeypatch.setattr(process.signal,'pidfd_send_signal',lambda *args:calls.append(args))
    assert process.signal_owned(identity,'f'*64,signal.SIGINT) is False and not calls


def test_unrelated_visibility_error_never_prevents_stopping_proven_owned_children(monkeypatch):
    from panda_manipulation import experiment_process as process
    child=dict(pid=123,start_ticks=45,pgid=123);active=[child];sent=[]
    def scan(*args,strict=True):
        if strict:raise ValueError('new opaque process; cannot prove global absence')
        return active[:]
    def send(identity,*args):
        sent.append(identity);active.clear();return True
    monkeypatch.setattr(process,'owned_processes',scan)
    monkeypatch.setattr(process,'signal_owned',send)
    report=process.cleanup_owned('e'*64,grace_s=.01)
    assert sent==[child] and report['remaining']==[] and report['visibility_error']
    assert report['forced'] is True


def test_known_completed_task_failure_at_crash_is_not_retried_and_does_not_stop_other_slots(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);store.begin_segment(RUNTIME);finish_sources(store)
    group,slot=store.next_slot();output=store.begin(group,slot);output.mkdir(parents=True)
    (output/'result.json').write_text('{"final_state":"FAILED"}')
    name=store.root/'supervision'/f'{group}-{slot}-001.json'
    flow.atomic(name,dict(return_code=1,cleanup=dict(forced=False,remaining=[])))
    calls=[]
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);(output/'result.json').write_text('{}');log.write_text('closed')
        calls.append(output)
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))
    monkeypatch.setattr(cli,'run_collector',invoke)
    assert cli.run(store,resume=True,acknowledge='dispatcher crashed after collecting a failed task')==1
    assert store.state=='COMPLETED' and len(calls)==5
    assert store.row(group,slot)['verdict']['passed'] is False and len(store.row(group,slot)['attempts'])==1


def test_forced_cleanup_cannot_leave_a_passing_trial_or_be_resumed(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path)
    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);(output/'result.json').write_text('{}');log.write_text('forced')
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=True,remaining=[]))
    monkeypatch.setattr(cli,'run_collector',invoke)
    assert cli.run(store)==1 and store.state=='HALTED'
    assert store.rows['sources'][0]['verdict']['passed'] is False
    with pytest.raises(ValueError):cli.run(store,resume=True)


@pytest.mark.parametrize('moment', ('before_dispatch','during_collection','during_grading'))
def test_package_update_blocks_unscored_attempt_and_next_dispatch(tmp_path,monkeypatch,moment):
    import run_resumable_random_regression as cli
    from panda_manipulation import qualification_package_inventory as packages

    identify=cli.current_identity
    patch_cli(monkeypatch)
    monkeypatch.setattr(cli,'current_identity',identify)
    inventory=packages._record('example\t1.0\tinstalled\n')
    new=packages._record('example\t1.1\tinstalled\n')
    chosen=[new if moment=='before_dispatch' else inventory]
    runtime=dict(RUNTIME,**{packages.KEY:inventory})
    store=flow.Session.create(tmp_path/'session',flow.plan(COMMIT,'qualification','1'*32,runtime))
    monkeypatch.setattr(packages,'capture',lambda:chosen[0])
    monkeypatch.setattr(cli.old,'runtime_identity',lambda:dict(runtime,**{packages.KEY:chosen[0]}))
    calls=[]

    def invoke(command,cwd,output,log,tag,pause):
        output.mkdir(parents=True);(output/'result.json').write_text('{}');log.write_text('normal')
        calls.append(output)
        if moment=='during_collection':chosen[0]=new
        return dict(return_code=0,cancelled=False,producer_result_present=True,cleanup=dict(forced=False,remaining=[]))

    def grade(store,group,row,output,code):
        assert moment=='during_grading'
        chosen[0]=new
        return source_grade(row,code,store.base)

    monkeypatch.setattr(cli,'run_collector',invoke)
    monkeypatch.setattr(cli,'grade',grade)
    with pytest.raises(ValueError,match='dpkg package inventory changed'):
        cli.run(store)
    assert all(row['status']!='RECORDED' for row in store.rows['sources']+store.rows['tasks'])
    if moment=='before_dispatch':
        assert store.state=='READY' and not calls
    else:
        assert store.state=='HALTED' and len(calls)==1
        assert (calls[0]/'result.json').is_file()
        assert len(list((store.root/'supervision').glob('*.json')))==1


def test_ctrl_c_metadata_recheck_is_bounded_read_only_and_logged(tmp_path,monkeypatch):
    import run_resumable_random_regression as cli
    from types import SimpleNamespace
    store=make(tmp_path);calls=[]
    def query():
        calls.append('metadata')
        if len(calls)==1:raise subprocess.CalledProcessError(-signal.SIGINT,['git'])
        return deepcopy(RUNTIME)
    value=cli.metadata_call(store,'unit metadata',query,SimpleNamespace(mode='boundary'))
    assert value==RUNTIME and calls==['metadata','metadata']
    assert store.summary()['metadata_rechecks']==1 and store.summary()['total_attempts']==0
    def repeated():raise subprocess.CalledProcessError(-signal.SIGINT,['git'])
    with pytest.raises(subprocess.CalledProcessError):
        cli.metadata_call(store,'bounded',repeated,SimpleNamespace(mode='boundary'))
    with pytest.raises(subprocess.CalledProcessError):cli.metadata_call(store,'not a pause',repeated)


def test_pause_arriving_during_preflight_does_not_start_a_new_attempt(tmp_path,monkeypatch):
    cli=patch_cli(monkeypatch);store=make(tmp_path);calls=[0]
    def identity(store,*args):
        calls[0]+=1
        if calls[0]==3:store.request_pause('boundary','pause during metadata preflight')
        return deepcopy(RUNTIME)
    monkeypatch.setattr(cli,'current_identity',identity)
    monkeypatch.setattr(cli,'run_collector',lambda *args:pytest.fail('dispatch after preflight pause'))
    assert cli.run(store)==75 and store.state=='PAUSED' and store.summary()['total_attempts']==0
