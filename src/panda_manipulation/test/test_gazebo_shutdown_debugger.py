"""Server diagnostics remain opt-in, identity checked and separate from acceptance."""
from pathlib import Path
from types import SimpleNamespace
import pytest
from test_native_task_debugger import fixture as native_fixture
import run_mtc_gazebo_smoke as runner


def fixture(tmp_path,monkeypatch):
    values=native_fixture(tmp_path,monkeypatch,debuggee='gzserver',
        script=runner.ROOT/'scripts/diagnostics/gazebo_shutdown.gdb')
    process,log,proc,native,signals,closed=values
    log.write_text(log.read_text().replace('mtc_manipulation_smoke','gzserver').replace('PANDA_NATIVE_TASK','PANDA_GAZEBO'))
    original=runner.signal.pidfd_send_signal
    def send(fd,sig):
        original(fd,sig)
        log.write_text(log.read_text().replace('PANDA_NATIVE_TASK','PANDA_GAZEBO'))
    monkeypatch.setattr(runner.signal,'pidfd_send_signal',send)
    return values


def test_server_snapshot_checks_its_own_role_and_separately_grouped_child(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native,role='gazebo')
    assert report['role']=='gazebo' and report['stack_complete'] and report['inferior_exit_verified']
    assert signals==[(17,runner.signal.SIGINT)] and closed==[18,17]
    assert not report['root_cause_verified']


@pytest.mark.parametrize('damage',['script','role','group','child_ticks','child_executable','duplicate'])
def test_server_diagnostic_never_signals_an_unverified_identity(tmp_path,monkeypatch,damage):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    if damage=='script':
        path=proc/'123/cmdline';path.write_bytes(path.read_bytes().replace(b'gazebo_shutdown.gdb',b'native_task.gdb'))
    elif damage=='group':process.pid=78
    elif damage=='child_ticks':
        path=proc/'456/stat';path.write_text(path.read_text().replace('1111','1112'))
    elif damage=='child_executable':
        native=tmp_path/'other';native.touch()
    elif damage=='duplicate':log.write_text(log.read_text()*2)
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native,
        role='native_task' if damage=='role' else 'gazebo')
    assert not report['requested'] and 'error' in report and signals==[]


def test_server_post_cleanup_exit_evidence_does_not_use_task_marker(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    monkeypatch.setattr(runner.select,'select',lambda readers,*args:(readers,[],[]))
    assert runner.native_debuggee_exit_evidence(log,proc_root=proc,role='gazebo')['verified']
    assert not runner.native_debuggee_exit_evidence(log,proc_root=proc)['verified']
    assert not signals


def test_gazebo_debugger_requires_native_and_is_mutually_exclusive():
    default=runner.launch_command(Path('/tmp/x'))
    assert '--launch-prefix' not in default
    command=runner.launch_command(Path('/tmp/x'),native_services=True,debug_gazebo=True)
    assert command[command.index('--launch-prefix-filter')+1]=='^gzserver$'
    assert '--return-child-result' in command[3] and 'gazebo_shutdown.gdb' in command[3]
    assert 'sigterm_timeout:=30' not in command
    for settings in (dict(),dict(native_services=True,debug_native_task=True),dict(native_services=True,debug_move_group=True)):
        with pytest.raises(ValueError):runner.launch_command(Path('/tmp/x'),debug_gazebo=True,**settings)


def test_unknown_debugger_role_is_rejected():
    with pytest.raises(ValueError):runner.debugger_profile('anything')


def test_stop_timeout_snapshots_owned_debugger_but_never_claims_clean_exit(tmp_path,monkeypatch):
    log=tmp_path/'launch.log';log.write_text('[INFO] [gdb-1]: process started with pid [123]\n')
    monkeypatch.setattr(runner.subprocess,'run',lambda *args,**kwargs:SimpleNamespace(returncode=0,stdout='data: true\n',stderr=''))
    times=iter([0.,6.]);monkeypatch.setattr(runner.time,'monotonic',lambda:next(times))
    calls=[]
    def snapshot(process,path,**kwargs):
        calls.append((process.pid,path,kwargs));return dict(requested=True,stack_complete=True)
    monkeypatch.setattr(runner,'interrupt_owned_native_debugger',snapshot)
    report=runner.stop_gazebo_service({'GZ_PARTITION':'owned'},log,77,debug_gazebo=True)
    assert report['acknowledged'] and not report['clean_exit_observed']
    assert report['debugger_snapshot']['stack_complete']
    assert calls==[(77,log,dict(role='gazebo'))]


@pytest.mark.parametrize('marker,exited,expected',[(True,True,True),(False,True,False),(True,False,False)])
def test_clean_debugger_wrapper_is_not_enough_without_inferior_exit(tmp_path,monkeypatch,marker,exited,expected):
    log=tmp_path/'launch.log'
    log.write_text('[INFO] [gdb-1]: process has finished cleanly [pid 123]\n'+
        ('PANDA_GAZEBO_EXITED_WITHOUT_STACK\n' if marker else ''))
    monkeypatch.setattr(runner.subprocess,'run',lambda *args,**kwargs:SimpleNamespace(returncode=0,stdout='data: true\n',stderr=''))
    ticks=iter([0.,0.]);monkeypatch.setattr(runner.time,'monotonic',lambda:next(ticks))
    monkeypatch.setattr(runner,'native_debuggee_exit_evidence',lambda *args,**kwargs:dict(verified=exited))
    monkeypatch.setattr(runner,'interrupt_owned_native_debugger',lambda *args,**kwargs:dict(requested=False))
    report=runner.stop_gazebo_service({'GZ_PARTITION':'owned'},log,77,debug_gazebo=True)
    assert report['clean_exit_observed'] is expected


def test_server_debugger_script_retains_original_exit_or_snapshots_before_kill():
    text=(runner.ROOT/'scripts/diagnostics/gazebo_shutdown.gdb').read_text()
    assert 'set debuginfod enabled off' in text and 'set disable-randomization off' in text
    assert text.index('PANDA_GAZEBO_STACK_BEGIN')<text.index('thread apply all bt 32')
    assert text.index('PANDA_GAZEBO_STACK_END')<text.index("gdb.execute('kill')")
    assert 'PANDA_GAZEBO_EXITED_WITHOUT_STACK' in text
