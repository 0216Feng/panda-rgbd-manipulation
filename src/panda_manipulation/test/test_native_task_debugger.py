"""Debugger targeting cannot weaken default cleanup or signal unowned processes."""
from pathlib import Path
from types import SimpleNamespace
import ast
import sys

import pytest

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import run_mtc_gazebo_smoke as runner


def fixture(tmp_path,monkeypatch,*,group=77,exe='gdb',debuggee='mtc_manipulation_smoke',script=None):
    proc=tmp_path/'proc';base=proc/'123';base.mkdir(parents=True)
    executable=tmp_path/exe;executable.touch();(base/'exe').symlink_to(executable)
    native=tmp_path/debuggee;native.touch()
    fields=['S','1',str(group)]+['0']*16+['999']
    (base/'stat').write_text('123 (debugger (with spaces)) '+' '.join(fields))
    command=['gdb','--batch','-x',str(script or ROOT/'scripts/diagnostics/native_task.gdb'),'--args',str(native)]
    (base/'cmdline').write_bytes(b'\0'.join(arg.encode() for arg in command)+b'\0')
    child=proc/'456';child.mkdir()
    child_fields=['S','123','456']+['0']*16+['1111']
    (child/'stat').write_text('456 (native task) '+' '.join(child_fields))
    (child/'exe').symlink_to(native)
    log=tmp_path/'launch.log'
    log.write_text('[INFO] [mtc_manipulation_smoke-1]: process started with pid [123]\n'
                   'PANDA_NATIVE_TASK_INFERIOR pid=456 pgid=456 start_ticks=1111\n')
    signals=[];closed=[]
    state={'exited':False}
    monkeypatch.setattr(runner.os,'pidfd_open',lambda pid,flags: 17 if pid==123 else 18)
    def send(fd,sig):
        signals.append((fd,sig))
        log.write_text(log.read_text()+'PANDA_NATIVE_TASK_STACK_BEGIN\nPANDA_NATIVE_TASK_STACK_END\n')
        state['exited']=True
    monkeypatch.setattr(runner.signal,'pidfd_send_signal',send)
    monkeypatch.setattr(runner.select,'select',lambda readers,*args: (readers if state['exited'] else [],[],[]))
    monkeypatch.setattr(runner.os,'close',closed.append)
    return SimpleNamespace(pid=77),log,proc,native,signals,closed


def test_interrupts_only_verified_owned_debugger_by_pidfd(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is True and report['stack_complete'] is True
    assert report['identity']['pgid']==77 and report['identity']['start_ticks']==999
    assert report['root_cause_verified'] is False
    assert signals==[(17,runner.signal.SIGINT)] and closed==[18,17]
    assert report['inferior_identity']['pgid']==456 and report['inferior_exit_verified'] is True


def test_launch_ros_gdb_label_still_requires_the_same_exact_pidfd_identity(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    log.write_text(log.read_text().replace('[mtc_manipulation_smoke-1]','[gdb-1]'))
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is True and report['inferior_exit_verified'] is True
    assert signals==[(17,runner.signal.SIGINT)] and closed==[18,17]


def test_wrapper_exit_is_scoped_to_debug_mode_not_a_native_task_pid(tmp_path):
    log=tmp_path/'launch.log'
    log.write_text('[INFO] [gdb-16]: process started with pid [123]\n'
                   '[INFO] [gdb-16]: process has finished cleanly [pid 123]\n')
    report=runner.wait_native_terminal_exit(log,.1,debug_native_task=True)
    assert report['observed_clean_exit'] is True and report['process_role']=='debugger_wrapper'
    assert runner.wait_native_terminal_exit(log,.01)['observed_clean_exit'] is False


@pytest.mark.parametrize('damage',['group','exe','debuggee','script','duplicate','missing'])
def test_rejects_unowned_wrong_or_ambiguous_process(tmp_path,monkeypatch,damage):
    values=dict(group=78) if damage=='group' else dict(exe='unrelated') if damage=='exe' else (
        dict(script=tmp_path/'other.gdb') if damage=='script' else {})
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch,**values)
    if damage=='debuggee':
        native=tmp_path/'different';native.write_text('')
    if damage=='duplicate':log.write_text(log.read_text()*2)
    if damage=='missing':log.write_text('no owned start marker\n')
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is False and report['stack_complete'] is False and 'error' in report
    assert signals==[]
    assert closed==([] if damage in ('duplicate','missing') else [17])


def test_missing_pidfd_support_never_falls_back_to_bare_pid_signal(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    def unavailable(*args):raise OSError('pidfd unavailable')
    monkeypatch.setattr(runner.os,'pidfd_open',unavailable)
    monkeypatch.setattr(runner.os,'kill',lambda *args: pytest.fail('bare PID signal is forbidden'))
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is False and 'pidfd unavailable' in report['error']
    assert signals==[] and closed==[]


@pytest.mark.parametrize('stack',[False,True])
def test_already_exited_or_captured_debugger_is_not_signaled(tmp_path,monkeypatch,stack):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    log.write_text(log.read_text()+('PANDA_NATIVE_TASK_STACK_BEGIN\nPANDA_NATIVE_TASK_STACK_END\n' if stack else
                   'PANDA_NATIVE_TASK_EXITED_WITHOUT_STACK\n'))
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is False and report['stack_complete'] is stack
    assert signals==[] and closed==([18] if stack else [])


@pytest.mark.parametrize('damage',['parent','group','ticks','exe','missing'])
def test_separately_grouped_inferior_is_verified_before_any_signal(tmp_path,monkeypatch,damage):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    child=proc/'456'
    if damage=='exe':
        (child/'exe').unlink()
        other=tmp_path/'other';other.write_text('');(child/'exe').symlink_to(other)
    elif damage=='missing':
        log.write_text(log.read_text().split('PANDA_NATIVE_TASK_INFERIOR',1)[0])
    else:
        fields=['S','999' if damage=='parent' else '123','999' if damage=='group' else '456']+['0']*16+[
            '9999' if damage=='ticks' else '1111']
        (child/'stat').write_text('456 (native) '+' '.join(fields))
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['requested'] is False and 'error' in report
    assert signals==[] and closed==([17] if damage=='missing' else [18,17])


@pytest.mark.parametrize('kind',['live','gone','reused','exited'])
def test_post_cleanup_checks_recorded_inferior_without_signaling(tmp_path,monkeypatch,kind):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    if kind=='gone':
        def missing(*args):raise ProcessLookupError()
        monkeypatch.setattr(runner.os,'pidfd_open',missing)
    elif kind=='reused':
        path=proc/'456/stat';path.write_text(path.read_text().replace('1111','2222'))
    elif kind=='exited':
        monkeypatch.setattr(runner.select,'select',lambda readers,*args: (readers,[],[]))
    report=runner.native_debuggee_exit_evidence(log,proc_root=proc)
    assert report['verified'] is (kind!='live')
    assert signals==[]


def test_stalled_debugger_cannot_leave_its_escaped_inferior_alive(tmp_path,monkeypatch):
    process,log,proc,native,signals,closed=fixture(tmp_path,monkeypatch)
    exited={'value':False}
    def send(fd,sig):
        signals.append((fd,sig))
        if fd==18 and sig==runner.signal.SIGKILL:exited['value']=True
    monkeypatch.setattr(runner.signal,'pidfd_send_signal',send)
    monkeypatch.setattr(runner.select,'select',lambda readers,*args: (readers if exited['value'] else [],[],[]))
    ticks=iter([0.,0.,6.,6.])
    monkeypatch.setattr(runner.time,'monotonic',lambda: next(ticks))
    report=runner.interrupt_owned_native_debugger(process,log,proc_root=proc,native_executable=native)
    assert report['stack_complete'] is False and report['inferior_exit_verified'] is True
    assert report['inferior_kill_after_diagnostic_deadline'] is True
    assert signals==[(17,runner.signal.SIGINT),(18,runner.signal.SIGKILL)] and closed==[18,17]


def test_native_debugger_is_scoped_and_does_not_extend_shutdown_budgets():
    command=runner.launch_command(Path('/tmp/evidence with spaces'),debug_native_task=True)
    assert command[command.index('--launch-prefix-filter')+1]=='^mtc_manipulation_smoke$'
    prefix=command[command.index('--launch-prefix')+1]
    assert '--return-child-result' in prefix and 'native_task.gdb' in prefix
    assert 'sigterm_timeout:=30' not in command
    with pytest.raises(ValueError):
        runner.launch_command(Path('/tmp/evidence'),debug_move_group=True,debug_native_task=True)
    default=runner.launch_command(Path('/tmp/evidence'))
    assert '--launch-prefix' not in default


def test_gdb_script_captures_before_terminating_only_its_selected_inferior():
    script=(ROOT/'scripts/diagnostics/native_task.gdb').read_text()
    assert 'handle SIGINT stop print nopass' in script
    assert 'set debuginfod enabled off' in script
    assert script.index('PANDA_NATIVE_TASK_STACK_BEGIN') < script.index('thread apply all bt 32')
    assert script.index('PANDA_NATIVE_TASK_STACK_END') < script.index('gdb.execute("kill")')
    assert '--return-child-result' in runner.launch_command(Path('/tmp/x'),debug_native_task=True)[3]


def test_nested_mtc_node_does_not_override_the_requested_global_debugger_with_empty_prefix():
    tree=ast.parse((ROOT/'src/panda_manipulation/launch/mtc_plan_smoke.launch.py').read_text())
    node=next(item.value for item in ast.walk(tree) if isinstance(item,ast.Assign)
        and any(isinstance(target,ast.Name) and target.id=='mtc_node' for target in item.targets))
    prefix=next(keyword.value for keyword in node.keywords if keyword.arg=='prefix')
    assert isinstance(prefix,ast.IfExp)
    assert isinstance(prefix.orelse,ast.Constant) and prefix.orelse.value is None
    assert isinstance(prefix.body,ast.Constant) and prefix.body.value.startswith('gdb ')
