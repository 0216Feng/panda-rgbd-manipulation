"""Owned attach mechanism tests, not moving-robot or shutdown-cause evidence."""
import hashlib,json,os,subprocess,sys,time
from pathlib import Path
import pytest
import signal
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import owned_gazebo_attach as attach
import run_gazebo_physics_benchmark as physics


def test_rejected_process_identity_never_receives_stop_or_kill(tmp_path,monkeypatch):
    sdk=tmp_path/'gzserver';sdk.write_text('sdk fixture');base=tmp_path/'proc/123';base.mkdir(parents=True)
    fields=['S','999','222']+['0']*19;fields[19]='100';(base/'stat').write_text('123 (gzserver) '+' '.join(fields))
    (base/'exe').symlink_to(sdk);(base/'environ').write_bytes(b'GZ_PARTITION=owned\0')
    log=tmp_path/'log';log.write_text('PANDA_GAZEBO_ATTACHABLE '+json.dumps(dict(pid=123,pgid=222,owner_pid=os.getpid(),start_ticks=100,
        sha256=hashlib.sha256(sdk.read_bytes()).hexdigest(),executable=str(sdk)))+'\n')
    signals=[];closed=[];monkeypatch.setattr(attach,'SDK',sdk)
    monkeypatch.setattr(attach.os,'pidfd_open',lambda *args:321)
    monkeypatch.setattr(attach.os,'close',closed.append)
    monkeypatch.setattr(attach.signal,'pidfd_send_signal',lambda *args:signals.append(args))
    report=attach.attach_after_failed_stop(log,222,dict(GZ_PARTITION='owned'),proc_root=tmp_path/'proc')
    assert report['requested'] is False and signals==[] and closed==[321]
    assert 'identity changed' in report['error']
    assert report['identity_checks']['parent'] is False


def test_wrapper_and_post_stop_prefix_are_opt_in_and_mutually_exclusive():
    base=['ros2','launch','pkg','file'];result=physics.gazebo_diagnostic_command(base,False,True)
    assert 'allow_owned_gazebo_attach.py' in result[3] and '--owner-pid '+str(os.getpid()) in result[3]
    assert result[4:6]==['--launch-prefix-filter','^gzserver$']
    with pytest.raises(ValueError):physics.gazebo_diagnostic_command(base,True,True)
    with pytest.raises(ValueError):physics.gazebo_diagnostic_command(['bash','unknown'],False,True)


def test_gdb_timeout_retains_partial_output_without_promoting_stack_or_clean_exit(tmp_path,monkeypatch):
    sdk=tmp_path/'sdk';sdk.write_text('SDK fixture');base=tmp_path/'proc/123';base.mkdir(parents=True)
    fields=['S','222','222']+['0']*19;fields[19]='100'
    def stat():(base/'stat').write_text('123 (gzserver) '+' '.join(fields))
    stat();(base/'exe').symlink_to(sdk);(base/'environ').write_bytes(b'GZ_PARTITION=owned\0')
    log=tmp_path/'log';log.write_text('PANDA_GAZEBO_ATTACHABLE '+json.dumps(dict(pid=123,pgid=222,owner_pid=os.getpid(),start_ticks=100,
        sha256=hashlib.sha256(sdk.read_bytes()).hexdigest()))+'\n')
    signals=[];closed=[];state=dict(killed=False)
    monkeypatch.setattr(attach,'SDK',sdk);monkeypatch.setattr(attach.os,'pidfd_open',lambda *args:321)
    monkeypatch.setattr(attach.os,'close',closed.append)
    def send(descriptor,value):
        assert descriptor==321;signals.append(value)
        if value==signal.SIGSTOP:fields[0]='T';stat()
        if value==signal.SIGKILL:state['killed']=True
    monkeypatch.setattr(attach.signal,'pidfd_send_signal',send)
    monkeypatch.setattr(attach.select,'select',lambda *args:([321] if state['killed'] else [],[],[]))
    def timeout(*args,**kwargs):
        assert kwargs['timeout']==5
        raise subprocess.TimeoutExpired(args[0],5,output=b'Thread 1 partial frame',stderr=b'partial diagnostic stderr')
    monkeypatch.setattr(attach.subprocess,'run',timeout)
    result=attach.attach_after_failed_stop(log,222,dict(GZ_PARTITION='owned'),proc_root=tmp_path/'proc')
    assert result['timed_out'] and result['partial_output_retained'] and result['stack_complete'] is False
    assert result['clean_exit_claimed'] is False and result['owned_server_exit_verified'] and closed==[321]
    assert signals==[signal.SIGSTOP,signal.SIGKILL]
    assert 'Thread 1 partial frame' in log.read_text() and 'PANDA_GAZEBO_ATTACH_PARTIAL_STACK_END' in log.read_text()


def test_real_process_scoped_permission_survives_sdk_exec_and_owned_attach_is_bounded(tmp_path):
    log=tmp_path/'launch.log';wrapper=ROOT/'scripts/diagnostics/allow_owned_gazebo_attach.py'
    environment=physics.isolated_trial_environment(997)
    world="<sdf version='1.9'><world name='owned_attach_test'><physics name='physics' type='ignored'><max_step_size>0.001</max_step_size></physics></world></sdf>"
    code="import subprocess,sys; p=subprocess.Popen(sys.argv[1:]); p.wait()"
    command=[sys.executable,str(wrapper),'--owner-pid',str(os.getpid()),'--',str(attach.SDK),'--ros-args','-p','world_sdf_string:='+world]
    with log.open('w') as stream:
        launcher=subprocess.Popen([sys.executable,'-c',code]+command,env=environment,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
    marker=None;ready=False
    try:
        deadline=time.monotonic()+12.
        while time.monotonic()<deadline and launcher.poll() is None:
            lines=[v for v in log.read_text().splitlines() if 'PANDA_GAZEBO_ATTACHABLE ' in v]
            if lines:
                marker=json.loads(lines[0].split('PANDA_GAZEBO_ATTACHABLE ',1)[1])
                try:
                    base=Path(f"/proc/{marker['pid']}")
                    fields=(base/'stat').read_text().rsplit(')',1)[1].split()
                    ready=(fields[0] not in ('Z','X') and int(fields[1])==launcher.pid
                        and int(fields[2])==launcher.pid and int(fields[19])==marker['start_ticks']
                        and (base/'exe').resolve(strict=True)==attach.SDK.resolve()
                        and os.fsencode('GZ_PARTITION='+environment['GZ_PARTITION']) in (base/'environ').read_bytes().split(b'\0'))
                    if ready:break
                except OSError:pass
            time.sleep(.02)
        assert marker is not None
        assert ready,dict(marker=marker,launcher_return_code=launcher.poll(),log=log.read_text())
        report=attach.attach_after_failed_stop(log,launcher.pid,environment)
        assert report.get('stack_complete') is True,report
        assert report['identity_stable'] and report['owned_server_exit_verified'] and report['clean_exit_claimed'] is False
        assert 'PANDA_GAZEBO_ATTACH_STACK_END' in log.read_text()
    finally:
        try:launcher.wait(timeout=10.)
        except subprocess.TimeoutExpired:
            if marker is not None:
                try:
                    descriptor=os.pidfd_open(marker['pid'],0)
                    fields=Path(f"/proc/{marker['pid']}/stat").read_text().rsplit(')',1)[1].split()
                    if int(fields[19])==marker['start_ticks'] and int(fields[2])==launcher.pid:
                        import signal
                        signal.pidfd_send_signal(descriptor,signal.SIGKILL)
                    os.close(descriptor)
                except ProcessLookupError:pass
            launcher.wait(timeout=5.)
