from copy import deepcopy
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import python_execution_lifecycle as lifecycle


def fixture(tmp_path, monkeypatch, *, ack=True, graceful=True, complete=True, error=False):
    log = tmp_path / 'launch.log'
    log.write_text('[INFO] [gzserver-1]: process started with pid [1]\n'
                   '[INFO] [observer-2]: process started with pid [2]\n')
    tail = '[INFO] [gzserver-1]: process has finished cleanly [pid 1]\n'
    if complete:
        tail += '[INFO] [observer-2]: process has finished cleanly [pid 2]\n'
    if error:
        tail += 'Traceback (most recent call last)\n'
    process = NS(stdout=io.StringIO(tail), pid=123)
    calls = []
    env = {'GZ_PARTITION': 'owned'}
    def stop_server(environment, launch_log, owned_pgid):
        assert owned_pgid == process.pid
        calls.append(('server', environment, launch_log))
        return dict(acknowledged=ack, clean_exit_observed=ack)
    def stop_parent(parent):
        calls.append(('parent', parent))
        return dict(graceful_launch_exit=graceful, residual_owned_group=False, launch_return_code=0,
                    signals=['SIGINT'] if graceful else ['SIGINT', 'SIGTERM'])
    monkeypatch.setattr(lifecycle, 'stop_gazebo_service', stop_server)
    monkeypatch.setattr(lifecycle, 'stop_owned_group', stop_parent)
    return process, env, log, calls


@pytest.mark.parametrize('case', ['clean', 'unconfirmed', 'timed_out'])
def test_sdk_only_waits_for_parent_before_bounded_cleanup(tmp_path, monkeypatch, case):
    import subprocess
    process, env, log, calls = fixture(tmp_path, monkeypatch, ack=case != 'unconfirmed',
                                       graceful=case == 'clean')
    def wait(timeout):
        calls.append(('wait', timeout))
        if case == 'timed_out':
            raise subprocess.TimeoutExpired('launch', timeout)
        return 0
    process.wait = wait
    result = lifecycle.finish_launch(process, env, log, sdk_only=True)
    assert result['strict_shutdown_verified'] == (case == 'clean')
    assert calls[1:-1] == ([] if case == 'unconfirmed' else [('wait', 2.0)])
    assert calls[-1] == ('parent', process)


def test_retains_shutdown_exits_and_uses_cooperative_stop_then_parent_sigint(tmp_path, monkeypatch):
    process, env, log, calls = fixture(tmp_path, monkeypatch)
    result = lifecycle.finish_launch(process, env, log)
    assert result['strict_shutdown_verified'] is True
    assert result['shutdown_health']['started_nodes'] == ['gzserver-1', 'observer-2']
    assert result['shutdown_health']['clean_exit_nodes'] == ['gzserver-1', 'observer-2']
    assert result['cleanup']['log_drain_completed'] is True
    assert calls[0] == ('server', env, log) and calls[1] == ('parent', process)


@pytest.mark.parametrize('observers,quiescence,original_error,expected', [
    (True, True, False, True), (True, False, False, False),
    (True, True, True, False), (False, False, False, True),
])
def test_optional_terminal_request_precedes_sdk_and_never_masks_lifecycle_failure(
        tmp_path, monkeypatch, observers, quiescence, original_error, expected):
    process, env, log, calls = fixture(tmp_path, monkeypatch, error=original_error)

    def request(path, pid, environment):
        assert path == log and pid == process.pid and environment == env
        calls.append(('quiesce', path))
        return dict(requested=True, verified=quiescence, exit_observed_monotonic_s=0.)

    monkeypatch.setattr(lifecycle, 'quiesce_terminal_pipeline', request)
    result = lifecycle.finish_launch(process, env, log, terminal_quiescence_diagnostic=True,
                                     terminal_observers_verified=observers)
    assert [x[0] for x in calls] == (['quiesce', 'server', 'parent'] if observers else ['server', 'parent'])
    assert result['strict_shutdown_verified'] is expected
    assert result['shutdown_health']['terminal_quiescence_verified'] is quiescence
    assert result['cleanup']['terminal_quiescence']['requested'] is observers


@pytest.mark.parametrize('change', ['ack', 'graceful', 'complete', 'error'])
def test_cannot_certify_missing_ack_escalation_missing_exits_or_traceback(tmp_path, monkeypatch, change):
    process, env, log, _ = fixture(tmp_path, monkeypatch, **{change: change == 'error'})
    assert lifecycle.finish_launch(process, env, log)['strict_shutdown_verified'] is False


def test_log_drain_error_is_not_hidden_by_clean_process_markers(tmp_path, monkeypatch):
    process, env, log, _ = fixture(tmp_path, monkeypatch)
    log.write_text(log.read_text() + process.stdout.read())
    class BrokenPipe:
        def __iter__(self):
            raise OSError('owned log pipe failed')
    process.stdout = BrokenPipe()
    result = lifecycle.finish_launch(process, env, log)
    assert result['cleanup']['log_drain_errors'] == ['owned log pipe failed']
    assert result['strict_shutdown_verified'] is False


@pytest.mark.parametrize('inferior_exited',[False,True])
def test_gazebo_debug_diagnostic_requires_separate_inferior_exit_and_marks_interference(tmp_path,monkeypatch,inferior_exited):
    process,env,log,calls=fixture(tmp_path,monkeypatch)
    def stop(environment,path,group,*,debug_gazebo):
        assert debug_gazebo and group==process.pid;return dict(acknowledged=True,clean_exit_observed=True)
    monkeypatch.setattr(lifecycle,'stop_gazebo_service',stop)
    monkeypatch.setattr(lifecycle,'native_debuggee_exit_evidence',lambda path,role:dict(verified=inferior_exited,observed_live=not inferior_exited))
    result=lifecycle.finish_launch(process,env,log,debug_gazebo=True)
    assert result['shutdown_health']['debugger_observer_interference'] is True
    assert result['strict_shutdown_verified'] is inferior_exited
    assert result['cleanup']['gazebo_debuggee_exit']['verified'] is inferior_exited
def test_control_bridge_receipt_keeps_launch_terminal_and_gdb_evidence_separate(tmp_path):
    from owned_gazebo_attach import finish_control_bridge_witness
    p=tmp_path/'gdb.log'
    p.write_text('PANDA_CONTROL_BRIDGE_GDB_ARMED\nPANDA_CONTROL_BRIDGE_GDB_SIGSEGV\n#0  example()\n')
    raw=('[INFO] [bridge-other]: process has finished cleanly [pid 245]\n'
         '[ERROR] [bridge]: process has died [pid 24, exit code -11]\n')
    row=finish_control_bridge_witness((None,p,{'armed':True,'identity':{'pid':24}}),raw)
    assert row['signal_seen'] and row['stack_present'] and row['bridge_gdb_exit']==[]
    assert len(row['launch_bridge_terminal'])==1 and 'exit code -11' in row['launch_bridge_terminal'][0]


def test_full_graph_bridge_witness_reuses_the_normal_bridge_executable_prefix(monkeypatch):
    from run_gazebo_physics_benchmark import control_bridge_witness_command
    monkeypatch.setattr('run_gazebo_physics_benchmark.shutil.which',lambda _: '/usr/bin/gdb')
    original=['ros2','launch','panda_manipulation','gazebo_pick.launch.py','sdk_render_worker_profile:=llvmpipe_workers_8']
    command=control_bridge_witness_command(original)
    assert command[:2]+command[6:]==original
    assert command[5]=='^parameter_bridge$' and '--role control_bridge' in command[3]


def test_ordered_bridge_target_is_the_live_control_route_in_the_same_session(tmp_path):
    proc=tmp_path/'proc'
    executable=tmp_path/'native-bridge'
    executable.write_bytes(b'installed executable')
    log=''
    for pid,name in ((1001,'gazebo_bridge'),(1002,'gazebo_rgbd_bridge'),(1003,lifecycle.ACQUISITION_NODE)):
        d=proc/str(pid);d.mkdir(parents=True)
        (d/'cmdline').write_bytes(f'{executable}\0-r\0__node:={name}\0'.encode())
        (d/'environ').write_bytes(b'GZ_PARTITION=owned\0')
        fields=['S','99','99','99']+['0']*15+['8800']
        (d/'stat').write_text(f'{pid} (parameter_bri) '+' '.join(fields))
        (d/'exe').symlink_to(executable)
        log+=f'[INFO] [parameter_bridge-{pid}]: process started with pid [{pid}]\n'
    route=f'[parameter_bridge-1003] [INFO] [1] [{lifecycle.ACQUISITION_NODE}]: {lifecycle.ACQUISITION_ROUTE} (Lazy 0)\n'
    target=lifecycle.live_control_bridge(log+route,99,{'GZ_PARTITION':'owned'},proc_root=proc,executable=executable)
    assert target['pid']==1001 and target['start_ticks']==8800
    observed=lifecycle.live_control_bridge(log+route,99,{'GZ_PARTITION':'owned'},proc_root=proc,executable=executable,
                                          node=lifecycle.ACQUISITION_NODE)
    assert observed['pid']==1003 and observed['launch_label']=='parameter_bridge-1003'
    with pytest.raises(ValueError,match='start and route'):
        lifecycle.live_control_bridge(log+route.replace('-1003','-1002'),99,{'GZ_PARTITION':'owned'},
                                      proc_root=proc,executable=executable,node=lifecycle.ACQUISITION_NODE)
    with pytest.raises(ValueError,match='unique live owned'):
        lifecycle.live_control_bridge(log,98,{'GZ_PARTITION':'owned'},proc_root=proc,executable=executable)


def test_ordered_bridge_requires_sdk_receipt_and_parent_order():
    no_stop=lifecycle.stop_control_bridge_before_parent(Path('/not-read'),3,{},
        {'acknowledged':False,'clean_exit_observed':False})
    assert no_stop['signalled'] is False
    line='[INFO] [parameter_bridge-7]: process has finished cleanly [pid 11]'
    report=dict(policy=lifecycle.ORDERED_BRIDGE_POLICY,identity={'pid':11},terminal=[line],signalled=True,
                verified=True,signal='SIGINT',sent_monotonic_s=1.,exit_observed_monotonic_s=2.,
                parent_shutdown_started_s=2.1)
    stop={'acknowledged':True,'clean_exit_observed':True}
    assert lifecycle.replay_ordered_bridge(report,line+'\n',stop)
    with pytest.raises(ValueError,match='chronology'):
        lifecycle.replay_ordered_bridge(dict(report,parent_shutdown_started_s=1.9),line,stop)
    with pytest.raises(ValueError,match='receipt'):
        lifecycle.replay_ordered_bridge(report,line.replace('pid 11','pid 115'),stop)


def test_frozen_ordered_bridge_requires_its_installed_digest_and_native_receipt():
    from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY
    policy=lifecycle.ORDERED_BRIDGE_POLICY
    runtime={EXIT_RUNTIME_KEY:dict(policy=policy,bridge_sha256='b'*64)}
    config=dict(control_bridge_exit_policy=policy)
    line='[INFO] [parameter_bridge-7]: process has finished cleanly [pid 11]'
    order=dict(policy=policy,identity={'pid':11,'executable_sha256':'b'*64},terminal=[line],
               signalled=True,verified=True,signal='SIGINT',sent_monotonic_s=1.,
               exit_observed_monotonic_s=2.,parent_shutdown_started_s=2.1)
    cleanup=dict(ordered_control_bridge=order,gazebo_stop_service=dict(acknowledged=True,clean_exit_observed=True))
    health=dict(ordered_bridge_exit_verified=True)
    lifecycle.verify_frozen_bridge_exit(runtime,config,cleanup,health,line)
    with pytest.raises(ValueError,match='policy differs'):
        lifecycle.verify_frozen_bridge_exit(runtime,{},cleanup,health,line)
    with pytest.raises(ValueError,match='unregistered'):
        lifecycle.verify_frozen_bridge_exit({}, {}, cleanup,health,line)
    order['identity']['executable_sha256']='c'*64
    with pytest.raises(ValueError,match='fingerprint differs'):
        lifecycle.verify_frozen_bridge_exit(runtime,config,cleanup,health,line)


def test_failed_ordered_exit_still_runs_parent_cleanup_without_passing(tmp_path,monkeypatch):
    process,env,log,calls=fixture(tmp_path,monkeypatch)
    def ordered(path,pid,environment,server_stop):
        assert server_stop['acknowledged']
        assert (path,pid,environment)==(log,process.pid,env)
        calls.append(('ordered',pid))
        return dict(policy=lifecycle.ORDERED_BRIDGE_POLICY,verified=False)
    monkeypatch.setattr(lifecycle,'stop_control_bridge_before_parent',ordered)
    result=lifecycle.finish_launch(process,env,log,ordered_bridge=True)
    assert [c[0] for c in calls]==['server','ordered','parent']
    assert result['strict_shutdown_verified'] is False


def dual_bridge_text():
    result=''
    for pid,n,node,route in ((11,7,lifecycle.CONTROL_NODE,lifecycle.CONTROL_CLOCK_ROUTE),
                             (12,2,lifecycle.ACQUISITION_NODE,lifecycle.ACQUISITION_ROUTE)):
        label=f'parameter_bridge-{n}'
        result+=(f'[INFO] [{label}]: process started with pid [{pid}]\n'
                 f'[{label}] [INFO] [1] [{node}]: {route} (Lazy 0)\n'
                 f'[INFO] [{label}]: process has finished cleanly [pid {pid}]\n')
    return result


@pytest.mark.parametrize('acquisition',[True,False])
@pytest.mark.parametrize('native_failure',[None,'-6'])
@pytest.mark.parametrize('policy',lifecycle.ORDERED_SPLIT_EXIT_POLICIES)
def test_rgbd_role_requires_owned_routes_and_its_own_clean_terminal(tmp_path,monkeypatch,acquisition,native_failure,policy):
    process,env,log,calls=fixture(tmp_path,monkeypatch)
    warmed=policy in lifecycle.ORDERED_TYPED_RGBD_EXIT_POLICIES
    if warmed:
        from panda_manipulation.gazebo_stop_ack import PROTOCOL, RECOVERY_PROTOCOL, SUPERVISOR_SHA_KEY
        from test_gazebo_stop_ack import recovery_data
        expected_recovery = policy==lifecycle.ORDERED_RECOVERY_RGBD_EXIT
        def warmed_stop(environment,path,pid,*,warmed_stop,recovery=False):
            assert (environment,path,pid,warmed_stop)==(env,log,process.pid,True)
            assert recovery is expected_recovery
            calls.append(('server',env,log))
            warmup=dict(sent=True,received=True,handled=True,data=False)
            protocol = RECOVERY_PROTOCOL if recovery else PROTOCOL
            response=dict(protocol=protocol,total_budget_ms=2000,elapsed_us=203000,stop=dict(warmup,data=True))
            if recovery:
                response = recovery_data()
            else:
                response['warmup']=warmup
            report = dict(requested=True,acknowledged=True,clean_exit_observed=True,
                        client_protocol=protocol,stop_client_sha256='a'*64,
                        return_code=0,response=json.dumps(response))
            if recovery:
                report[SUPERVISOR_SHA_KEY]='d'*64
            return report
        monkeypatch.setattr(lifecycle,'stop_gazebo_service',warmed_stop)
    text=dual_bridge_text()
    if not acquisition:text='\n'.join(text.splitlines()[:3])+'\n'
    label='parameter_bridge-9'
    text+=f'[INFO] [{label}]: process started with pid [13]\n'
    for route in lifecycle.RGBD_ROUTES:
        text+=f'[{label}] [INFO] [1] [{lifecycle.RGBD_NODE}]: {route} (Lazy 0)\n'
    text+=(f'[ERROR] [{label}]: process has died [pid 13, exit code {native_failure}]\n' if native_failure
           else f'[INFO] [{label}]: process has finished cleanly [pid 13]\n')
    log.write_text(log.read_text()+text)
    monkeypatch.setattr(lifecycle.time,'monotonic',lambda:9.)
    def stopped(path,pid,environment,stop,*,node=lifecycle.CONTROL_NODE):
        assert stop['acknowledged'] and stop['clean_exit_observed']
        assert (path,pid,environment)==(log,process.pid,env)
        calls.append((node,pid))
        i,name,sent={lifecycle.CONTROL_NODE:(11,'parameter_bridge-7',1.),
                     lifecycle.ACQUISITION_NODE:(12,'parameter_bridge-2',3.),
                     lifecycle.RGBD_NODE:(13,label,5.)}[node]
        return dict(policy=lifecycle.ROLE_POLICIES[node],verified=node!=lifecycle.RGBD_NODE or not native_failure,
            identity=dict(pid=i,start_ticks=23,owner_launch_pid=pid,executable_sha256='b'*64,node=node,launch_label=name),
            terminal=lifecycle.control_terminal(text,i),signalled=True,signal='SIGINT',sent_monotonic_s=sent,
            exit_observed_monotonic_s=sent+1.)
    monkeypatch.setattr(lifecycle,'stop_control_bridge_before_parent',stopped)
    result=lifecycle.finish_launch(process,env,log,bridge_exit_policy=policy,
                                   acquisition_expected=acquisition)
    expected=['server',lifecycle.CONTROL_NODE]+([lifecycle.ACQUISITION_NODE] if acquisition else [])
    assert [name for name,*_ in calls]==expected+[lifecycle.RGBD_NODE,'parent']
    assert result['strict_shutdown_verified'] is (native_failure is None)
    if native_failure:return
    cleanup=result['cleanup']
    assert lifecycle.replay_ordered_exit(policy,cleanup,text,acquisition_expected=acquisition)
    if warmed:
        from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY
        runtime={EXIT_RUNTIME_KEY:dict(policy=policy,bridge_sha256='b'*64,stop_client_sha256='a'*64)}
        if expected_recovery:
            runtime[EXIT_RUNTIME_KEY][SUPERVISOR_SHA_KEY]='d'*64
        config=dict(control_bridge_exit_policy=policy,enable_held_dispatch=acquisition)
        lifecycle.verify_frozen_bridge_exit(runtime,config,cleanup,result['shutdown_health'],text)
        if expected_recovery:
            bad_supervisor=deepcopy(cleanup)
            bad_supervisor['gazebo_stop_service'][SUPERVISOR_SHA_KEY]='e'*64
            with pytest.raises(ValueError,match='SDK Stop supervisor fingerprint'):
                lifecycle.verify_frozen_bridge_exit(runtime,config,bad_supervisor,result['shutdown_health'],text)
        corrupted=deepcopy(cleanup)
        corrupted['gazebo_stop_service']['stop_client_sha256']='c'*64
        with pytest.raises(ValueError,match='SDK Stop client fingerprint'):
            lifecycle.verify_frozen_bridge_exit(runtime,config,corrupted,result['shutdown_health'],text)
        corrupted['gazebo_stop_service']['response']='data: true'
        with pytest.raises(ValueError,match='typed SDK Stop acknowledgement'):
            lifecycle.replay_ordered_exit(policy,corrupted,text,acquisition_expected=acquisition)
        other = lifecycle.ORDERED_WARMED_RGBD_EXIT if expected_recovery else lifecycle.ORDERED_RECOVERY_RGBD_EXIT
        with pytest.raises(ValueError,match='typed SDK Stop acknowledgement'):
            lifecycle.replay_ordered_exit(other,cleanup,text,acquisition_expected=acquisition)
        with pytest.raises(ValueError,match='legacy exit policy'):
            lifecycle.replay_ordered_exit(lifecycle.ORDERED_RGBD_EXIT,cleanup,text,acquisition_expected=acquisition)
    corrupted=deepcopy(cleanup)
    corrupted['ordered_rgbd_bridge']['sent_monotonic_s']=1.1
    with pytest.raises(ValueError,match='chronology'):
        lifecycle.replay_ordered_exit(policy,corrupted,text,acquisition_expected=acquisition)
    for route in lifecycle.RGBD_ROUTES:
        with pytest.raises(ValueError,match='start and route'):
            lifecycle.replay_ordered_exit(policy,cleanup,text.replace(route,'other route'),
                                          acquisition_expected=acquisition)
    with pytest.raises(ValueError,match='unexpected'):
        lifecycle.replay_ordered_exit(lifecycle.ORDERED_ACQUISITION_EXIT,cleanup,text,acquisition_expected=acquisition)


@pytest.mark.parametrize('with_acquisition,failure',[(True,None),(True,'control'),(True,'acquisition'),(False,None)])
def test_dual_bridge_sequence_is_ordered_and_parent_cleanup_is_unconditional(tmp_path,monkeypatch,with_acquisition,failure):
    process,env,log,calls=fixture(tmp_path,monkeypatch)
    text=dual_bridge_text()
    if not with_acquisition:text='\n'.join(text.splitlines()[:3])+'\n'
    log.write_text(log.read_text()+text)
    monkeypatch.setattr(lifecycle.time,'monotonic',lambda:4.)
    def stopped(path,pid,environment,stop,*,node=lifecycle.CONTROL_NODE):
        assert (path,pid,environment)==(log,process.pid,env)
        assert stop['acknowledged']
        acquisition=node==lifecycle.ACQUISITION_NODE
        calls.append(('acquisition' if acquisition else 'control',pid))
        if calls[-1][0]==failure:
            return dict(policy=lifecycle.ORDERED_ACQUISITION_EXIT if acquisition else lifecycle.ORDERED_BRIDGE_POLICY,
                        verified=False)
        i=12 if acquisition else 11
        identity=dict(pid=i,owner_launch_pid=pid,start_ticks=23,executable_sha256='b'*64)
        if acquisition:identity.update(node=node,launch_label='parameter_bridge-2')
        return dict(policy=lifecycle.ORDERED_ACQUISITION_EXIT if acquisition else lifecycle.ORDERED_BRIDGE_POLICY,
                    identity=identity,terminal=lifecycle.control_terminal(text,i),signalled=True,verified=True,
                    signal='SIGINT',sent_monotonic_s=2.5 if acquisition else 1.,exit_observed_monotonic_s=3. if acquisition else 2.)
    monkeypatch.setattr(lifecycle,'stop_control_bridge_before_parent',stopped)
    result=lifecycle.finish_launch(process,env,log,bridge_exit_policy=lifecycle.ORDERED_ACQUISITION_EXIT,
                                   acquisition_expected=with_acquisition)
    expected=['server','control']+(['acquisition'] if with_acquisition and failure!='control' else [])+['parent']
    assert [c[0] for c in calls]==expected
    assert result['strict_shutdown_verified'] is (failure is None)
    if failure:
        return
    policy=lifecycle.ORDERED_ACQUISITION_EXIT
    from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY
    runtime={EXIT_RUNTIME_KEY:dict(policy=policy,bridge_sha256='b'*64)}
    config=dict(control_bridge_exit_policy=policy,enable_held_dispatch=with_acquisition)
    cleanup=result['cleanup'];health=result['shutdown_health']
    lifecycle.verify_frozen_bridge_exit(runtime,config,cleanup,health,text)
    if not with_acquisition:
        with pytest.raises(ValueError,match='unconfigured'):
            lifecycle.verify_frozen_bridge_exit(runtime,config,cleanup,health,dual_bridge_text())
        with pytest.raises(KeyError,match='ordered_acquisition_bridge'):
            lifecycle.verify_frozen_bridge_exit(runtime,dict(config,enable_held_dispatch=True),cleanup,health,text)
        return
    with pytest.raises(ValueError,match='unexpected'):
        lifecycle.replay_ordered_exit(lifecycle.ORDERED_BRIDGE_POLICY,cleanup,text)
    for fault in ('missing','overlap','owner','binary','role','startup','crash'):
        damaged=deepcopy(cleanup)
        bridge=damaged['ordered_acquisition_bridge']
        log_text=text
        if fault=='missing':del damaged['ordered_acquisition_bridge']
        if fault=='overlap':bridge['sent_monotonic_s']=1.9
        if fault=='owner':bridge['identity']['owner_launch_pid']=200
        if fault=='binary':bridge['identity']['executable_sha256']='a'*64
        if fault=='role':bridge['identity']['node']=lifecycle.CONTROL_NODE
        if fault=='startup':log_text=log_text.replace(lifecycle.ACQUISITION_ROUTE,'wrong route')
        if fault=='crash':
            log_text+='[ERROR] [parameter_bridge-2]: process has died [pid 12, exit code -11]\n'
        with pytest.raises((KeyError,ValueError)):
            lifecycle.verify_frozen_bridge_exit(runtime,config,damaged,health,log_text)
