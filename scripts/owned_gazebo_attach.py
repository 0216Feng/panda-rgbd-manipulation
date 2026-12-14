"""Freeze/inspect only a verified still-live owned server after failed Stop."""
import hashlib,json,os,re,select,signal,subprocess,time
from pathlib import Path
SDK=Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver')
CONTROL_BRIDGE=Path('/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge')
BRIDGE_MARKER='PANDA_CONTROL_BRIDGE_ATTACHABLE '
GDB_ARMED='PANDA_CONTROL_BRIDGE_GDB_ARMED'
GDB_EXIT='PANDA_CONTROL_BRIDGE_GDB_EXIT '
GDB_CRASH='PANDA_CONTROL_BRIDGE_GDB_SIGSEGV'


def bridge_identity(log, launch_pid, environment, *, proc_root=Path('/proc'), owner=None, exe=CONTROL_BRIDGE):
    markers=[json.loads(line.split(BRIDGE_MARKER,1)[1]) for line in log.splitlines() if BRIDGE_MARKER in line]
    if len(markers)!=1:raise ValueError('unique owned control bridge marker missing')
    record=markers[0];pid=record['pid']
    if type(pid) is not int or pid<=1:raise ValueError('control bridge PID is invalid')
    p=proc_root/str(pid)
    stat=(p/'stat').read_text().rsplit(')',1)[1].split()
    command=(p/'cmdline').read_bytes().split(b'\0')
    if (record['owner_pid']!=(os.getpid() if owner is None else owner)
            or stat[0] in ('Z','X','T','t') or record['pgid']!=launch_pid
            or int(stat[1])!=launch_pid or int(stat[2])!=launch_pid or int(stat[3])!=launch_pid
            or int(stat[19])!=record['start_ticks']
            or (p/'exe').resolve(strict=True)!=exe.resolve(strict=True)
            or record['executable']!=str(exe.resolve()) or record['sha256']!=hashlib.sha256(exe.read_bytes()).hexdigest()
            or b'__node:=gazebo_bridge' not in command
            or os.fsencode('GZ_PARTITION='+environment['GZ_PARTITION']) not in (p/'environ').read_bytes().split(b'\0')):
        raise ValueError('live control bridge ownership, executable or partition differs')
    return record


def start_control_bridge_witness(log_path, launch_pid, environment):
    """Attach just before normal Stop; do not change who signals the bridge."""
    sidecar=log_path.with_name('control_bridge_gdb.log')
    result=dict(policy='owned_control_bridge_teardown_gdb_v1',armed=False,debugger_interference=True)
    debugger=None
    try:
        record=bridge_identity(log_path.read_text(),launch_pid,environment)
        with os.fdopen(os.pidfd_open(record['pid']),'rb') as handle:
            if select.select([handle],[],[],0)[0] or bridge_identity(log_path.read_text(),launch_pid,environment)!=record:
                raise ValueError('control bridge exited or changed before attach')
            result['identity']=record
            watch=('python fault_seen=False\n'
                   'def fault(event):\n'
                   ' global fault_seen\n'
                   ' if isinstance(event,gdb.SignalEvent) and event.stop_signal=="SIGSEGV":\n'
                   '  fault_seen=True\n'
                   f'  print("{GDB_CRASH}",flush=True)\n'
                   '  gdb.execute("thread apply all bt 24")\n'
                   'gdb.events.stop.connect(fault)\n'
                   f'gdb.events.exited.connect(lambda e: print("{GDB_EXIT}"+str(getattr(e,"exit_code",None)),flush=True))')
            follow=('python t=gdb.selected_thread(); '
                    'gdb.execute("continue") if fault_seen and t is not None and t.is_stopped() else None')
            arm=(f'python print("{GDB_ARMED}",flush=True) if gdb.selected_inferior().pid == {record["pid"]}'
                 ' and gdb.selected_thread() is not None else None')
            with sidecar.open('x') as log:
                debugger=subprocess.Popen(['gdb','-nx','--batch','-ex','set debuginfod enabled off',
                    '-ex','set pagination off','-ex','set confirm off','-ex','handle SIGINT nostop noprint pass',
                    '-ex','handle SIGTERM nostop noprint pass','-ex','handle SIGSEGV stop print pass',
                    '-ex',watch,'-ex',f'attach {record["pid"]}','-ex',arm,
                    '-ex','continue','-ex',follow],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            until=time.monotonic()+6.
            while debugger.poll() is None and time.monotonic()<until:
                if GDB_ARMED in sidecar.read_text(errors='replace').splitlines():
                    result['armed']=True
                    break
                time.sleep(.02)
            if not result['armed']:
                result['error']='bridge debugger did not confirm attach before original teardown'
                if debugger.poll() is None:debugger.terminate()
    except (OSError,ValueError,KeyError,IndexError) as exc:
        result['error']=str(exc)
    return debugger,sidecar,result


def finish_control_bridge_witness(observer, launch_text):
    debugger,path,result=observer
    if debugger is not None:
        try:
            result['gdb_exit_code']=debugger.wait(timeout=5.)
        except subprocess.TimeoutExpired:
            debugger.kill()
            result['gdb_exit_code']=debugger.wait(timeout=3.)
            result['gdb_exit_unproven']=True
    text=path.read_text(errors='replace') if path.exists() else ''
    pid=(result.get('identity') or {}).get('pid')
    terminals=[line for line in launch_text.splitlines() if pid is not None
               and re.search(rf'\[pid {pid}(?:\]|,)',line)
               and ('process has died' in line or 'has finished cleanly' in line)]
    result.update(launch_bridge_terminal=terminals,
        bridge_gdb_exit=[line.split(GDB_EXIT,1)[1] for line in text.splitlines() if line.startswith(GDB_EXIT)],
        signal_seen=GDB_CRASH in text, stack_present=GDB_CRASH in text and '#0 ' in text)
    if path.exists():result['gdb_log_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
    return result

def attach_after_failed_stop(log_path,owned_pgid,environment,*,proc_root=Path('/proc')):
    report=dict(requested=False,stack_complete=False,debugger_interference=True,root_cause_verified=False,
        stage='after_unconfirmed_cooperative_exit',clean_exit_claimed=False)
    descriptor=None;owned_verified=False
    try:
        markers=[json.loads(line.split('PANDA_GAZEBO_ATTACHABLE ',1)[1]) for line in log_path.read_text().splitlines() if 'PANDA_GAZEBO_ATTACHABLE ' in line]
        if len(markers)!=1:raise ValueError('unique owned attach marker missing')
        expected=markers[0];pid=expected['pid'];base=proc_root/str(pid)
        if expected['owner_pid']!=os.getpid() or expected['pgid']!=owned_pgid:raise ValueError('attach owner/group mismatch')
        descriptor=os.pidfd_open(pid,0)
        def identity():
            fields=(base/'stat').read_text().rsplit(')',1)[1].split()
            return dict(pid=pid,state=fields[0],ppid=int(fields[1]),pgid=int(fields[2]),start_ticks=int(fields[19]),
                executable=str((base/'exe').resolve(strict=True)))
        before=identity()
        partition=(base/'environ').read_bytes().split(b'\0')
        checks=dict(group=before['pgid']==owned_pgid,parent=before['ppid']==owned_pgid,
            birth=before['start_ticks']==expected['start_ticks'],executable=Path(before['executable'])==SDK.resolve(),
            sdk_hash=expected['sha256']==hashlib.sha256(SDK.read_bytes()).hexdigest(),
            partition=os.fsencode('GZ_PARTITION='+environment['GZ_PARTITION']) in partition,
            live=before['state'] not in ('Z','X'))
        report['identity_checks']=checks
        if not all(checks.values()):
            raise ValueError('server ownership/executable/partition identity changed')
        report['identity']=before
        owned_verified=True
        signal.pidfd_send_signal(descriptor,signal.SIGSTOP);report['requested']=True
        deadline=time.monotonic()+.5
        while time.monotonic()<deadline and identity()['state'] not in ('T','t'):time.sleep(.01)
        frozen=identity()
        if frozen['state'] not in ('T','t') or any(frozen[k]!=before[k] for k in ('pid','ppid','pgid','start_ticks','executable')):
            raise ValueError('owned server could not be frozen for stable attach')
        result=subprocess.run(['gdb','--batch','-p',str(pid),'-ex','set pagination off','-ex','set confirm off',
            '-ex','set debuginfod enabled off','-ex','thread apply all bt 32','-ex','info sharedlibrary','-ex','detach'],
            capture_output=True,text=True,timeout=5)
        with log_path.open('a') as log:
            log.write('\nPANDA_GAZEBO_ATTACH_STACK_BEGIN\n'+result.stdout+'\n'+result.stderr+'\nPANDA_GAZEBO_ATTACH_STACK_END\n')
        report.update(return_code=result.returncode,stack_complete=result.returncode==0 and 'Thread ' in result.stdout,
            stderr=result.stderr,observation_only=True)
        after=identity();report['identity_stable']=all(after[k]==before[k] for k in ('pid','ppid','pgid','start_ticks','executable'))
    except subprocess.TimeoutExpired as error:
        def decoded(value):return value.decode(errors='replace') if isinstance(value,bytes) else value or ''
        with log_path.open('a') as log:
            log.write('\nPANDA_GAZEBO_ATTACH_PARTIAL_STACK_BEGIN\n'+decoded(error.stdout)+'\n'+decoded(error.stderr)+
                      '\nPANDA_GAZEBO_ATTACH_PARTIAL_STACK_END\n')
        report.update(error=str(error),timed_out=True,partial_output_retained=True,stack_complete=False)
    except (OSError,ValueError,KeyError,IndexError,subprocess.SubprocessError) as error:report['error']=str(error)
    finally:
        if descriptor is not None:
            # Never let a failed diagnostic leave its verified stopped target behind.
            if owned_verified and not select.select([descriptor],[],[],0)[0]:
                signal.pidfd_send_signal(descriptor,signal.SIGKILL);report['owned_server_killed_after_diagnostic']=True
            if owned_verified:report['owned_server_exit_verified']=bool(select.select([descriptor],[],[],2.)[0])
            os.close(descriptor)
    return report
