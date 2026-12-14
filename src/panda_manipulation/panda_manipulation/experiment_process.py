"""Linux collector supervision; SIGINT of the supervisor never kills its child."""
import os
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path
import signal
import subprocess
import time

from . import collector_scope

TAG = 'PANDA_EXPERIMENT_SESSION_ID'
OPAQUE = ContextVar('preexisting_unrelated_opaque_processes',default=())
EXITED_STATES = {'Z', 'X'}


def process_stat(entry):
    fields=(entry/'stat').read_text().rsplit(')',1)[1].split()
    return dict(pid=int(entry.name),start_ticks=int(fields[19]),pgid=int(fields[2])),fields[0]


def identity_at(entry):
    return process_stat(entry)[0]


def visibility_proof(previous=None,proc_root=Path('/proc')):
    """Only processes opaque before first dispatch may be excluded, by birth identity."""
    boot=(proc_root/'sys/kernel/random/boot_id').read_text().strip()
    if collector_scope.enabled() and proc_root==Path('/proc'):
        active=collector_scope.ready()
        if previous is not None and previous.get('collector_policy')!=active['policy']:
            raise ValueError('cannot replace the frozen collector ownership policy')
        return dict(boot_id=boot,preexisting_opaque=[],collector_policy=active['policy'])
    if previous is not None and previous.get('collector_policy')==collector_scope.POLICY:
        raise ValueError('cannot resume the frozen kernel-scoped collector without its scope')
    opaque=[]
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():continue
        try:
            uid=next(line for line in (entry/'status').read_text().splitlines() if line.startswith('Uid:'))
            if int(uid.split()[1])!=os.getuid():continue
            identity,state=process_stat(entry)
            if state in EXITED_STATES:continue
            try:(entry/'environ').read_bytes()
            except PermissionError:
                current,state=process_stat(entry)
                if current['start_ticks']!=identity['start_ticks']:
                    raise ValueError('same-user process birth changed during visibility check')
                if state not in EXITED_STATES:opaque.append(current)
        except (FileNotFoundError,ProcessLookupError):continue
    opaque.sort(key=lambda p:p['pid'])
    if previous is not None and previous['boot_id']==boot:
        if any(p not in previous['preexisting_opaque'] for p in opaque):
            raise ValueError('new same-user opaque process since dispatch; ownership cannot be proven')
        return previous
    # A different kernel boot cannot contain orphaned processes from the prior boot.
    return dict(boot_id=boot,preexisting_opaque=opaque)


@contextmanager
def ownership_scope(proof):
    token=OPAQUE.set(tuple(proof['preexisting_opaque']))
    try:yield
    finally:OPAQUE.reset(token)


def owned_processes(session_id, proc_root=Path('/proc'), *, strict=True):
    """Inherited random session tag identifies reparented descendants too."""
    if collector_scope.enabled() and proc_root==Path('/proc'):
        collector_scope.ready()  # Only used outside a collection, with verified empty scope.
        return []
    result = []
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            status = (entry/'status').read_text()
            uid_line = next(line for line in status.splitlines() if line.startswith('Uid:'))
            if int(uid_line.split()[1]) != os.getuid():
                continue
            identity,state=process_stat(entry)
            # procfs can deny environ for a process that no longer has an address space.
            if state in EXITED_STATES:
                continue
            try:environment = (entry/'environ').read_bytes().split(b'\0')
            except PermissionError:
                current,state=process_stat(entry)
                if current['start_ticks']==identity['start_ticks'] and (state in EXITED_STATES or current in OPAQUE.get()):
                    continue
                raise
            if (TAG+'='+session_id).encode() not in environment:
                continue
            current,state=process_stat(entry)
            if current['start_ticks']!=identity['start_ticks']:
                if strict:raise ValueError('same-user process birth changed during ownership check')
                continue
            if state in EXITED_STATES:
                continue
            result.append(current)
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError as error:
            if strict:raise ValueError('same-user process identity is unreadable; cleanup not proven') from error
    return sorted(result,key=lambda p:p['pid'])


def signal_owned(identity, session_id, sig):
    live = {p['pid']:p for p in owned_processes(session_id,strict=False)}
    if live.get(identity['pid']) != identity:
        return False
    try:
        descriptor = os.pidfd_open(identity['pid'])
    except ProcessLookupError:
        return False
    try:
        # Opening a pidfd alone does not verify that the numeric PID was not reused.
        if {p['pid']:p for p in owned_processes(session_id,strict=False)}.get(identity['pid']) != identity:
            return False
        signal.pidfd_send_signal(descriptor,sig)
        return True
    except ProcessLookupError:
        return False
    finally:
        os.close(descriptor)


def cleanup_owned(session_id, grace_s=3.):
    actions = []
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGKILL):
        identities = owned_processes(session_id,strict=False)
        if not identities:
            break
        for identity in identities:
            if signal_owned(identity,session_id,sig):
                actions.append(dict(identity=identity,signal=sig.name))
        deadline = time.monotonic()+grace_s
        while owned_processes(session_id,strict=False) and time.monotonic()<deadline:
            time.sleep(.05)
    try:
        remaining=owned_processes(session_id);visibility_error=None
    except ValueError as error:
        remaining=owned_processes(session_id,strict=False);visibility_error=str(error)
    return dict(actions=actions,remaining=remaining,forced=bool(actions),visibility_error=visibility_error)


class PauseSignals:
    def __enter__(self):
        self.mode = None; self.reason = None; self.previous = {}
        def request(signum,frame):
            self.mode='boundary'
            self.reason='supervisor received '+signal.Signals(signum).name
        for sig in (signal.SIGINT,signal.SIGTERM):
            self.previous[sig]=signal.signal(sig,request)
        return self

    def __exit__(self,*args):
        for sig,handler in self.previous.items():
            signal.signal(sig,handler)


def run_collector(command, cwd, output, log_path, session_id, pause, *, cancel_grace_s=45., poll_s=.2):
    if os.name!='posix' or not hasattr(os,'pidfd_open'):
        raise ValueError('collector supervision requires Linux pidfds; run inside WSL/Ubuntu')
    env=dict(os.environ);env[TAG]=session_id
    if collector_scope.enabled():
        return collector_scope.run(command,cwd,output,log_path,session_id,pause,env,
                                   cancel_grace_s=cancel_grace_s,poll_s=poll_s)
    cancelled=False;cancel_at=None;cleanup=None
    with Path(log_path).open('xb') as log:
        process=subprocess.Popen(command,cwd=cwd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            while process.poll() is None:
                request=pause()
                if request and request['mode']=='cancel' and not cancelled:
                    identities={p['pid']:p for p in owned_processes(session_id,strict=False)}
                    identity=identities.get(process.pid)
                    if identity is None:
                        if process.poll() is not None:break
                        raise ValueError('collector ownership not established for cancellation')
                    signal_owned(identity,session_id,signal.SIGINT)
                    cancelled=True;cancel_at=time.monotonic()
                if cancelled and time.monotonic()-cancel_at>=cancel_grace_s:
                    cleanup=cleanup_owned(session_id)
                    break
                time.sleep(poll_s)
            code=process.wait(timeout=5)
        except BaseException:
            cleanup=cleanup_owned(session_id)
            process.wait(timeout=5)
            raise
    try:
        lingering=owned_processes(session_id)
    except ValueError:
        cleanup_owned(session_id)
        raise
    if lingering:
        cleanup=cleanup_owned(session_id)
    cleanup=cleanup or dict(actions=[],remaining=[],forced=False,visibility_error=None)
    if cleanup['remaining'] or cleanup.get('visibility_error'):
        raise ValueError('owned descendants remain after bounded cleanup')
    return dict(return_code=code,cancelled=cancelled,cleanup=cleanup,
        producer_result_present=(Path(output)/'result.json').exists())
