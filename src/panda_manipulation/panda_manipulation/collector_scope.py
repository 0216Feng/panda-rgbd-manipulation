"""Per-attempt supervised collection in a root-owned Linux cgroup v2 leaf."""

from array import array
import ctypes
import hmac
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import socket
import stat
import struct
import sys
import time
from uuid import uuid4


POLICY = 'root_cgroup_v2_collector_scope_v1'
SOCKET_ENV = 'PANDA_COLLECTOR_SCOPE_SOCKET'
TOKEN_ENV = 'PANDA_COLLECTOR_SCOPE_TOKEN'
REQUIRED_ENV = 'PANDA_COLLECTOR_SCOPE_REQUIRED'
CONTROL_ENV = (SOCKET_ENV, TOKEN_ENV, REQUIRED_ENV)
CGROUP = Path('/sys/fs/cgroup')
PREFIX = 'panda-collector-'
MAX_PACKET = 128 * 1024
DRAIN_S = 3.
PR_SET_NO_NEW_PRIVS = 38


def require(ok, why):
    if not ok:
        raise ValueError(why)


def enabled():
    return any(key in os.environ for key in CONTROL_ENV)


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def proc_stat(pid):
    return (Path('/proc')/str(pid)/'stat').read_text().rsplit(')',1)[1].split()


def within_supervisor(pid, supervisor, start):
    for _ in range(64):
        if pid <= 1:
            return False
        fields = proc_stat(pid)
        if pid == supervisor:
            return fields[19] == start and fields[0] not in ('Z','X')
        pid = int(fields[1])
    return False


def caller_runtime(pid):
    status = dict(line.split(':',1) for line in (Path('/proc')/str(pid)/'status').read_text().splitlines() if ':' in line)
    return dict(groups=[int(g) for g in status['Groups'].split()], mask=int(status['Umask'],8),
                affinity=os.sched_getaffinity(pid), nice=os.getpriority(os.PRIO_PROCESS,pid),
                scheduler=os.sched_getscheduler(pid), priority=os.sched_getparam(pid).sched_priority)


def populated(group):
    value = dict(line.split() for line in (group/'cgroup.events').read_text().splitlines())['populated']
    require(value in ('0', '1'), 'unexpected cgroup population state')
    return value == '1'


def members(group):
    return {int(pid) for pid in (group/'cgroup.procs').read_text().split()}


def empty(group):
    return not populated(group) and not members(group)


def wait_empty(group):
    until = time.monotonic() + DRAIN_S
    while time.monotonic() < until:
        if empty(group):
            return True
        time.sleep(.02)
    return empty(group)


def encode(value):
    payload = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
    require(len(payload) <= MAX_PACKET, 'oversize collector scope message')
    return payload


def message(peer):
    payload = peer.recv(MAX_PACKET + 1)
    require(0 < len(payload) <= MAX_PACKET, 'collector scope closed or sent an invalid packet')
    reply = json.loads(payload)
    if 'error' in reply:
        raise ValueError('collector scope: ' + reply['error'])
    return reply


def connect():
    require(os.environ.get(REQUIRED_ENV) == '1' and os.environ.get(SOCKET_ENV) and os.environ.get(TOKEN_ENV),
            'incomplete required collector scope configuration')
    peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        peer.settimeout(5.)
        peer.connect(os.environ[SOCKET_ENV])
        _, uid, _ = struct.unpack('3i', peer.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
        require(uid == 0, 'collector scope peer is not privileged')
        return peer
    except BaseException:
        peer.close()
        raise


def ready():
    with connect() as peer:
        peer.sendall(encode(dict(op='ready', token=os.environ[TOKEN_ENV])))
        reply = message(peer)
    require(reply['policy'] == POLICY and reply['boot_id'] == boot_id() and reply['empty'] is True,
            'collector scope is not ready and empty')
    return reply


def run(command, cwd, output, log_path, session_id, pause, env, *, cancel_grace_s, poll_s):
    env = {key: value for key, value in env.items() if key not in CONTROL_ENV}
    request = dict(op='collect', token=os.environ.get(TOKEN_ENV), session_id=session_id,
                   argv=list(map(str, command)), cwd=str(Path(cwd).resolve()), env=env, cancel_grace_s=cancel_grace_s)
    boot = boot_id()
    with connect() as peer, Path(log_path).open('xb') as log:
        peer.sendmsg([encode(request)], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array('i', [log.fileno()]))])
        start = message(peer)
        require(start['state'] == 'running' and start['policy'] == POLICY and start['boot_id'] == boot,
                'collector was not enrolled in its kernel scope')
        cancelled = False
        while not select.select([peer], [], [], poll_s)[0]:
            signal_request = pause()
            if signal_request and signal_request['mode'] == 'cancel' and not cancelled:
                peer.sendall(encode(dict(op='cancel')))
                cancelled = True
        result = message(peer)
    proof = result['collector_scope']
    require(proof['scope_id'] == start['scope_id'] and proof['boot_id'] == boot and proof['policy'] == POLICY
            and proof['session_id'] == session_id and proof['empty_verified'] is True,
            'collector terminal does not prove the same enrolled scope is empty')
    result['producer_result_present'] = (Path(output)/'result.json').is_file()
    return result


def collect_request(peer, auth):
    packet, ancillary, flags, _ = peer.recvmsg(MAX_PACKET, socket.CMSG_SPACE(array('i').itemsize), socket.MSG_CMSG_CLOEXEC)
    descriptors = array('i')
    for level, kind, data in ancillary:
        if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
            descriptors.frombytes(data)
    try:
        require(packet and not flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC), 'truncated collector request')
        ask = json.loads(packet)
        require(isinstance(ask.get('token'), str) and hmac.compare_digest(ask['token'], auth), 'invalid collector capability')
        if ask['op'] == 'ready':
            require(not descriptors, 'readiness must not send a descriptor')
            return ask, None
        require(ask['op'] == 'collect' and len(descriptors) == 1
                and stat.S_ISREG(os.fstat(descriptors[0]).st_mode), 'expected exactly one collector log descriptor')
        require(isinstance(ask['argv'], list) and ask['argv'] and all(isinstance(x,str) and '\0' not in x for x in ask['argv'])
                and isinstance(ask['cwd'], str) and Path(ask['cwd']).is_absolute()
                and isinstance(ask['env'], dict) and all(isinstance(x,str) and '\0' not in x
                    for pair in ask['env'].items() for x in pair) and not set(CONTROL_ENV) & ask['env'].keys()
                and isinstance(ask['session_id'], str) and re.fullmatch('[a-zA-Z0-9._-]{1,160}', ask['session_id'])
                and type(ask['cancel_grace_s']) in (int, float) and math.isfinite(ask['cancel_grace_s'])
                and 0 < ask['cancel_grace_s'] <= 300, 'malformed collector request')
        return ask, descriptors.pop()
    finally:
        for fd in descriptors:
            os.close(fd)


def child_exec(group, uid, gid, runtime, request, log, armed, commit):
    try:
        os.setsid()
        (group/'cgroup.procs').write_text('0')
        os.sched_setaffinity(0,runtime['affinity'])
        require(os.sched_getaffinity(0) == runtime['affinity'], 'cgroup changed effective CPU affinity')
        if os.getpriority(os.PRIO_PROCESS,0) != runtime['nice']:
            os.setpriority(os.PRIO_PROCESS,0,runtime['nice'])
        require(os.sched_getscheduler(0) == runtime['scheduler']
                and os.sched_getparam(0).sched_priority == runtime['priority'], 'collector scheduling policy differs')
        os.umask(runtime['mask'])
        os.setgroups(runtime['groups'])
        os.setresgid(gid, gid, gid)
        os.setresuid(uid, uid, uid)
        require(os.getresuid() == (uid, uid, uid) and os.getresgid() == (gid, gid, gid), 'privilege drop failed')
        require(ctypes.CDLL(None).prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0) == 0, 'could not lock collector privileges')
        os.chdir(request['cwd'])
        os.write(armed, b'R')
        require(os.read(commit, 1) == b'G', 'collector enrollment not authorized')
        for name in ('SIGPIPE', 'SIGXFZ', 'SIGXFSZ'):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), signal.SIG_DFL)
        with open('/dev/null', 'rb') as incoming:
            os.dup2(incoming.fileno(), 0)
        os.dup2(log, 1)
        os.dup2(log, 2)
        os.execvpe(request['argv'][0], request['argv'], request['env'])
    except BaseException:
        os._exit(126)


def wait_child(pid, fd, seconds):
    require(select.select([fd], [], [], seconds)[0], 'scoped collector did not exit')
    return os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1])


def supervise(peer, control, group, request, log, uid, gid, boot, runtime):
    armed_r, armed_w = os.pipe()
    commit_r, commit_w = os.pipe()
    pid = os.fork()
    if not pid:
        os.close(armed_r)
        os.close(commit_w)
        child_exec(group, uid, gid, runtime, request, log, armed_w, commit_r)
    os.close(armed_w)
    os.close(commit_r)
    try:
        child_fd = os.pidfd_open(pid)
    except BaseException:
        os.close(armed_r)
        os.close(commit_w)
        os.waitpid(pid, 0)
        raise
    code = None
    forced = False
    cancelled = False
    deadline = None
    live_after_exit = False
    try:
        readable = select.select([armed_r, control], [], [], 4.)[0]
        require(control not in readable and armed_r in readable and os.read(armed_r, 1) == b'R'
                and populated(group) and members(group) == {pid}, 'collector enrollment failed before execution')
        scope = dict(policy=POLICY, boot_id=boot, scope_id=group.name, scope_inode=group.stat().st_ino)
        peer.sendall(encode(dict(scope,state='running')))
        os.write(commit_w, b'G')
        os.close(commit_w)
        commit_w = None
        while True:
            if code is None and select.select([child_fd], [], [], 0)[0]:
                code = wait_child(pid, child_fd, 0.)
                live_after_exit = not empty(group)
                deadline = min(deadline or math.inf, time.monotonic() + DRAIN_S)
            if code is not None and empty(group):
                break
            if deadline is not None and time.monotonic() >= deadline:
                forced = True
                (group/'cgroup.kill').write_text('1')
                require(wait_empty(group), 'forced collector cleanup did not drain the scope')
                if code is None:
                    code = wait_child(pid, child_fd, DRAIN_S)
                break
            readable = select.select([control, peer], [], [], .05)[0]
            if control in readable:
                raise EOFError('collector scope supervisor closed')
            if peer in readable:
                require(message(peer) == {'op': 'cancel'}, 'unexpected collector control packet')
                if code is None and not cancelled:
                    try:
                        signal.pidfd_send_signal(child_fd, signal.SIGINT)
                    except ProcessLookupError:
                        continue
                    cancelled = True
                    deadline = time.monotonic() + request['cancel_grace_s']
        require(empty(group), 'collector scope still has live members')
        cleanup = dict(actions=[{'scope_id': group.name, 'signal': 'cgroup.kill'}] if forced else [],
                       forced=forced, remaining=[], visibility_error=None)
        return dict(return_code=code, cancelled=cancelled, cleanup=cleanup,
                    collector_scope=dict(scope, session_id=request['session_id'], empty_verified=True,
                                         populated_after_leader_exit=live_after_exit))
    finally:
        os.close(armed_r)
        if commit_w is not None:
            os.close(commit_w)
        try:
            if not empty(group):
                (group/'cgroup.kill').write_text('1')
                require(wait_empty(group), 'could not drain the abandoned collector scope')
            if code is None:
                wait_child(pid, child_fd, DRAIN_S)
        finally:
            os.close(child_fd)


def serve(endpoint, root, uid, gid, auth, control):
    require(os.geteuid() == 0 and uid > 0 and gid > 0 and (CGROUP/'cgroup.controllers').is_file(),
            'collector scope server needs root, a regular account and cgroup v2')
    require(root.parent == CGROUP and root.resolve() == root and re.fullmatch(PREFIX+r'[0-9a-f]{32}',root.name)
            and not any(p.name.startswith(PREFIX) for p in CGROUP.iterdir()), 'an old collector scope is still present')
    require(endpoint.name == 'broker.sock' and endpoint.parent.stat().st_uid == 0
            and not endpoint.parent.stat().st_mode & (stat.S_IWGRP | stat.S_IWOTH)
            and not endpoint.exists() and not endpoint.is_symlink(), 'unexpected collector control directory')
    root.mkdir()
    boot = boot_id()
    supervisor = os.getppid()
    bound = False
    try:
        supervisor_start = proc_stat(supervisor)[19]
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
            server.bind(str(endpoint))
            bound = True
            os.chown(endpoint, uid, gid)
            endpoint.chmod(0o600)
            server.listen(1)
            print(json.dumps(dict(policy=POLICY, boot_id=boot, empty=True)), flush=True)
            while True:
                readable = select.select([control, server], [], [])[0]
                if control in readable:
                    return
                peer, _ = server.accept()
                with peer:
                    peer.settimeout(4.)
                    log = None
                    try:
                        client_pid, actual, effective_gid = struct.unpack('3i',peer.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
                        require(actual == uid and effective_gid == gid and within_supervisor(client_pid, supervisor, supervisor_start),
                                'collector client does not belong to this release supervisor')
                        ask, log = collect_request(peer, auth)
                        require(empty(root), 'collector boundary is not empty before dispatch')
                        if log is None:
                            peer.sendall(encode(dict(policy=POLICY, boot_id=boot, empty=True)))
                            continue
                        group = root/uuid4().hex
                        group.mkdir()
                        try:
                            result = supervise(peer, control, group, ask, log, uid, gid, boot, caller_runtime(client_pid))
                        finally:
                            group.rmdir()
                        print(json.dumps(result, sort_keys=True), file=sys.stderr, flush=True)
                        peer.sendall(encode(result))
                    except EOFError:
                        return
                    except (OSError, ValueError, KeyError, TypeError) as error:
                        print(f'collector scope refused: {error}', file=sys.stderr, flush=True)
                        try:
                            peer.sendall(encode(dict(error=str(error)[:512])))
                        except OSError:
                            pass
                    finally:
                        if log is not None:
                            os.close(log)
    finally:
        if bound:
            endpoint.unlink(missing_ok=True)
        require(empty(root), 'collector supervisor left a populated scope')
        root.rmdir()


if __name__ == '__main__':
    endpoint, root, uid, gid = sys.argv[1:]
    auth = sys.stdin.readline().strip()
    require(re.fullmatch('[0-9a-f]{64}',auth), 'missing collector scope capability')
    serve(Path(endpoint), Path(root), int(uid), int(gid), auth, sys.stdin.fileno())
