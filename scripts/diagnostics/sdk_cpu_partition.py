"""Diagnostic affinity for an independently identified SDK; no host-wide policy changes."""
from pathlib import Path
import os
import re
import time

from panda_manipulation.resumable_experiment import digest
from panda_manipulation.experiment_process import TAG,identity_at


RASTER={f'llvmpipe-{i}' for i in range(8)}


def cpu_list(value):
    result=set()
    for chunk in value.strip().split(','):
        if not re.fullmatch(r'\d+(?:-\d+)?',chunk):raise ValueError('invalid CPU topology list')
        lo,_,hi=chunk.partition('-');start=int(lo);end=int(hi or lo)
        if not 0<=start<=end<=4095:raise ValueError('invalid CPU topology range')
        result.update(range(start,end+1))
    return result


def partition(allowed, siblings):
    allowed=set(allowed);groups=set()
    for cpu in allowed:
        group=frozenset(siblings(cpu))
        if cpu not in group or not group<=allowed:raise ValueError('allowed CPUs must contain complete sibling groups')
        groups.add(group)
    order=sorted(groups,key=min)
    if len(order)<12 or sum(map(len,order))!=len(allowed) or set().union(*order)!=allowed:
        raise ValueError('eight render cores and at least four separate execution cores required')
    selected={i*len(order)//8 for i in range(8)}
    return dict(allowed=sorted(allowed),siblings=[sorted(g) for g in order],
                render=sorted(set().union(*(g for i,g in enumerate(order) if i in selected))),
                execution=sorted(set().union(*(g for i,g in enumerate(order) if i not in selected))))


def installed_partition():
    return partition(os.sched_getaffinity(0),lambda c:cpu_list(Path(
        f'/sys/devices/system/cpu/cpu{c}/topology/thread_siblings_list').read_text()))


def bound_owner(ident,tag,executable):
    proc=Path(f'/proc/{ident["pid"]}')
    try:
        return (identity_at(proc)==ident and (proc/'exe').resolve(strict=True)==executable and
                (TAG+'='+tag).encode() in (proc/'environ').read_bytes().split(b'\0'))
    except (FileNotFoundError,ProcessLookupError):return False


def identity(path):
    text=path.read_text();first=text.index('(');last=text.rindex(')')
    return dict(tid=int(text[:first].strip()),comm=text[first+1:last],start_ticks=int(text[last+1:].split()[19]))


def task_snapshot(pid):
    rows=[]
    for stat in Path(f'/proc/{pid}/task').glob('*/stat'):
        try:
            a=identity(stat);mask=sorted(os.sched_getaffinity(a['tid']))
            if identity(stat)!=a:raise ValueError('SDK thread identity changed while reading affinity')
        except (FileNotFoundError,ProcessLookupError):continue
        rows.append(dict(a,affinity=mask))
    if not rows:raise ValueError('no identified SDK threads available')
    return sorted(rows,key=lambda r:r['tid'])


def expected(rows,layout,split):
    names=[row['comm'] for row in rows if row['comm'].startswith('llvmpipe-')]
    if len(names)!=8 or set(names)!=RASTER:raise ValueError('exactly eight identified renderer threads required')
    return [dict(row,affinity=layout['render' if row['comm'] in RASTER else 'execution'] if split else layout['allowed'])
            for row in rows]


class TerminalLog:
    """Stop sampling only after the owned log binds a task and physical terminal."""
    def __init__(self,path):
        from run_gazebo_physics_benchmark import parse_pipeline_status,parse_validation
        self.path=path;self.offset=0;self.task=None;self.receipt=None
        self.parse_task=parse_pipeline_status;self.parse_physical=parse_validation

    def observe(self):
        if self.receipt is not None:return self.receipt
        try:stream=self.path.open('rb')
        except FileNotFoundError:return None
        with stream:
            stream.seek(self.offset)
            while line:=stream.readline():
                if not line.endswith(b'\n'):break
                self.offset=stream.tell()
                line=line.decode('utf-8',errors='replace')
                task=self.parse_task(line)
                if task and task['final_state'] in ('SUCCESS','FAILED'):
                    self.task=task
                physical=self.parse_physical(line)
                if (self.task is not None and physical and physical.get('final_state') in ('SUCCESS','FAILED')
                        and physical.get('pipeline_state')==self.task['final_state']):
                    self.receipt=dict(task_sha256=digest(self.task),task_state=self.task['final_state'],
                        physical_state=physical['final_state'],observed_monotonic_ns=time.monotonic_ns(),
                        log_end_offset=self.offset)
                    break
        return self.receipt


class Monitor:
    def __init__(self,layout,*,split,owner):
        self.layout=layout;self.split=split;self.owner=owner
        self.sdk=None;self.first=None;self.last=None;self.observations=[];self.snapshots={}

    def observe(self,ident):
        pid=ident['pid']
        if self.sdk is not None and ident!=self.sdk:raise ValueError('SDK identity changed during affinity observation')
        if not self.owner(ident):raise ValueError('affinity observation requires the current owned SDK')
        rows=task_snapshot(pid)
        if self.sdk is None:
            if rows!=expected(rows,self.layout,False):raise ValueError('inherited SDK affinity differs from the registered baseline')
            self.sdk=ident
            if self.split:
                for row in expected(rows,self.layout,True):
                    stat=Path(f'/proc/{pid}/task/{row["tid"]}/stat');before={k:v for k,v in row.items() if k!='affinity'}
                    if not self.owner(ident) or identity(stat)!=before:
                        raise ValueError('SDK or thread changed before its affinity setting')
                    os.sched_setaffinity(row['tid'],row['affinity'])
                    if identity(stat)!=before:raise ValueError('thread identity changed during affinity setting')
                rows=task_snapshot(pid)
            self.first=rows
        if rows!=expected(rows,self.layout,self.split):raise ValueError('observed SDK affinity does not match its case')
        self.last=rows
        sha=digest(rows);self.snapshots.setdefault(sha,rows)
        self.observations.append(dict(monotonic_ns=time.monotonic_ns(),threads=len(rows),sha256=sha))

    def finish(self,task,terminal):
        sent=[e['sent_monotonic_s'] for e in task.get('arm_action_deadline_events',[]) if e.get('transport_attempted')]
        if (not sent or len(self.observations)<2 or self.observations[0]['monotonic_ns']/1e9>min(sent)
                or self.observations[-1]['monotonic_ns']/1e9<max(sent)):
            raise ValueError('affinity readbacks did not bracket the issued arm commands')
        if (terminal is None or terminal['task_sha256']!=digest(task)
                or terminal['observed_monotonic_ns']/1e9<max(sent)):
            raise ValueError('affinity readbacks must end at the matching task and physical terminal')
        return dict(sdk=self.sdk,layout=self.layout,split=self.split,first=self.first,last=self.last,
                    observations=self.observations,snapshots=self.snapshots,terminal=terminal,
                    scope='SDK thread masks only, not exclusive host CPU reservation')
