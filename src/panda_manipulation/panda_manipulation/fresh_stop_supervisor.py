"""Select one warmed process within the original SDK Stop deadline."""

from dataclasses import dataclass, field
import json
import os
from selectors import DefaultSelector, EVENT_READ
import subprocess
import time


BUDGET_NS = 2_000_000_000
HEDGE_NS = 850_000_000
PROTOCOL = 'panda_sdk_stop_fresh_worker_permit_v3'
FIELDS = {'phase','sent','received','handled','data','start_ns','return_ns'}
MAX_LINE = 1024


def valid(reply, stop, deadline):
    return reply is not None and reply['sent'] and reply['received'] and reply['handled'] and reply['data'] is stop \
        and reply['return_ns']<=deadline


@dataclass
class Permit:
    selected: int | None = None

    def take(self,index):
        if self.selected is not None:
            raise ValueError('the single Stop permit was already consumed')
        self.selected = index


@dataclass
class Worker:
    process: subprocess.Popen
    started_ns: int
    buffer: bytes = b''
    warmup: dict | None = None
    stop: dict | None = None
    closed_output: bool = False
    cancelled_without_permit: bool = False
    issues: list = field(default_factory=list)

    def accept_line(self, line, may_stop):
        row = json.loads(line)
        if (not isinstance(row,dict) or set(row)!=FIELDS or row['phase'] not in ('warmup','stop')
                or any(type(row[key]) is not bool for key in ('sent','received','handled','data'))
                or any(type(row[key]) is not int for key in ('start_ns','return_ns'))
                or not self.started_ns<=row['start_ns']<=row['return_ns']<=time.monotonic_ns()
                or (not row['received'] and (row['handled'] or row['data']))
                or (not row['sent'] and row['received'])):
            raise ValueError('malformed worker receipt')
        if row['phase']=='warmup' and self.warmup is None:
            self.warmup = row
        elif row['phase']=='stop' and may_stop and self.warmup is not None and self.stop is None:
            self.stop = row
        else:
            raise ValueError('unexpected or repeated receipt')

    def read(self, selector, may_stop):
        if self.closed_output:
            return
        read = os.read(self.process.stdout.fileno(),MAX_LINE)
        if not read:
            self.closed_output = True
            selector.unregister(self.process.stdout)
            if self.buffer:
                self.issues.append('incomplete worker receipt')
            if self.warmup is None and not self.cancelled_without_permit:
                self.issues.append('worker exited without warmup evidence')
            return
        self.buffer += read
        for line in self.finished_lines():
            try:
                self.accept_line(line,may_stop)
            except (ValueError,TypeError,KeyError) as error:
                self.issues.append(str(error))

    def finished_lines(self):
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n',1)
            if len(line)>MAX_LINE:
                self.issues.append('worker receipt too large')
            else:
                yield line
        if len(self.buffer)>MAX_LINE:
            self.buffer = b''
            self.issues.append('worker receipt too large')

    def close_input(self):
        if not self.process.stdin.closed:
            self.process.stdin.close()

    def stop_unselected(self):
        self.close_input()
        if self.process.poll() is None:
            self.cancelled_without_permit = True
            try:
                self.process.terminate()
            except ProcessLookupError:
                pass


def choose_ready(workers, deadline):
    choices = [(worker.warmup['return_ns'],i) for i,worker in enumerate(workers) if valid(worker.warmup,False,deadline)]
    return min(choices)[1] if choices else None


def reject_warmups(workers):
    return any(worker.issues or (worker.warmup is not None and (not worker.warmup['sent'] or (
        worker.warmup['received'] and (not worker.warmup['handled'] or worker.warmup['data'])))) for worker in workers)


def supervise(executable, environment):
    if not environment.get('GZ_PARTITION'):
        raise ValueError('warmed Stop requires an owned transport partition')
    start = time.monotonic_ns()
    deadline = start+BUDGET_NS
    hedge = start+HEDGE_NS
    permit = Permit()
    granted_ns = None
    reason = 'deadline'
    workers = []
    forced_cleanup = False
    with DefaultSelector() as selector:
        def launch():
            began = time.monotonic_ns()
            if began>=deadline:
                return
            proc = subprocess.Popen((str(executable),str(deadline)),env=environment,stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE,bufsize=0)
            worker = Worker(proc,began)
            workers.append(worker)
            selector.register(proc.stdout,EVENT_READ,len(workers)-1)

        def poll(until):
            for key,_ in selector.select(max(0,(until-time.monotonic_ns())/1e9)):
                workers[key.data].read(selector,key.data==permit.selected)

        try:
            launch()
            while time.monotonic_ns()<deadline:
                poll(min(hedge,deadline) if len(workers)==1 else deadline)
                if reject_warmups(workers):
                    reason = 'invalid_warmup'
                    break
                ready = choose_ready(workers,deadline)
                if ready is not None:
                    now = time.monotonic_ns()
                    if now>=deadline:
                        break
                    permit.take(ready)
                    granted_ns = now
                    if workers[ready].process.stdin.write(b'G')!=1:
                        raise ValueError('Stop permit write did not complete')
                    workers[ready].close_input()
                    for i,worker in enumerate(workers):
                        if i!=ready:
                            worker.stop_unselected()
                    while time.monotonic_ns()<deadline and workers[ready].stop is None and not workers[ready].closed_output:
                        poll(deadline)
                    reason = 'stop_receipt' if workers[ready].stop is not None else 'stop_unconfirmed'
                    break
                if len(workers)==1 and time.monotonic_ns()>=hedge:
                    launch()
                if workers and all(worker.closed_output for worker in workers) and len(workers)==2:
                    reason = 'no_valid_warmup'
                    break
        except (OSError,ValueError,subprocess.SubprocessError) as error:
            reason = 'supervisor refusal: '+str(error)
        finally:
            decision = time.monotonic_ns()
            close_until = decision+400_000_000
            reap_until = start+4_500_000_000
            for i,worker in enumerate(workers):
                if i==permit.selected:
                    worker.close_input()
                else:
                    worker.stop_unselected()
                try:
                    worker.process.wait(timeout=max(0,(close_until-time.monotonic_ns())/1e9))
                except subprocess.TimeoutExpired:
                    forced_cleanup = True
                    worker.process.kill()
                    try:
                        worker.process.wait(timeout=max(0,(reap_until-time.monotonic_ns())/1e9))
                    except subprocess.TimeoutExpired:
                        worker.issues.append('worker did not reap within the cleanup bound')
                if worker.process.poll() is not None:
                    for _ in range(3):
                        if worker.closed_output:
                            break
                        worker.read(selector,i==permit.selected)
                if not worker.closed_output:
                    worker.issues.append('unexpected excess worker output')
                worker.process.stdout.close()
    chosen = workers[permit.selected] if permit.selected is not None else None
    accepted = (chosen is not None and not forced_cleanup and decision<=deadline and reason=='stop_receipt'
                and not reject_warmups(workers) and valid(chosen.warmup,False,deadline)
                and valid(chosen.stop,True,deadline) and chosen.process.returncode==0
                and chosen.warmup['return_ns']<=granted_ns<=chosen.stop['start_ns'])
    return dict(protocol=PROTOCOL,budget_ns=BUDGET_NS,start_ns=start,deadline_ns=deadline,decision_ns=decision,
                hedge_ns=HEDGE_NS,selected=permit.selected,permit_sent_ns=granted_ns,accepted=accepted,
                reason=reason,forced_cleanup=forced_cleanup,workers=[dict(started_ns=w.started_ns,warmup=w.warmup,stop=w.stop,
                    cancelled_without_permit=w.cancelled_without_permit,return_code=w.process.returncode,issues=w.issues)
                    for w in workers])
