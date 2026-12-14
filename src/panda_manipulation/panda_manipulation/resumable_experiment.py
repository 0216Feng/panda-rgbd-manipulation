"""Append-only, task-boundary experiment sessions; v1 evidence stays immutable."""
from contextlib import contextmanager
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import time
import uuid

from . import random_regression as legacy, execution_profiles as profiles
from .regression_scene import source_acquisition_plan

POLICY = 'resumable_random_session_v2'
SPEC = dict(policy=POLICY, maximum_interrupted_attempts_per_slot=1,
    default_pause='finish_current_attempt', interrupted_retry_requires_explicit_resume=True,
    recorded_failures_never_retried=True, all_attempts_retained=True,
    old_v1_gate_awarded=False, numerical_acceptance_limits_changed=False)


def digest(value):
    return sha256(legacy.canonical(value).encode()).hexdigest()


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def atomic(path, value, *, replace=False):
    """Publish complete bytes; immutable records use link, never replacement."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    pending = path.with_name('.pending-' + uuid.uuid4().hex)
    try:
        with pending.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(json.dumps(value, indent=2, ensure_ascii=True, allow_nan=False) + '\n')
            stream.flush()
            os.fsync(stream.fileno())
        if replace:
            os.replace(pending, path)
        else:
            os.link(pending, path)
        if os.name == 'posix':
            descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
    finally:
        pending.unlink(missing_ok=True)


def inventory(directory):
    root = Path(directory)
    if not root.is_dir() or root.is_symlink():
        raise ValueError('attempt directory missing or linked')
    result = {}
    for path in sorted(root.rglob('*')):
        if path.is_symlink():
            raise ValueError('attempt evidence contains a symlink')
        if path.is_file():
            result[path.relative_to(root).as_posix()] = sha256(path.read_bytes()).hexdigest()
    return result


def plan(commit, mode, run_id, runtime, *, execution_profile=profiles.FULL_RESET, qualification=None, directory=None):
    if (not isinstance(runtime,dict) or runtime.get('source_commit')!=commit
            or type(runtime.get('dirty')) is not str or runtime['dirty']!=''):
        raise ValueError('plan requires a clean matching execution source/runtime')
    if mode=='qualification' and qualification is not None:
        raise ValueError('qualification cannot borrow another readiness input')
    base = legacy.plan(commit, mode, run_id, execution_profile=execution_profile)
    body = dict(policy=POLICY, spec=deepcopy(SPEC), acquisition_plan=base,
        runtime=deepcopy(runtime), source_commit=commit, execution_profile=execution_profile,
        qualification_required=mode == 'cohort', qualification=deepcopy(qualification), directory=directory,
        base_v1_plan_used_only_for_schedule_acquisition_and_limits=True)
    return legacy.envelope(body, 'plan_id')


def validate_plan(value):
    body = value['body']; base = body['acquisition_plan']['body']
    expected = plan(body['source_commit'], base['mode'], base['run_id'], body['runtime'],
        execution_profile=body['execution_profile'], qualification=body['qualification'],directory=body['directory'])
    if legacy.canonical(value) != legacy.canonical(expected):
        raise ValueError('session plan/spec/order/limits changed')


class Session:
    policy = POLICY
    validate = staticmethod(validate_plan)
    cohort_protocol = legacy
    gate_key = 'formal_random_gate_passed'

    def __init__(self, root):
        self.root = Path(root).resolve()
        self.plan = read(self.root / 'plan.json')
        if self.plan.get('body',{}).get('policy')!=self.policy:
            raise ValueError('not a v2 session; use --inspect-legacy for read-only v1 audit')
        self.validate(self.plan)
        if self.plan['body']['directory']!=str(self.root):
            raise ValueError('session directory identity changed; copied sessions cannot dispatch')
        self.base = self.plan['body']['acquisition_plan']
        self.events = []
        self.reload()

    @classmethod
    def create(cls, root, frozen):
        cls.validate(frozen)
        root = Path(root).resolve()
        if frozen['body']['directory'] not in (None,str(root)):
            raise ValueError('plan is already bound to another directory')
        body=deepcopy(frozen['body']);body['directory']=str(root)
        frozen=legacy.envelope(body,'plan_id')
        acquisition=source_acquisition_plan(body['acquisition_plan'],body['runtime'])
        root.mkdir(parents=True, exist_ok=False)
        atomic(root / 'plan.json', frozen)
        atomic(root / 'acquisition_plan.json', acquisition)
        (root / 'events').mkdir()
        created=cls(root)
        atomic(root/'status.json',created.summary())
        return created

    def reload(self):
        if legacy.canonical(read(self.root / 'plan.json')) != legacy.canonical(self.plan):
            raise ValueError('session plan changed')
        acquisition=source_acquisition_plan(self.base,self.plan['body']['runtime'])
        if legacy.canonical(read(self.root / 'acquisition_plan.json')) != legacy.canonical(acquisition):
            raise ValueError('acquisition template changed')
        self.events = []
        previous = self.plan['plan_id']
        for index, path in enumerate(sorted((self.root / 'events').iterdir()), 1):
            if path.name.startswith('.pending-'):
                continue
            if path.name != f'{len(self.events)+1:08d}.json' or path.is_symlink():
                raise ValueError('session event gap, duplicate or unexpected file')
            event = read(path); body = event['body']
            if (event != legacy.envelope(body, 'event_id') or type(body['index']) is not int or body['index'] != len(self.events)+1
                    or body['previous'] != previous or body['plan_id'] != self.plan['plan_id']):
                raise ValueError('session event hash chain changed')
            self.events.append(event); previous = event['event_id']
        self._reduce()

    def _reduce(self):
        self.rows = {group: [dict(deepcopy(row), status='UNRUN', attempts=[], verdict=None)
                            for row in self.base['body'][group]] for group in ('sources', 'tasks')}
        self.state = 'READY'; self.segment = 0; self.corpus = None; self.active = None
        self.halt_reason = None; self.pause_reason = None
        for event in self.events:
            kind, value = event['body']['kind'], event['body']['value']
            if kind == 'SEGMENT':
                if self.state not in ('READY', 'PAUSED') or type(value['number']) is not int or value['number'] != self.segment+1 or self.active:
                    raise ValueError('invalid segment transition')
                self.segment += 1; self.state = 'RUNNING'; self.pause_reason = None
            elif kind == 'BEGIN':
                expected = self.next_slot()
                if self.state != 'RUNNING' or self.active or expected != (value['group'], value['slot']):
                    raise ValueError('attempt dispatch reordered or duplicates a completed slot')
                row = self.row(value['group'], value['slot'])
                number = len(row['attempts'])+1
                if (type(value['attempt']) is not int or value['attempt'] != number or number > SPEC['maximum_interrupted_attempts_per_slot']+1
                        or value['directory'] != self.attempt_path(value['group'], value['slot'], number)):
                    raise ValueError('attempt retry bound/path changed')
                row['attempts'].append(dict(value, status='RUNNING'))
                row['status'] = 'RUNNING'; self.active = (value['group'], value['slot'])
            elif kind in ('RECORDED', 'USER_INTERRUPTED'):
                if self.state!='RUNNING' or self.active != (value['group'], value['slot']):
                    raise ValueError('terminal event without matching active attempt')
                row = self.row(*self.active); attempt = row['attempts'][-1]
                if type(value['attempt']) is not int or value['attempt'] != attempt['attempt']:
                    raise ValueError('terminal attempt identity changed')
                if value['manifest'] != f"manifests/{value['group']}-{value['slot']}-{value['attempt']:03d}.json":
                    raise ValueError('evidence manifest path changed')
                if kind == 'RECORDED':
                    verdict = legacy._verdict(value['verdict'], value['group'] == 'tasks')
                    if legacy.canonical(verdict) != legacy.canonical(value['verdict']):
                        raise ValueError('unsafe or malformed recorded verdict')
                    if ((value['return_code'] is not None and type(value['return_code']) is not int)
                            or value['return_code'] is None and verdict['passed']):
                        raise ValueError('recorded success requires a typed collector exit code')
                    row['verdict'] = deepcopy(verdict)
                    row['collector_return_code'] = value['return_code']
                elif (value['owned_processes_absent'] is not True or not isinstance(value['reason'], str) or not value['reason'].strip()
                      or value['acknowledged_by_user'] is not True):
                    raise ValueError('interruption lacks user acknowledgement/cleanup')
                attempt.update(deepcopy(value), status=kind)
                row['status'] = kind; self.active = None
            elif kind == 'CORPUS':
                if self.corpus is not None or self.active or self.state != 'RUNNING':
                    raise ValueError('corpus already frozen or transition invalid')
                expected = self.cohort_protocol.make_corpus(self.base, self.project(), self.plan['body']['runtime'])
                if legacy.canonical(value) != legacy.canonical(expected):
                    raise ValueError('corpus differs from all declared successful sources')
                self.corpus = deepcopy(value)
            elif kind == 'PAUSE_REQUESTED':
                if self.state != 'RUNNING' or value['mode'] not in ('boundary', 'cancel') or not value['reason']:
                    raise ValueError('invalid pause request')
            elif kind == 'METADATA_RECHECK':
                if (self.state not in ('READY','RUNNING','PAUSED') or not value['label']
                        or type(value['retry']) is not int or value['retry']!=1):
                    raise ValueError('invalid metadata-only pause recheck')
            elif kind == 'PAUSED':
                if self.state != 'RUNNING' or self.active or not value['reason']:
                    raise ValueError('pause cannot hide an active attempt')
                self.state = 'PAUSED'; self.pause_reason = value['reason']
            elif kind == 'HALTED':
                if self.state not in ('READY','RUNNING','PAUSED') or not value['reason']:
                    raise ValueError('invalid failure halt')
                self.state = 'HALTED'; self.halt_reason = value['reason']
            elif kind == 'COMPLETED':
                if (self.state != 'RUNNING' or self.active or self.corpus is None
                        or any(r['status']!='RECORDED' for rows in self.rows.values() for r in rows)):
                    raise ValueError('incomplete session cannot finish')
                self.state = 'COMPLETED'
            elif self.apply_extension(kind,value):
                pass
            else:
                raise ValueError('unknown session event')

    def apply_extension(self,kind,value):
        return False

    def row(self, group, slot):
        if group not in self.rows:
            raise ValueError('unknown session group')
        key = 'scene_id' if group == 'sources' else 'case_id'
        matches = [r for r in self.rows[group] if r[key] == slot]
        if len(matches) != 1:
            raise ValueError('unknown slot')
        return matches[0]

    def next_slot(self):
        for group in ('sources', 'tasks'):
            if group == 'tasks' and self.corpus is None:
                return None
            for row in self.rows[group]:
                if row['status'] != 'RECORDED':
                    return group, row['scene_id' if group == 'sources' else 'case_id']
        return None

    @staticmethod
    def attempt_path(group, slot, number):
        return f'{group}/{slot}/attempt_{number:03d}'

    def project(self):
        """A v1-shaped readback view, never a v1 resumable journal or gate."""
        value = self.cohort_protocol.initial_journal(self.base)
        for group in ('sources','tasks'):
            for target, row in zip(value[group], self.rows[group]):
                if row['status'] == 'RECORDED':
                    target.update(status='RECORDED', verdict=deepcopy(row['verdict']),
                        collector_return_code=row['collector_return_code'])
        if self.corpus is not None:
            value['corpus_id'] = self.corpus['corpus_id']
        return value

    def append(self, kind, value):
        body = dict(index=len(self.events)+1, previous=self.events[-1]['event_id'] if self.events else self.plan['plan_id'],
            plan_id=self.plan['plan_id'], kind=kind, value=deepcopy(value))
        event = legacy.envelope(body, 'event_id')
        old = self.events[:]
        self.events.append(event)
        try:
            self._reduce()
        except Exception:
            self.events = old; self._reduce(); raise
        try:
            atomic(self.root / 'events' / f"{body['index']:08d}.json", event)
        except Exception:
            self.reload(); raise
        atomic(self.root / 'status.json', self.summary(), replace=True)

    def summary(self):
        report = self.cohort_protocol.summary(self.base, self.project())
        passed = report.pop(self.gate_key)
        report.update(policy=POLICY, session_plan_id=self.plan['plan_id'], state=self.state,
            segment=self.segment, head_event_id=self.events[-1]['event_id'] if self.events else self.plan['plan_id'],
            active_slot=list(self.active) if self.active else None, halt_reason=self.halt_reason,
            pause_reason=self.pause_reason, resumable_v2_gate_passed=passed and self.state=='COMPLETED',
            formal_random_gate_passed=False, old_v1_gate_awarded=False,
            user_interrupted_attempts=sum(a['status']=='USER_INTERRUPTED' for g in self.rows.values() for r in g for a in r['attempts']),
            total_attempts=sum(len(r['attempts']) for g in self.rows.values() for r in g),
            metadata_rechecks=sum(e['body']['kind']=='METADATA_RECHECK' for e in self.events),
            task_slots=[dict(case_id=r['case_id'], status=r['status'], attempts=len(r['attempts'])) for r in self.rows['tasks']])
        for group in ('sources','tasks'):
            prefix = 'source' if group == 'sources' else 'task'
            report[prefix+'_unrun'] = sum(r['status']=='UNRUN' for r in self.rows[group])
            report[prefix+'_running'] = sum(r['status']=='RUNNING' for r in self.rows[group])
            report[prefix+'_interrupted_slots'] = sum(r['status']=='USER_INTERRUPTED' for r in self.rows[group])
            report[prefix+'_attempts'] = sum(len(r['attempts']) for r in self.rows[group])
        for backend, row in report['backends'].items():
            selected = [r for r in self.rows['tasks'] if r['backend']==backend]
            row['remaining'] = row['planned']-row['recorded']
            row['unrun'] = sum(r['status']=='UNRUN' for r in selected)
            row['running'] = sum(r['status']=='RUNNING' for r in selected)
            row['interrupted_slots'] = sum(r['status']=='USER_INTERRUPTED' for r in selected)
            row['attempts'] = sum(len(r['attempts']) for r in selected)
            if row['gate'] in ('PASS','DEVELOPMENT_PASS'):
                row['gate'] += '_V2'
        return report

    def begin_segment(self, current_identity, *, resume=False, process_proof=None):
        if legacy.canonical(current_identity) != legacy.canonical(self.plan['body']['runtime']):
            raise ValueError('source/runtime identity differs; start a separately declared experiment')
        if (resume and self.state not in ('READY','PAUSED')) or (not resume and self.state != 'READY'):
            raise ValueError('explicit resume of a paused session required')
        self.verify_evidence()
        segment = self.root / 'segments' / f'{self.segment+1:06d}'
        if segment.exists() and (segment.is_symlink() or not segment.is_dir() or any(segment.iterdir())):
            raise ValueError('uncommitted segment contains evidence; recovery required')
        segment.mkdir(parents=True, exist_ok=True)
        self.append('SEGMENT', dict(number=self.segment+1, wall_time_ns=time.time_ns(),process_proof=process_proof))
        return segment

    def begin(self, group, slot):
        row = self.row(group, slot); number = len(row['attempts'])+1
        directory = self.attempt_path(group, slot, number)
        if (self.root / directory).exists() or (self.root / directory).is_symlink():
            raise ValueError('attempt path already exists; never overwrite evidence')
        self.append('BEGIN', dict(group=group, slot=slot, attempt=number, directory=directory))
        return self.root / directory

    def terminal(self, kind, *, verdict=None, return_code=None, reason=None, sidecars=()):
        if self.active is None:
            raise ValueError('no active attempt')
        group, slot = self.active; attempt = self.row(group, slot)['attempts'][-1]
        name = f"manifests/{group}-{slot}-{attempt['attempt']:03d}.json"
        value = dict(group=group, slot=slot, attempt=attempt['attempt'], manifest=name)
        directory = self.root / attempt['directory']
        directory.mkdir(parents=True, exist_ok=True)
        evidence = inventory(directory)
        extra = {}
        for path in sidecars:
            path = Path(path).resolve()
            if not path.is_relative_to(self.root) or not path.is_file() or path.is_symlink():
                raise ValueError('invalid attempt sidecar')
            extra[path.relative_to(self.root).as_posix()] = sha256(path.read_bytes()).hexdigest()
        artifact = dict(directory=attempt['directory'], files=evidence, sidecars=extra)
        if (self.root / name).exists():
            if legacy.canonical(read(self.root / name)) != legacy.canonical(artifact):
                raise ValueError('uncommitted attempt manifest differs; recovery refused')
        else:
            atomic(self.root / name, artifact)
        value['manifest_sha256'] = digest(artifact)
        if kind == 'RECORDED':
            value.update(verdict=verdict, return_code=return_code)
        else:
            value.update(reason=reason, owned_processes_absent=True, acknowledged_by_user=True)
        self.append(kind, value)

    def verify_evidence(self):
        for event in self.events:
            value = event['body']['value']
            if event['body']['kind'] not in ('RECORDED','USER_INTERRUPTED'):
                continue
            artifact = read(self.root / value['manifest'])
            if digest(artifact) != value['manifest_sha256']:
                raise ValueError('attempt manifest changed')
            expected = self.attempt_path(value['group'], value['slot'], value['attempt'])
            if artifact['directory'] != expected or inventory(self.root / expected) != artifact['files']:
                raise ValueError('retained attempt evidence changed')
            for name, expected_hash in artifact['sidecars'].items():
                path = self.root / name
                if (Path(name).is_absolute() or '..' in Path(name).parts or path.is_symlink()
                        or sha256(path.read_bytes()).hexdigest()!=expected_hash):
                    raise ValueError('attempt supervisor log changed')
        for event in self.events:
            if event['body']['kind']=='PAUSE_REQUESTED' and 'request_file' in event['body']['value']:
                value = event['body']['value']; name=value['request_file']
                if (Path(name).is_absolute() or '..' in Path(name).parts
                        or digest(read(self.root/name))!=value['request_sha256']):
                    raise ValueError('acknowledged pause request changed')
        if self.corpus is not None and legacy.canonical(read(self.root / 'corpus.json')) != legacy.canonical(self.corpus):
            raise ValueError('frozen corpus file changed')

    @contextmanager
    def lease(self):
        import fcntl
        with (self.root / 'writer.lock').open('a') as stream:
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise ValueError('another dispatcher owns this session') from error
            try:
                self.reload()
                yield
            finally:
                fcntl.flock(stream, fcntl.LOCK_UN)

    def writer_active(self):
        import fcntl
        path=self.root/'writer.lock'
        if not path.exists():return False
        with path.open('r') as stream:
            try:fcntl.flock(stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:return True
            fcntl.flock(stream,fcntl.LOCK_UN)
            return False

    def request_pause(self, mode, reason):
        if (self.state != 'RUNNING' or mode not in ('boundary','cancel')
                or not isinstance(reason,str) or not 1<=len(reason.strip())<=1000):
            raise ValueError('pause requires an active segment and a nonempty reason')
        if not self.writer_active():
            raise ValueError('dispatcher is not live; use explicit crash recovery, not a stale RUNNING marker')
        path = self.root / 'segments' / f'{self.segment:06d}' / f'{mode}.request.json'
        atomic(path, dict(plan_id=self.plan['plan_id'], mode=mode, reason=reason, requested_wall_ns=time.time_ns()))
        return path
