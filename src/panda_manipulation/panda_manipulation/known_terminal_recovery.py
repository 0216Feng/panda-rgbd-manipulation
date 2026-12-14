"""A new ledger for one verified consumer defect; a HALTED parent is never resumed."""
from copy import deepcopy
from pathlib import Path

from . import legacy_experiment_bridge as bridge, resumable_experiment as flow, random_regression as protocol

POLICY='known_python_terminal_recovery_v1'
AUDIT_POLICY='legacy_python_model_sidecar_readback_audit_v1'
SPEC=dict(policy=POLICY,parent_must_remain_halted=True,recorded_prefix=25,recovered_terminals=1,
    remaining_original_slots=34,physical_retry_performed=False,numerical_limits_changed=False,
    original_gate_awarded=False,metadata_recovery_only=True)


class FrozenParent(bridge.BridgeSession):
    """Read-only decoding of a verified copy, never a dispatchable directory alias."""
    def __init__(self,root):
        self.root=Path(root).resolve();self.plan=flow.read(self.root/'plan.json')
        bridge.validate_plan(self.plan);self.base=self.plan['body']['acquisition_plan'];self.events=[]
        self.reload()

    def deny(self,*args,**kwargs):raise ValueError('frozen parent view cannot write, control or execute')
    append=lease=begin_segment=begin=terminal=request_pause=deny


def replay_parent(payload):
    frozen=payload['parent_plan'];events=payload['parent_events'];bridge.validate_plan(frozen)
    parent=object.__new__(FrozenParent)
    parent.root=Path(frozen['body']['directory']);parent.plan=deepcopy(frozen)
    parent.base=parent.plan['body']['acquisition_plan'];parent.events=deepcopy(events)
    previous=frozen['plan_id']
    for index,event in enumerate(events,1):
        body=event['body']
        if (event!=protocol.envelope(body,'event_id') or type(body['index']) is not int
                or body['index']!=index or body['previous']!=previous or body['plan_id']!=frozen['plan_id']):
            raise ValueError('parent event chain changed')
        previous=event['event_id']
    parent._reduce()
    return parent


def validate_inventory(files):
    if not isinstance(files,dict) or not files:raise ValueError('missing recovery inventory')
    for name,value in files.items():
        if (not isinstance(name,str) or Path(name).is_absolute() or '..' in Path(name).parts
                or not isinstance(value,str) or len(value)!=64 or any(c not in '0123456789abcdef' for c in value)):
            raise ValueError('unsafe recovery inventory')


def validate_recovery(payload):
    if set(payload)!={'parent_plan','parent_events','audit','admission_audit'}:raise ValueError('recovery payload fields differ')
    parent=replay_parent(payload);audit=payload['audit'];tasks=parent.rows['tasks']
    if (parent.state!='HALTED' or len(tasks)!=60 or [r['status'] for r in tasks]!=['RECORDED']*25+['RUNNING']+['UNRUN']*34
            or parent.active!=('tasks',tasks[25]['case_id']) or tasks[25]['backend']!='python'
            or tasks[24]['backend']!='native' or len(tasks[25]['attempts'])!=1):
        raise ValueError('recovery requires the exact 25-record prefix and Python terminal slot')
    missing=parent.root/tasks[25]['attempts'][-1]['directory']/'model_inputs.json'
    if parent.halt_reason!=f"FileNotFoundError: [Errno 2] No such file or directory: '{missing}'":
        raise ValueError('unrelated HALTED cause is not recoverable')
    if any(not r['verdict']['integrity_verified'] or r['verdict']['controller_failure'] for r in tasks[:25]):
        raise ValueError('recorded integrity/controller failure cannot be recovered')
    verdict=protocol._verdict(audit['terminal_verdict'],True);supervision=audit['supervision']
    if (audit['policy']!=AUDIT_POLICY or audit['audit_dirty']!='' or audit['audit_passed'] is not True
            or audit['parent_state']!='HALTED' or audit['parent_directory']!=str(parent.root)
            or audit['parent_plan_id']!=parent.plan['plan_id'] or audit['parent_head_event_id']!=parent.events[-1]['event_id']
            or audit['parent_source_commit']!=parent.plan['body']['source_commit']
            or audit['terminal_case']!=tasks[25]['case_id'] or type(audit['terminal_attempt']) is not int or audit['terminal_attempt']!=1
            or not verdict['passed'] or not verdict['integrity_verified'] or verdict['controller_failure']
            or protocol.canonical(verdict)!=protocol.canonical(audit['terminal_verdict'])
            or audit['sealed_continuation_replays']!=[tasks[24]['case_id']]
            or audit['legacy_replay']!=dict(cohort=dict(sources=30,recorded_tasks=24),qualification=dict(sources=3,recorded_tasks=6))
            or type(supervision['return_code']) is not int or supervision['return_code']!=0
            or supervision['cancelled'] is not False or supervision['producer_result_present'] is not True
            or supervision['cleanup']['forced'] is not False or supervision['cleanup']['remaining']!=[]
            or supervision['cleanup'].get('visibility_error') is not None
            or audit['owned_processes_remaining']!=[] or audit['visibility_error'] is not None
            or not isinstance(audit['current_process_proof'],dict)):
        raise ValueError('terminal audit, prefix or durable cleanup differs')
    for name,expected in [('parent_files_unchanged',True),('parent_ledger_modified',False),
            ('physical_retry_performed',False),('retrospective_readback',True),('original_v1_gate_awarded',False),
            ('formal_gate_awarded',False),('recovery_or_continuation_authorized',False)]:
        if audit[name] is not expected:raise ValueError('audit scope/immutability flags differ')
    commit=audit['audit_source_commit']
    if not isinstance(commit,str) or len(commit)!=40 or any(c not in '0123456789abcdef' for c in commit):
        raise ValueError('invalid audit source commit')
    validate_inventory(audit['parent_inventory']);validate_inventory(audit['audit_source_files'])
    if (set(audit['audit_source_files'])!={
            'scripts/audit_legacy_bridge_terminal.py','scripts/run_legacy_random_bridge.py',
            'src/panda_manipulation/panda_manipulation/legacy_experiment_bridge.py',
            'src/panda_manipulation/panda_manipulation/resumable_experiment.py'}
            or audit['scope']!='terminal evidence replay only; HALTED stays HALTED and no task is re-executed'):
        raise ValueError('audit source coverage or scope differs')
    fresh=payload['admission_audit'];volatile={'audit_source_commit','audit_dirty','current_process_proof'}
    if (fresh['audit_dirty']!='' or not isinstance(fresh['current_process_proof'],dict)
            or protocol.canonical({k:v for k,v in fresh.items() if k not in volatile})
                !=protocol.canonical({k:v for k,v in audit.items() if k not in volatile})):
        raise ValueError('fresh admission audit differs from the retained terminal replay')
    return parent


def plan(commit,runtime,payload,*,directory=None):
    parent=validate_recovery(payload)
    if payload['admission_audit']['audit_source_commit']!=commit:raise ValueError('admission audit execution source changed')
    body=bridge.plan(commit,runtime,parent.plan['body']['origin'],directory=directory)['body']
    if protocol.canonical(bridge.runtime_payload(runtime))!=protocol.canonical(bridge.runtime_payload(parent.plan['body']['runtime'])):
        raise ValueError('parent compiled runtime changed')
    body.update(policy=POLICY,spec=deepcopy(SPEC),recovery=deepcopy(payload))
    body['qualification']['directory']='parent/legacy_qualification'
    return protocol.envelope(body,'plan_id')


def validate_plan(value):
    body=value['body'];expected=plan(body['source_commit'],body['runtime'],body['recovery'],directory=body['directory'])
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('recovery plan or limits changed')


class RecoverySession(flow.Session):
    policy=POLICY
    validate=staticmethod(validate_plan)

    def parent(self):
        if not hasattr(self,'_parent_view'):self._parent_view=replay_parent(self.plan['body']['recovery'])
        return self._parent_view

    def attempt_path(self,group,slot,number):
        row=self.parent().row(group,slot)
        if number<=len(row['attempts']):return 'parent/'+row['attempts'][number-1]['directory']
        return flow.Session.attempt_path(group,slot,number)

    def apply_extension(self,kind,value):
        if kind!='IMPORT_KNOWN_TERMINAL':return False
        payload=self.plan['body']['recovery']
        if (self.state!='READY' or self.segment!=0 or self.active or self.corpus is not None
                or any(r['status']!='UNRUN' for rows in self.rows.values() for r in rows)
                or value!=dict(recovery_sha256=flow.digest(payload))):
            raise ValueError('recovery import changed, repeated or reordered')
        parent=self.parent()
        self.rows=deepcopy(parent.rows)
        for group,rows in self.rows.items():
            for row in rows:
                for attempt in row['attempts']:
                    attempt['parent_status']=attempt['status'];attempt['imported_parent']=True
                    attempt['directory']='parent/'+attempt['directory']
                    if 'manifest' in attempt:attempt['manifest']='parent/'+attempt['manifest']
        row=self.row('tasks',payload['audit']['terminal_case'])
        row.update(status='RECORDED',verdict=deepcopy(payload['audit']['terminal_verdict']),collector_return_code=0)
        row['attempts'][-1].update(status='RECORDED',known_terminal_readback_recovered=True)
        self.corpus=deepcopy(parent.corpus);self.state='PAUSED'
        self.pause_reason='known terminal imported without a physical retry; parent remains HALTED'
        return True

    def verify_evidence(self):
        super().verify_evidence();payload=self.plan['body']['recovery']
        if flow.inventory(self.root/'parent')!=payload['audit']['parent_inventory']:
            raise ValueError('retained parent bytes changed')
        view=FrozenParent(self.root/'parent');view.verify_evidence()
        if (protocol.canonical(view.plan)!=protocol.canonical(payload['parent_plan'])
                or protocol.canonical(view.events)!=protocol.canonical(payload['parent_events'])
                or protocol.canonical(flow.read(self.root/'import_audit.json'))!=protocol.canonical(payload['audit'])
                or protocol.canonical(flow.read(self.root/'admission_audit.json'))!=protocol.canonical(payload['admission_audit'])):
            raise ValueError('copied parent/audit differs from frozen recovery metadata')

    def summary(self):
        value=super().summary();passed=value.pop('resumable_v2_gate_passed');attached=self.corpus is not None
        value.update(policy=POLICY,source_commit=self.plan['body']['source_commit'],
            parent_source_commit=self.plan['body']['recovery']['parent_plan']['body']['source_commit'],
            legacy_source_commit=self.plan['body']['origin']['runtime']['source_commit'],parent_state='HALTED',
            recovered_bridge_gate_passed=passed,resumable_v2_gate_passed=False,old_v1_gate_awarded=False,
            imported_recorded_tasks=26 if attached else 0,new_recorded_tasks=value['recorded_tasks']-(26 if attached else 0),
            original_legacy_recorded_tasks=24 if attached else 0,imported_continuation_records=1 if attached else 0,
            recovered_known_terminal_tasks=1 if attached else 0,imported_sources=30 if attached else 0,
            new_source_acquisitions=0,import_complete=attached)
        for row in value['backends'].values():
            if row['gate']=='PASS_V2':row['gate']='PASS_RECOVERED_BRIDGE'
        return value


def import_session(root,frozen,parent):
    validate_plan(frozen);payload=frozen['body']['recovery']
    row=parent.row('tasks',payload['audit']['terminal_case']);attempt=row['attempts'][-1]
    output=parent.root/attempt['directory']
    report=flow.read(parent.root/'supervision'/f"tasks-{row['case_id']}-{attempt['attempt']:03d}.json")
    if ((output/'model_inputs.json').exists() or flow.read(output/'result.json')['final_state']!='SUCCESS'
            or protocol.canonical(report)!=protocol.canonical(payload['audit']['supervision'])):
        raise ValueError('retained raw terminal/exit differs from the frozen audit')
    created=RecoverySession.create(root,frozen)
    with parent.lease(),created.lease():
        if parent.state!='HALTED' or flow.inventory(parent.root)!=payload['audit']['parent_inventory']:
            raise ValueError('parent changed before recovery copy')
        bridge.copy_verified(parent.root,created.root/'parent',payload['audit']['parent_inventory'])
        flow.atomic(created.root/'import_audit.json',payload['audit'])
        flow.atomic(created.root/'admission_audit.json',payload['admission_audit'])
        flow.atomic(created.root/'corpus.json',parent.corpus)
        created.append('IMPORT_KNOWN_TERMINAL',dict(recovery_sha256=flow.digest(payload)))
        created.verify_evidence()
        if flow.inventory(parent.root)!=payload['audit']['parent_inventory']:raise ValueError('original parent changed during import')
    return created
