"""A distinct migration ledger; preserves v1 bytes and distinguishes execution/input commits."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import shutil

from . import random_regression as legacy, resumable_experiment as session

POLICY='equivalent_execution_legacy_bridge_v1'
SPEC=dict(policy=POLICY,original_results_immutable=True,original_gate_awarded=False,
    physical_code_must_match_original=True,compiled_runtime_must_match_original=True,
    input_and_execution_commits_separate=True,metadata_adapter='original_task_input_gate_with_verified_input_commit_v1',
    maximum_interrupted_attempts_per_slot=1,cohort_slots=60)


def runtime_payload(value):
    return {key:deepcopy(item) for key,item in value.items() if key not in ('source_commit','dirty')}


def validate_origin(origin):
    frozen=origin['plan'];journal=origin['journal'];runtime=origin['runtime'];pause=origin['pause']
    legacy.validate_journal(frozen,journal)
    if (frozen['body']['mode']!='cohort' or len(journal['tasks'])!=60 or len(journal['sources'])!=30
            or runtime['source_commit']!=frozen['body']['source_commit'] or runtime['dirty']!=''
            or pause['state']!='PAUSED_BY_USER' or pause['owned_processes_stopped'] is not True
            or pause.get('original_results_rewritten') is not False
            or pause.get('interrupted_capture_producer_finalization_complete') is not False
            or pause['source_commit']!=runtime['source_commit'] or pause['plan_id']!=frozen['plan_id']
            or pause['corpus_id']!=journal['corpus_id'] or not origin['code_files'] or not origin['model_assets']):
        raise ValueError('legacy origin, explicit user pause or runtime identity differs')
    if legacy.canonical(legacy.make_corpus(frozen,journal,runtime))!=legacy.canonical(origin['corpus']):
        raise ValueError('legacy corpus differs')
    statuses=[r['status'] for r in journal['tasks']]
    if statuses.count('RUNNING')!=1:
        raise ValueError('migration requires one explicitly user-interrupted slot')
    at=statuses.index('RUNNING')
    if statuses!=['RECORDED']*at+['RUNNING']+['UNRUN']*(59-at):
        raise ValueError('legacy prefix/order has holes or replacements')
    if (pause['recorded_tasks']!=at or pause['interrupted_case']!=journal['tasks'][at]['case_id']
            or pause['unrun_tasks']!=59-at):
        raise ValueError('pause checkpoint counts differ')
    if any(not r['verdict']['integrity_verified'] or r['verdict']['controller_failure']
           for r in journal['tasks'][:at]):
        raise ValueError('legacy integrity/controller failure cannot be migrated into normal continuation')
    for group in ('cohort_files','qualification_files','pause_files','code_files','model_assets'):
        for name,value in origin[group].items():
            if (Path(name).is_absolute() or '..' in Path(name).parts or not isinstance(value,str)
                    or len(value)!=64 or any(c not in '0123456789abcdef' for c in value)):
                raise ValueError('invalid legacy inventory')
    if f"captures/{pause['interrupted_case']}/result.json" in origin['cohort_files']:
        raise ValueError('known terminal result in interrupted slot must not be replaced')


def plan(execution_commit,runtime,origin,*,directory=None):
    validate_origin(origin)
    if (not isinstance(execution_commit,str) or len(execution_commit)!=40
            or any(c not in '0123456789abcdef' for c in execution_commit)
            or runtime.get('source_commit')!=execution_commit or type(runtime.get('dirty')) is not str or runtime['dirty']!=''
            or legacy.canonical(runtime_payload(runtime))!=legacy.canonical(runtime_payload(origin['runtime']))):
        raise ValueError('execution runtime is not byte-equivalent to the legacy runtime')
    qualification=dict(directory='legacy_qualification',inventory_sha256=session.digest(origin['qualification_files']),
        legacy_source_commit=origin['runtime']['source_commit'])
    body=dict(policy=POLICY,spec=deepcopy(SPEC),source_commit=execution_commit,runtime=deepcopy(runtime),
        acquisition_plan=deepcopy(origin['plan']),origin=deepcopy(origin),qualification=qualification,
        qualification_required=True,execution_profile=origin['plan']['body'].get('execution_profile','legacy'),directory=directory)
    return legacy.envelope(body,'plan_id')


def validate_plan(value):
    body=value['body']
    expected=plan(body['source_commit'],body['runtime'],body['origin'],directory=body['directory'])
    if legacy.canonical(value)!=legacy.canonical(expected):
        raise ValueError('bridge plan/provenance/limits changed')


class BridgeSession(session.Session):
    policy=POLICY
    validate=staticmethod(validate_plan)

    def attempt_path(self,group,slot,number):
        if number==1:
            key='scene_id' if group=='sources' else 'case_id'
            old=next(r for r in self.plan['body']['origin']['journal'][group] if r[key]==slot)
            if group=='sources' or old['status']!='UNRUN':
                return f"legacy/{'sources' if group=='sources' else 'captures'}/{slot}"
        return session.Session.attempt_path(group,slot,number)

    def apply_extension(self,kind,value):
        if kind!='IMPORT_LEGACY':return False
        if (self.state!='READY' or self.segment!=0 or self.active or self.corpus is not None
                or any(r['status']!='UNRUN' for rows in self.rows.values() for r in rows)
                or value!=dict(origin_sha256=session.digest(self.plan['body']['origin']))):
            raise ValueError('legacy import changed, repeated or reordered')
        origin=self.plan['body']['origin']
        for group in ('sources','tasks'):
            key='scene_id' if group=='sources' else 'case_id'
            for row,old in zip(self.rows[group],origin['journal'][group]):
                if old['status']=='UNRUN':continue
                state='USER_INTERRUPTED' if old['status']=='RUNNING' else 'RECORDED'
                row['status']=state
                row['attempts']=[dict(group=group,slot=row[key],attempt=1,
                    directory=self.attempt_path(group,row[key],1),status=state,imported=True,
                    original_state=old['status'],legacy_source_commit=origin['runtime']['source_commit'])]
                if state=='RECORDED':
                    row['verdict']=deepcopy(old['verdict']);row['collector_return_code']=old['collector_return_code']
        self.corpus=deepcopy(origin['corpus']);self.state='PAUSED'
        self.pause_reason='explicit legacy user pause imported without changing original files'
        return True

    def verify_evidence(self):
        super().verify_evidence()
        for folder,key in [('legacy','cohort_files'),('legacy_qualification','qualification_files'),('legacy_pause','pause_files')]:
            if session.inventory(self.root/folder)!=self.plan['body']['origin'][key]:
                raise ValueError('imported legacy bytes changed: '+folder)
        origin=self.plan['body']['origin']
        for folder,name,key in [('legacy','plan.json','plan'),('legacy','journal.json','journal'),
                                ('legacy','corpus.json','corpus'),('legacy','runtime_identity.json','runtime'),
                                ('legacy_pause','checkpoint.json','pause')]:
            if legacy.canonical(session.read(self.root/folder/name))!=legacy.canonical(origin[key]):
                raise ValueError('embedded legacy metadata differs from copied original: '+key)

    def summary(self):
        value=super().summary();origin=self.plan['body']['origin']
        passed=value.pop('resumable_v2_gate_passed')
        imported=sum(r['status']=='RECORDED' for r in origin['journal']['tasks'])
        attached=self.corpus is not None
        value.update(policy=POLICY,legacy_source_commit=origin['runtime']['source_commit'],
            execution_source_commit=self.plan['body']['source_commit'],source_commit=self.plan['body']['source_commit'],
            bridge_aggregate_gate_passed=passed,resumable_v2_gate_passed=False,
            imported_recorded_tasks=imported if attached else 0,new_recorded_tasks=value['recorded_tasks']-(imported if attached else 0),
            imported_source_acquisitions=30 if attached else 0,new_source_acquisitions=0,
            import_complete=attached,old_v1_gate_awarded=False)
        for row in value['backends'].values():
            if row['gate']=='PASS_V2':row['gate']='PASS_BRIDGE'
        return value


def copy_verified(source,destination,expected):
    if session.inventory(source)!=expected:raise ValueError('legacy data changed before copy')
    shutil.copytree(source,destination)
    if session.inventory(destination)!=expected:raise ValueError('legacy copy verification failed')


def import_session(root,frozen,*,legacy_dir,qualification_dir,pause_dir):
    created=BridgeSession.create(root,frozen)
    origin=created.plan['body']['origin']
    with created.lease():
        copy_verified(legacy_dir,created.root/'legacy',origin['cohort_files'])
        copy_verified(qualification_dir,created.root/'legacy_qualification',origin['qualification_files'])
        copy_verified(pause_dir,created.root/'legacy_pause',origin['pause_files'])
        session.atomic(created.root/'corpus.json',origin['corpus'])
        created.append('IMPORT_LEGACY',dict(origin_sha256=session.digest(origin)))
        created.verify_evidence()
    return created
