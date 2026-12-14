#!/usr/bin/env python3
"""Read-only terminal replay after the Python model-sidecar consumer defect. Never resumes."""
import argparse
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
import run_legacy_random_bridge as cli
from panda_manipulation import legacy_experiment_bridge as bridge,resumable_experiment as flow
from panda_manipulation.experiment_process import visibility_proof,ownership_scope,owned_processes

POLICY='legacy_python_model_sidecar_readback_audit_v1'


class HistoricalAdapter(cli.Adapter):
    def verify_capture_source(self,manifest,config,commit):
        files=cli.git_blobs(commit,manifest['files'])
        cli.historical_checker(commit,files)(manifest,config,commit)


def terminal_candidate(store):
    if store.state!='HALTED' or not store.active or store.active[0]!='tasks' or store.writer_active():
        raise ValueError('requires a stopped HALTED bridge with a retained active task')
    row=store.row(*store.active);attempt=row['attempts'][-1]
    output=store.root/attempt['directory'];missing=output/'model_inputs.json'
    expected=f"FileNotFoundError: [Errno 2] No such file or directory: '{missing}'"
    if (row['backend']!='python' or store.halt_reason!=expected or missing.exists()
            or row['status']!='RUNNING' or attempt['status']!='RUNNING'):
        raise ValueError('not the precise Python model-sidecar consumer defect')
    supervision=flow.read(store.root/'supervision'/f"tasks-{row['case_id']}-{attempt['attempt']:03d}.json")
    if (type(supervision['return_code']) is not int or supervision['return_code']!=0
            or supervision['cancelled'] is not False or supervision['producer_result_present'] is not True
            or supervision['cleanup']['forced'] is not False or supervision['cleanup']['remaining']!=[]
            or supervision['cleanup'].get('visibility_error') is not None
            or flow.read(output/'result.json')['final_state']!='SUCCESS'):
        raise ValueError('known terminal success and durable ordinary cleanup required; no replacement')
    return row,output,supervision


def audit(path):
    store=bridge.BridgeSession(path);before=flow.inventory(store.root)
    store.verify_evidence();row,output,supervision=terminal_candidate(store)
    origin=store.plan['body']['origin'];runtime=cli.old.runtime_identity()
    if cli.protocol.canonical(bridge.runtime_payload(runtime))!=cli.protocol.canonical(bridge.runtime_payload(store.plan['body']['runtime'])):
        raise ValueError('registered compiled runtime changed')
    cli.verify_registered_execution(origin);cli.verify_model_assets(origin['model_assets'])
    replay=cli.replay_legacy(store.root/'legacy',store.root/'legacy_qualification',origin)
    adapter=HistoricalAdapter(store);replayed=[]
    for recorded in store.rows['tasks']:
        if recorded['status']!='RECORDED' or recorded['attempts'][-1].get('imported'):continue
        actual=adapter.grade(store,'tasks',recorded,store.root/recorded['attempts'][-1]['directory'],recorded['collector_return_code'])
        if cli.protocol.canonical(actual)!=cli.protocol.canonical(recorded['verdict']):
            raise ValueError('a sealed continuation verdict changed')
        replayed.append(recorded['case_id'])
    verdict=adapter.grade(store,'tasks',row,output,supervision['return_code'])
    previous=next(e['body']['value']['process_proof'] for e in reversed(store.events) if e['body']['kind']=='SEGMENT')
    visibility_error=None;proof=None;remaining=None
    try:
        proof=visibility_proof(previous)
        with ownership_scope(proof):remaining=owned_processes(store.plan['plan_id'])
    except ValueError as error:visibility_error=str(error)
    unchanged=before==flow.inventory(store.root)
    if not unchanged:raise ValueError('parent evidence changed during read-only audit')
    return dict(policy=POLICY,audit_source_commit=runtime['source_commit'],audit_dirty=runtime['dirty'],
        audit_source_files={name:sha256((ROOT/name).read_bytes()).hexdigest() for name in (
            'scripts/audit_legacy_bridge_terminal.py','scripts/run_legacy_random_bridge.py',
            'src/panda_manipulation/panda_manipulation/legacy_experiment_bridge.py',
            'src/panda_manipulation/panda_manipulation/resumable_experiment.py')},
        parent_source_commit=store.plan['body']['source_commit'],parent_directory=str(store.root),
        parent_plan_id=store.plan['plan_id'],parent_head_event_id=store.summary()['head_event_id'],
        parent_state=store.state,parent_inventory=before,legacy_replay=replay,sealed_continuation_replays=replayed,
        terminal_case=row['case_id'],terminal_attempt=row['attempts'][-1]['attempt'],supervision=supervision,
        terminal_verdict=verdict,parent_files_unchanged=True,parent_ledger_modified=False,physical_retry_performed=False,
        current_process_proof=proof,owned_processes_remaining=remaining,visibility_error=visibility_error,
        audit_passed=verdict['passed'] and verdict['integrity_verified'] and not verdict['controller_failure']
            and remaining==[] and visibility_error is None,
        retrospective_readback=True,original_v1_gate_awarded=False,formal_gate_awarded=False,
        recovery_or_continuation_authorized=False,
        scope='terminal evidence replay only; HALTED stays HALTED and no task is re-executed')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args(argv);parent=args.session_dir.resolve();out=args.output_dir.resolve()
    if (not out.is_relative_to(ROOT/'artifacts/runs') or out.exists()
            or out.is_relative_to(parent) or parent.is_relative_to(out)):
        parser.error('choose a new separate ignored audit directory, never inside the retained parent')
    origin=flow.read(parent/'plan.json')['body']['origin']
    for name in ('legacy_directory','qualification_directory','pause_directory'):
        if name in origin:
            protected=Path(origin[name]).resolve()
            if out.is_relative_to(protected) or protected.is_relative_to(out):
                parser.error('audit output cannot overlap original source evidence or its pause checkpoint')
    value=audit(parent);out.mkdir(parents=True,exist_ok=False);flow.atomic(out/'audit.json',value)
    print(cli.protocol.canonical({key:item for key,item in value.items()
        if key not in ('parent_inventory','terminal_verdict','current_process_proof')}))
    print(cli.protocol.canonical(dict(terminal_passed=value['terminal_verdict']['passed'],
        integrity_verified=value['terminal_verdict']['integrity_verified'],metrics=value['terminal_verdict']['metrics'])))
    return 0 if value['audit_passed'] else 1


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
