#!/usr/bin/env python3
"""Explicit new-ledger import for the verified Python sidecar consumer defect."""
import argparse
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
import run_legacy_random_bridge as cli
import audit_legacy_bridge_terminal as auditor
from panda_manipulation import known_terminal_recovery as recovery,resumable_experiment as flow


def replay_copy(store):
    view=recovery.FrozenParent(store.root/'parent');view.verify_evidence();origin=view.plan['body']['origin']
    counts=cli.replay_legacy(view.root/'legacy',view.root/'legacy_qualification',origin)
    if counts!=store.plan['body']['recovery']['audit']['legacy_replay']:raise ValueError('legacy replay changed')
    adapter=auditor.HistoricalAdapter(view)
    for row in view.rows['tasks']:
        if row['status']!='RECORDED' or row['attempts'][-1].get('imported'):continue
        actual=adapter.grade(view,'tasks',row,view.root/row['attempts'][-1]['directory'],row['collector_return_code'])
        if cli.protocol.canonical(actual)!=cli.protocol.canonical(row['verdict']):raise ValueError('sealed parent verdict changed')
    audit=store.plan['body']['recovery']['audit'];row=view.row('tasks',audit['terminal_case'])
    actual=adapter.grade(view,'tasks',row,view.root/row['attempts'][-1]['directory'],audit['supervision']['return_code'])
    if cli.protocol.canonical(actual)!=cli.protocol.canonical(audit['terminal_verdict']):raise ValueError('known terminal replay changed')


class Adapter(cli.Adapter):
    completed_gate='PASS_RECOVERED_BRIDGE'

    def current_identity(self,store,signals=None):
        if store.corpus is None:raise ValueError('recovery import incomplete; no dispatch')
        runtime=cli.runner.metadata_call(store,'recovery execution identity',cli.old.runtime_identity,signals)
        if cli.protocol.canonical(runtime)!=cli.protocol.canonical(store.plan['body']['runtime']):
            raise ValueError('recovery source/runtime changed')
        cli.verify_registered_execution(store.plan['body']['origin']);cli.verify_model_assets(store.plan['body']['origin']['model_assets'])
        store.verify_evidence()
        cli.old.verify_inputs(store.root/'parent/legacy',store.corpus,store.plan['body']['origin']['runtime'])
        return runtime

    def qualification_reference(self,path,commit,runtime,profile):
        body=self.store.plan['body']
        if (commit!=body['source_commit'] or profile!=body['execution_profile']
                or cli.protocol.canonical(runtime)!=cli.protocol.canonical(body['runtime'])):
            raise ValueError('recovery qualification identity changed')
        replay_copy(self.store)
        return body['qualification']

    def command(self,store,group,row,output):
        if group!='tasks':raise ValueError('recovery cannot reacquire source inputs')
        return [sys.executable,'scripts/run_recovered_bridge_capture.py','--session-dir',str(store.root),'--case-id',row['case_id']]


def prepare(parent_path,audit_path):
    parent=cli.bridge.BridgeSession(parent_path);saved=flow.read(audit_path)
    if saved['audit_dirty']!='' or saved['audit_passed'] is not True:raise ValueError('clean passing terminal audit required')
    files=saved['audit_source_files']
    if cli.git_blobs(saved['audit_source_commit'],files)!=files:raise ValueError('audit source Git hashes differ')
    cli.equivalent_files(files)
    fresh=auditor.audit(parent.root)
    volatile={'audit_source_commit','audit_dirty','current_process_proof'}
    if (fresh['audit_passed'] is not True or fresh['audit_dirty']!=''
            or cli.protocol.canonical({k:v for k,v in saved.items() if k not in volatile})
                !=cli.protocol.canonical({k:v for k,v in fresh.items() if k not in volatile})):
        raise ValueError('fresh independent terminal audit differs or failed')
    payload=dict(parent_plan=deepcopy(parent.plan),parent_events=deepcopy(parent.events),audit=deepcopy(saved),admission_audit=deepcopy(fresh))
    recovery.validate_recovery(payload)
    runtime=cli.old.runtime_identity()
    if runtime['dirty']:raise ValueError('commit recovery software before freezing execution')
    return parent,payload,runtime


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--parent-dir',type=Path);parser.add_argument('--audit-file',type=Path)
    parser.add_argument('--import-data',action='store_true');parser.add_argument('--resume',action='store_true')
    parser.add_argument('--execute',action='store_true');parser.add_argument('--acknowledge-interruption')
    controls=parser.add_mutually_exclusive_group()
    controls.add_argument('--pause',action='store_true');controls.add_argument('--pause-now',action='store_true')
    controls.add_argument('--status',action='store_true');parser.add_argument('--reason',default='user recovery session pause')
    args=parser.parse_args(argv);root=args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs'):parser.error('new ignored session inside artifacts/runs required')
    if args.acknowledge_interruption and (not args.resume or not args.execute):parser.error('acknowledgement requires explicit resume execution')
    if args.resume or args.pause or args.pause_now or args.status:
        if args.parent_dir or args.audit_file or args.import_data:parser.error('frozen import inputs cannot change')
        store=recovery.RecoverySession(root)
        if args.pause or args.pause_now:store.request_pause('cancel' if args.pause_now else 'boundary',args.reason)
        if not args.execute:
            print(cli.protocol.canonical(dict(store.summary(),writer_active=store.writer_active())));return 0
        if not args.resume or args.pause or args.pause_now or args.status:parser.error('execution requires separate --resume --execute')
        code=cli.runner.run(store,resume=True,acknowledge=args.acknowledge_interruption,adapter=Adapter(store))
        print(cli.protocol.canonical(store.summary()));return code
    if args.execute:parser.error('import never executes; use a separate --resume --execute invocation')
    if not args.parent_dir or not args.audit_file:parser.error('admission requires --parent-dir and --audit-file')
    if root.exists():parser.error('never overwrite an existing import/session')
    original=flow.read(args.parent_dir.resolve()/'plan.json')['body']['origin']
    protected=[args.parent_dir.resolve(),args.audit_file.resolve().parent]
    protected += [Path(original[name]).resolve() for name in ('legacy_directory','qualification_directory','pause_directory') if name in original]
    if any(root.is_relative_to(path) or path.is_relative_to(root) for path in protected):
        parser.error('new session cannot overlap parent, audit or original evidence')
    parent,payload,runtime=prepare(args.parent_dir,args.audit_file)
    if root.is_relative_to(parent.root) or parent.root.is_relative_to(root):parser.error('parent and new session must be separate')
    frozen=recovery.plan(runtime['source_commit'],runtime,payload)
    if args.import_data:
        store=recovery.import_session(root,frozen,parent)
        print(cli.protocol.canonical(store.summary()))
    else:print(cli.protocol.canonical(dict(policy=recovery.POLICY,admitted=True,imported=False,physical_dispatch_performed=False)))
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
