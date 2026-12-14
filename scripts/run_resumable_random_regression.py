#!/usr/bin/env python3
"""Versioned resumable random experiments. No ROS dispatch without --execute."""
import argparse
from copy import deepcopy
from pathlib import Path
import signal
import subprocess
import sys
import uuid

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
import run_random_regression as old
from panda_manipulation import resumable_experiment as session, random_regression as protocol
from panda_manipulation import regression_scene as scene, execution_profiles as profiles
from panda_manipulation import qualification_package_inventory as packages
from panda_manipulation.experiment_process import PauseSignals,run_collector,owned_processes,visibility_proof,ownership_scope


def source_dir(store,scene_id):
    row=store.row('sources',scene_id)
    if row['status']!='RECORDED' or row['verdict']['passed'] is not True:
        raise ValueError('source is not a completed successful acquisition')
    return store.root/row['attempts'][-1]['directory']


def verify_inputs(store):
    if store.corpus is None:
        raise ValueError('task inputs are not frozen')
    for binding in store.corpus['body']['inputs']:
        base=source_dir(store,binding['scene_id'])
        if old.file_hashes(base)!=binding['files_sha256']:
            raise ValueError('frozen input bytes changed')
        snapshot=old.load_snapshot(base/'snapshot.json')
        expected=scene.capture_context(binding['scene_id'],snapshot,old.reader.WORLD.read_bytes(),
            store.plan['body']['runtime']['selected_sensor_runtime'],
            **scene.world_options(store.plan['body']['runtime']))
        if protocol.canonical(expected)!=protocol.canonical(binding['context']):
            raise ValueError('frozen input context changed')


def grade(store,group,row,output,code):
    body=store.plan['body'];commit=body['source_commit'];runtime=body['runtime']
    if group=='sources':
        return old.grade_source_capture(output,row,commit,runtime,acquisition_plan=store.base,return_code=code)
    source=source_dir(store,row['scene_id']);snapshot=old.load_snapshot(source/'snapshot.json')
    binding=next(b for b in store.corpus['body']['inputs'] if b['scene_id']==row['scene_id'])
    return old.reader.grade_capture(output,row['backend'],commit,snapshot,return_code=code,
        expected_runtime=runtime,scene_context=binding['context'],execution_profile=body['execution_profile'])


def qualification_reference(path,commit,runtime,execution_profile):
    qualified=session.Session(path)
    if (qualified.plan['body']['source_commit']!=commit or qualified.state!='COMPLETED'
            or qualified.base['body']['mode']!='qualification'
            or qualified.plan['body']['execution_profile']!=execution_profile
            or protocol.canonical(qualified.plan['body']['runtime'])!=protocol.canonical(runtime)):
        raise ValueError('same-source completed v2 qualification required')
    qualified.verify_evidence();verify_inputs(qualified)
    for group in ('sources','tasks'):
        for row in qualified.rows[group]:
            if row['status']!='RECORDED':
                raise ValueError('qualification has unfinished slots')
            attempt=row['attempts'][-1]
            verdict=grade(qualified,group,row,qualified.root/attempt['directory'],row['collector_return_code'])
            if protocol.canonical(verdict)!=protocol.canonical(row['verdict']) or not verdict['passed']:
                raise ValueError('qualification replay failed or changed')
    return dict(directory=str(qualified.root),plan_id=qualified.plan['plan_id'],
        head_event_id=qualified.summary()['head_event_id'])


def command(store,group,row,output):
    runtime=store.plan['body']['runtime']
    world=scene.world_args(runtime)
    if group=='sources':
        from capture_controlled_rgbd_snapshot import SOURCE_EXIT_OPTION, source_exit_contract
        contract=source_exit_contract(runtime)
        ordered=[SOURCE_EXIT_OPTION,contract['policy']] if contract else []
        return [sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(output),
            '--regression-scene',row['scene_id'],'--sensor-implementation','serialized','--sensor-binding','absolute_sdf',
            '--acquisition-plan-file',str(store.root/'acquisition_plan.json')]+world+ordered
    source=source_dir(store,row['scene_id'])
    return profiles.command(scene.command(row['backend'],row['scene_id'],output,source/'snapshot.json',sys.executable),
        row['backend'],store.plan['body']['execution_profile'])+world


def metadata_call(store,label,action,signals=None):
    try:return action()
    except subprocess.CalledProcessError as error:
        if signals is None or not signals.mode or error.returncode not in (-signal.SIGINT,-signal.SIGTERM):raise
        store.append('METADATA_RECHECK',dict(label=label,retry=1,
            reason='read-only metadata subprocess interrupted by supervisor pause'))
        return action()


def current_identity(store,signals=None,*,runtime_identity=None):
    runtime=metadata_call(store,'source/runtime identity',runtime_identity or old.runtime_identity,signals)
    sealed=store.plan['body']['runtime']
    packages.require_match(sealed,runtime)
    if protocol.canonical(runtime)!=protocol.canonical(sealed):
        raise ValueError('source/runtime changed; continuation refused')
    if store.corpus is not None:
        verify_inputs(store)
    return runtime


def run(store,*,resume=False,acknowledge=None,adapter=None):
    tag=store.plan['plan_id']
    with store.lease():
        previous=next((e['body']['value'].get('process_proof') for e in reversed(store.events)
                       if e['body']['kind']=='SEGMENT'),None)
        proof=visibility_proof(previous)
        with ownership_scope(proof),PauseSignals() as signals:
            return execute_locked(store,signals,proof,resume=resume,acknowledge=acknowledge,adapter=adapter)


def execute_locked(store,signals,proof,*,resume=False,acknowledge=None,adapter=None):
    tag=store.plan['plan_id']
    identify=adapter.current_identity if adapter else current_identity
    grade_one=adapter.grade if adapter else grade
    command_one=adapter.command if adapter else command
    qualify=adapter.qualification_reference if adapter else qualification_reference
    if owned_processes(tag):
        raise ValueError('owned descendants are still live; do not start a duplicate dispatcher')
    identify(store,signals);store.verify_evidence()
    if store.state=='RUNNING':
        if not acknowledge:
            raise ValueError('unclean dispatcher exit: explicit --acknowledge-interruption reason required')
        if store.active:
            group,slot=store.active;row=store.row(group,slot);attempt=row['attempts'][-1]
            output=store.root/attempt['directory']
            log=store.root/'runner_logs'/f"{group}-{slot}-{attempt['attempt']:03d}.log"
            supervision=store.root/'supervision'/f"{group}-{slot}-{attempt['attempt']:03d}.json"
            sidecars=tuple(p for p in (log,supervision) if p.exists())+(adapter.sidecars(store,group,row,output) if adapter else ())
            if (output/'result.json').exists():
                report=session.read(supervision) if supervision.exists() else None
                code=report['return_code'] if report else None
                value=grade_one(store,group,row,output,code)
                if not report or report['cleanup']['forced'] or report['cleanup']['remaining']:
                    value=dict(value,passed=False,integrity_verified=False,
                        errors=value.get('errors',[])+['collector exit/cleanup not durably proven before dispatcher crash'])
                # A known terminal failure must never become an interrupted retry.
                store.terminal('RECORDED',verdict=value,return_code=code,sidecars=sidecars)
                if (not value['integrity_verified'] or value.get('controller_failure')
                        or group=='sources' and not value['passed']):
                    store.append('HALTED',dict(reason='terminal evidence at crash recovery failed; no replacement'))
                    return 1
            else:
                store.terminal('USER_INTERRUPTED',reason=acknowledge,sidecars=sidecars)
        store.append('PAUSED',dict(reason='explicit crash recovery: '+acknowledge))
    if store.base['body']['mode']=='cohort':
        ref=store.plan['body']['qualification']
        if not ref or metadata_call(store,'qualification replay',lambda:qualify(
                ref['directory'],store.plan['body']['source_commit'],store.plan['body']['runtime'],
                store.plan['body']['execution_profile']),signals)!=ref:
            raise ValueError('v2 qualification binding changed or missing')
    segment=store.begin_segment(identify(store,signals),resume=resume,process_proof=proof)
    requested=None;seen=set();signal_recorded=False

    def pause():
        nonlocal requested,signal_recorded
        for mode in ('boundary','cancel'):
            path=segment/(mode+'.request.json')
            if path.exists() and path.name not in seen:
                value=session.read(path)
                if value['plan_id']!=tag or value['mode']!=mode or not isinstance(value['reason'],str) or not value['reason'].strip():
                    raise ValueError('pause request identity differs')
                store.append('PAUSE_REQUESTED',dict(value,request_file=path.relative_to(store.root).as_posix(),
                    request_sha256=session.digest(value)))
                seen.add(path.name)
                if requested is None or mode=='cancel':requested=value
        if signals.mode and not signal_recorded:
            value=dict(mode=signals.mode,reason=signals.reason)
            store.append('PAUSE_REQUESTED',value);signal_recorded=True
            if requested is None:requested=value
        return requested

    try:
        while True:
            if pause():
                store.append('PAUSED',dict(reason=requested['reason']))
                return 75
            identify(store,signals)
            if store.corpus is None and all(r['status']=='RECORDED' and r['verdict']['passed'] for r in store.rows['sources']):
                corpus=store.cohort_protocol.make_corpus(store.base,store.project(),store.plan['body']['runtime'])
                if (store.root/'corpus.json').exists():
                    if protocol.canonical(session.read(store.root/'corpus.json'))!=protocol.canonical(corpus):
                        raise ValueError('uncommitted corpus differs; recovery refused')
                else:session.atomic(store.root/'corpus.json',corpus)
                store.append('CORPUS',corpus)
            item=store.next_slot()
            if item is None:
                store.append('COMPLETED',{})
                summary=store.summary()
                expected=(adapter.completed_gate if adapter else
                    'DEVELOPMENT_PASS_V2' if store.base['body']['mode']=='qualification' else 'PASS_V2')
                return 0 if all(r['gate']==expected for r in summary['backends'].values()) else 1
            if pause():
                store.append('PAUSED',dict(reason=requested['reason']))
                return 75
            group,slot=item;row=store.row(group,slot)
            output=store.begin(group,slot);row=store.row(group,slot)
            attempt=row['attempts'][-1]['attempt']
            logs=store.root/'runner_logs';logs.mkdir(exist_ok=True)
            log=logs/f'{group}-{slot}-{attempt:03d}.log'
            print(f'Starting {group} {slot} attempt {attempt}',flush=True)
            result=run_collector(command_one(store,group,row,output),ROOT,output,log,tag,pause)
            supervision=store.root/'supervision'/f'{group}-{slot}-{attempt:03d}.json'
            session.atomic(supervision,result)
            identify(store,signals)
            sidecars=(log,supervision)+(adapter.sidecars(store,group,row,output) if adapter else ())
            if result['cancelled'] and not result['producer_result_present']:
                store.terminal('USER_INTERRUPTED',reason=requested['reason'],sidecars=sidecars)
            else:
                value=metadata_call(store,'completed attempt readback',lambda:grade_one(
                    store,group,row,output,result['return_code']),signals)
                if result['cleanup']['forced']:
                    value=dict(value,passed=False,integrity_verified=False,
                        errors=value.get('errors',[])+['supervisor forced cleanup; trial cannot pass'])
                runtime=store.plan['body']['runtime']
                if packages.KEY in runtime:
                    metadata_call(store,'settlement package inventory',lambda:packages.verify(runtime),signals)
                store.terminal('RECORDED',verdict=value,return_code=result['return_code'],sidecars=sidecars)
                if (not value['integrity_verified'] or value.get('controller_failure')
                        or group=='sources' and not value['passed']):
                    store.append('HALTED',dict(reason='source, integrity or controller gate failed; no retry'))
                    return 1
            if result['cleanup']['forced']:
                store.append('HALTED',dict(reason='forced cleanup observed; not normal pause or qualification'))
                return 1
    except Exception as error:
        if store.state=='RUNNING':store.append('HALTED',dict(reason=type(error).__name__+': '+str(error)))
        raise


def inspect_legacy(path):
    base=Path(path);frozen=old.reader.read(base/'plan.json');journal=old.reader.read(base/'journal.json')
    protocol.validate_journal(frozen,journal)
    value=protocol.summary(frozen,journal)
    return dict(policy='read_only_legacy_resume_audit_v1',source_commit=value['source_commit'],
        legacy_plan_id=value['plan_id'],recorded_tasks=value['recorded_tasks'],
        recorded_successes=sum(r['verdict']['passed'] for r in journal['tasks'] if r['status']=='RECORDED'),
        recorded_failures=sum(not r['verdict']['passed'] for r in journal['tasks'] if r['status']=='RECORDED'),
        interrupted_slots=[r['case_id'] for r in journal['tasks'] if r['status']=='RUNNING'],
        unrun_slots=[r['case_id'] for r in journal['tasks'] if r['status']=='UNRUN'],
        source_successes=value['source_successes'],dispatch_allowed=False,old_results_modified=False,
        process_liveness_checked=False,
        reason='Legacy v1 is immutable and not resumable. Import is not implicit qualification or a new complete cohort.')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path)
    parser.add_argument('--mode',choices=('qualification','cohort'))
    parser.add_argument('--execution-profile',choices=profiles.PROFILES)
    parser.add_argument('--qualification-dir',type=Path)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--resume',action='store_true')
    parser.add_argument('--acknowledge-interruption')
    controls=parser.add_mutually_exclusive_group()
    controls.add_argument('--pause',action='store_true')
    controls.add_argument('--pause-now',action='store_true')
    controls.add_argument('--status',action='store_true')
    controls.add_argument('--inspect-legacy',type=Path)
    parser.add_argument('--reason',default='user requested pause')
    args=parser.parse_args(argv)
    if args.acknowledge_interruption and (not args.resume or not args.execute):
        parser.error('interruption acknowledgement requires --resume --execute')
    if args.resume and (args.mode or args.execution_profile or args.qualification_dir):
        parser.error('resume uses the frozen mode/profile/qualification; changes require a new session')
    if args.inspect_legacy:
        if args.execute or args.resume:parser.error('legacy audit never dispatches or resumes')
        print(protocol.canonical(inspect_legacy(args.inspect_legacy)));return 0
    if args.output_dir is None:parser.error('--output-dir required')
    root=args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs'):parser.error('session must be inside ignored artifacts/runs')
    if args.pause or args.pause_now or args.status:
        if args.execute or args.resume:parser.error('control/status commands do not execute')
        store=session.Session(root)
        if args.pause or args.pause_now:store.request_pause('cancel' if args.pause_now else 'boundary',args.reason)
        value=store.summary();value['writer_active']=store.writer_active()
        print(protocol.canonical(value));return 0
    if args.resume:
        store=session.Session(root)
    else:
        if root.exists():parser.error('existing session requires explicit --resume; never overwrite')
        runtime=old.runtime_identity()
        if runtime.get('dirty'):parser.error('commit source before declaring a session')
        commit=runtime['source_commit']
        reference=qualification_reference(args.qualification_dir,commit,runtime,
            args.execution_profile or profiles.FULL_RESET) if args.qualification_dir else None
        store=session.Session.create(root,session.plan(commit,args.mode or 'qualification',uuid.uuid4().hex,runtime,
            execution_profile=args.execution_profile or profiles.FULL_RESET,qualification=reference))
    if not args.execute:
        store.verify_evidence();print(protocol.canonical(store.summary()));return 0
    code=run(store,resume=args.resume,acknowledge=args.acknowledge_interruption)
    print(protocol.canonical(store.summary()));return code


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
