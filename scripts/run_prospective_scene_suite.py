#!/usr/bin/env python3
"""Prospective fixed/obstacle suites with fresh inputs and task-boundary resume."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys
import uuid
import re

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
import run_resumable_random_regression as runner
from panda_manipulation import prospective_scene_regression as protocol,resumable_experiment as flow,execution_profiles as profiles
from panda_manipulation import qualification_package_inventory as packages

POLICY='prospective_fixed_obstacle_session_v1'


def plan(commit,family,mode,run_id,runtime,*,qualification=None,directory=None):
    return session_plan(commit,family,mode,run_id,runtime,protocol.plan(commit,family,mode,run_id),
                        qualification=qualification,directory=directory)


def session_plan(commit,family,mode,run_id,runtime,acquisition,*,qualification=None,directory=None,policy=POLICY):
    if runtime.get('source_commit')!=commit or runtime.get('dirty')!='':raise ValueError('clean matching source/runtime required')
    if mode=='qualification' and qualification is not None:raise ValueError('qualification cannot borrow prior inputs')
    if mode=='cohort' and (not isinstance(qualification,dict)
            or set(qualification)!={'directory','plan_id','head_event_id'}
            or not isinstance(qualification['directory'],str) or not qualification['directory'].strip()
            or any(not isinstance(qualification[key],str) or not re.fullmatch('[0-9a-f]{64}',qualification[key])
                   for key in ('plan_id','head_event_id'))):
        raise ValueError('cohort requires a frozen independently replayed qualification reference')
    body=acquisition['body']
    if (body['source_commit'],body['family'],body['mode'],body['run_id'])!=(commit,family,mode,run_id):
        raise ValueError('acquisition plan identity differs from its session')
    return protocol.envelope(dict(policy=policy,spec=dict(flow.SPEC,policy=policy),acquisition_plan=acquisition,
        source_commit=commit,runtime=deepcopy(runtime),execution_profile=profiles.FULL_RESET,qualification=deepcopy(qualification),
        qualification_required=mode=='cohort',directory=directory,old_protocols_unchanged=True,stable_acceptance_completed=False),'plan_id')


def validate_plan(value):
    body=value['body'];base=body['acquisition_plan']['body']
    expected=plan(body['source_commit'],base['family'],base['mode'],base['run_id'],body['runtime'],
        qualification=body['qualification'],directory=body['directory'])
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('prospective session source/profile/limits changed')


class Session(flow.Session):
    policy=POLICY
    validate=staticmethod(validate_plan)
    cohort_protocol=protocol
    gate_key='prospective_suite_limits_met'

    def summary(self):
        value=super().summary();passed=value.pop('resumable_v2_gate_passed')
        value.update(policy=POLICY,prospective_suite_limits_met=passed,resumable_v2_gate_passed=False,
            old_v1_gate_awarded=False,stable_acceptance_completed=False)
        for row in value['backends'].values():
            row['gate']={'PASS_V2':'PASS_SCENE','DEVELOPMENT_PASS_V2':'DEVELOPMENT_PASS_SCENE'}.get(row['gate'],row['gate'])
        return value


class Adapter:
    def __init__(self,store):
        self.store=store
        self.completed_gate='DEVELOPMENT_PASS_SCENE' if store.base['body']['mode']=='qualification' else 'PASS_SCENE'

    def current_identity(self,store,signals=None):return runner.current_identity(store,signals)

    def command(self,store,group,row,output):return runner.command(store,group,row,output)

    def grade(self,store,group,row,output,code):
        if group=='sources':
            return runner.old.grade_source_capture(output,row,store.plan['body']['source_commit'],store.plan['body']['runtime'],
                acquisition_plan=store.base,return_code=code,acquisition_protocol=protocol)
        return runner.grade(store,group,row,output,code)

    def sidecars(self,*args):return ()

    def qualification_reference(self,path,commit,runtime,profile):
        return qualification_reference(path,commit,runtime,profile,self.store.base['body']['family'])


def qualification_reference(path,commit,runtime,profile,family,*,session_type=None,adapter_type=None):
    qualified=(session_type or Session)(path);body=qualified.plan['body']
    if (qualified.state!='COMPLETED' or qualified.base['body']['mode']!='qualification'
            or qualified.base['body']['family']!=family
            or body['source_commit']!=commit or profile!=profiles.FULL_RESET
            or protocol.canonical(body['runtime'])!=protocol.canonical(runtime)):
        raise ValueError('same-source/family/profile/runtime completed qualification required')
    packages.verify(body['runtime'])
    qualified.verify_evidence();runner.verify_inputs(qualified)
    reader=(adapter_type or Adapter)(qualified)
    for group in ('sources','tasks'):
        for row in qualified.rows[group]:
            if row['status']!='RECORDED':raise ValueError('qualification has unfinished positions')
            actual=reader.grade(qualified,group,row,qualified.root/row['attempts'][-1]['directory'],row['collector_return_code'])
            if not actual['passed'] or protocol.canonical(actual)!=protocol.canonical(row['verdict']):
                raise ValueError('prospective qualification replay changed or failed')
    packages.verify(body['runtime'])
    return dict(directory=str(qualified.root),plan_id=qualified.plan['plan_id'],head_event_id=qualified.summary()['head_event_id'])


def main(argv=None,*,session_type=None,adapter_type=None,make_plan=None,qualify=None,runtime_identity=None,
         families=protocol.FAMILIES):
    session_type=session_type or Session;adapter_type=adapter_type or Adapter
    make_plan=make_plan or plan;qualify=qualify or qualification_reference
    runtime_identity=runtime_identity or runner.old.runtime_identity
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--family',choices=families);parser.add_argument('--mode',choices=('qualification','cohort'))
    parser.add_argument('--qualification-dir',type=Path);parser.add_argument('--execute',action='store_true')
    parser.add_argument('--resume',action='store_true');parser.add_argument('--acknowledge-interruption')
    controls=parser.add_mutually_exclusive_group()
    controls.add_argument('--pause',action='store_true');controls.add_argument('--pause-now',action='store_true');controls.add_argument('--status',action='store_true')
    parser.add_argument('--reason',default='user prospective-suite pause')
    args=parser.parse_args(argv);root=args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs'):parser.error('new ignored run directory required')
    if args.acknowledge_interruption and not (args.resume and args.execute):parser.error('acknowledgement requires resume execution')
    if args.resume or args.pause or args.pause_now or args.status:
        if args.family or args.mode or args.qualification_dir:parser.error('frozen family/mode/qualification cannot change')
        if (args.pause or args.pause_now or args.status) and (args.execute or args.resume):parser.error('control/status never dispatches')
        store=session_type(root)
        if args.pause or args.pause_now:store.request_pause('cancel' if args.pause_now else 'boundary',args.reason)
        if not args.execute:
            print(protocol.canonical(dict(store.summary(),writer_active=store.writer_active())));return 0
    else:
        if root.exists():parser.error('existing session requires explicit resume; never overwrite')
        if args.family is None:parser.error('--family required for a new prospective declaration')
        mode=args.mode or 'qualification'
        if mode=='qualification' and args.qualification_dir:parser.error('qualification takes no reused readiness input')
        runtime=runtime_identity()
        if runtime['dirty']:parser.error('commit source before declaring a suite')
        reference=None
        if mode=='cohort':
            if args.qualification_dir is None:parser.error('cohort requires --qualification-dir')
            reference=qualify(args.qualification_dir,runtime['source_commit'],runtime,profiles.FULL_RESET,args.family)
        store=session_type.create(root,make_plan(runtime['source_commit'],args.family,mode,uuid.uuid4().hex,runtime,qualification=reference))
    if not args.execute:
        store.verify_evidence();print(protocol.canonical(store.summary()));return 0
    result=runner.run(store,resume=args.resume,acknowledge=args.acknowledge_interruption,adapter=adapter_type(store))
    print(protocol.canonical(store.summary()));return result


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
