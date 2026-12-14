#!/usr/bin/env python3
"""Preregistered resumable three-source/three-task Native refresh diagnostic."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys
import uuid
import run_explicit_goal_suite as base
from panda_manipulation import native_refresh_diagnostic as protocol,resumable_experiment as flow
from panda_manipulation import execution_profiles as profiles

ROOT=Path(__file__).resolve().parents[1]
POLICY='native_refresh_diagnostic_session_v1'


def plan(commit,run_id,runtime,directory=None):
    if runtime.get('source_commit')!=commit or runtime.get('dirty')!='':raise ValueError('clean diagnostic source required')
    return protocol.envelope(dict(policy=POLICY,spec=dict(flow.SPEC,policy=POLICY),source_commit=commit,
        acquisition_plan=protocol.plan(commit,run_id),runtime=deepcopy(runtime),execution_profile=profiles.FULL_RESET,
        qualification=None,qualification_required=False,directory=directory,stable_acceptance_completed=False),'plan_id')


def validate(value):
    b=value['body'];expected=plan(b['source_commit'],b['acquisition_plan']['body']['run_id'],b['runtime'],b['directory'])
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('diagnostic session changed')


class Session(flow.Session):
    policy=POLICY
    validate=staticmethod(validate)
    cohort_protocol=protocol

    def summary(self):
        value=super().summary();value.update(policy=POLICY,diagnostic_complete=self.state=='COMPLETED',qualification_input_allowed=False)
        return value


class Adapter(base.Adapter):
    def __init__(self,store):
        self.store=store;self.completed_gate='REFRESH_DIAGNOSTIC_VERIFIED'

    def command(self,store,group,row,output):
        command=super().command(store,group,row,output)
        return command+(['--native-calibration-refresh-policy',protocol.REFRESH] if group=='tasks' else [])

    def grade(self,store,group,row,output,code,*,calibration_stress_profile=None):
        reader=base.base.runner.old
        if group=='sources':
            return reader.grade_source_capture(output,row,store.plan['body']['source_commit'],store.plan['body']['runtime'],
                acquisition_plan=store.base,return_code=code,acquisition_protocol=store.cohort_protocol)
        source=base.base.runner.source_dir(store,row['scene_id'])
        binding=next(v for v in store.corpus['body']['inputs'] if v['scene_id']==row['scene_id'])
        value=reader.reader.grade_capture(output,'native',store.plan['body']['source_commit'],reader.load_snapshot(source/'snapshot.json'),
            return_code=code,expected_runtime=store.plan['body']['runtime'],scene_context=binding['context'],
            execution_profile=profiles.FULL_RESET,placement_goal_xy=list(protocol.parent.PLACEMENT_XY),allow_native_refresh=True,
            calibration_stress_profile=calibration_stress_profile)
        try:
            task=flow.read(output/'result.json').get('native_result')
            count=task.get('native_calibration_refresh_count') if isinstance(task,dict) else None
        except (OSError,ValueError,TypeError):count=None
        if type(count) is not int or not 0<=count<=1:
            value.update(passed=False,integrity_verified=False,native_refresh_raw_count_repr=repr(count)[:120])
            value['errors'].append('diagnostic refresh count malformed or missing');count=None
        value.update(native_refresh_count=count,refresh_branch_verified=value['passed'] and count==1)
        return value


def main(argv=None,*,session_type=None,adapter_type=None,make_plan=None):
    session_type=session_type or Session;adapter_type=adapter_type or Adapter;make_plan=make_plan or plan
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True);parser.add_argument('--execute',action='store_true')
    parser.add_argument('--resume',action='store_true');parser.add_argument('--acknowledge-interruption')
    controls=parser.add_mutually_exclusive_group()
    for name in ('pause','pause-now','status'):controls.add_argument('--'+name,action='store_true')
    parser.add_argument('--reason',default='user diagnostic pause');args=parser.parse_args(argv)
    root=args.output_dir.resolve()
    if not root.is_relative_to(ROOT/'artifacts/runs'):parser.error('ignored run directory required')
    if args.acknowledge_interruption and not (args.resume and args.execute):parser.error('acknowledgement requires resume execution')
    if args.pause or args.pause_now or args.status:
        if args.execute or args.resume:parser.error('controls do not dispatch')
        store=session_type(root)
        if args.pause or args.pause_now:store.request_pause('cancel' if args.pause_now else 'boundary',args.reason)
        print(protocol.canonical(dict(store.summary(),writer_active=store.writer_active())));return 0
    if args.resume:store=session_type(root)
    else:
        if root.exists():parser.error('existing session requires resume; never overwrite')
        runtime=base.base.runner.old.runtime_identity()
        store=session_type.create(root,make_plan(runtime['source_commit'],uuid.uuid4().hex,runtime))
    if not args.execute:store.verify_evidence();print(protocol.canonical(store.summary()));return 0
    code=base.base.runner.run(store,resume=args.resume,acknowledge=args.acknowledge_interruption,adapter=adapter_type(store))
    print(protocol.canonical(store.summary()));return code


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
