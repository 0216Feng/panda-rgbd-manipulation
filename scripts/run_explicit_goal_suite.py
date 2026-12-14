#!/usr/bin/env python3
"""Separate explicit-goal suite; old protocols never acquire a new goal implicitly."""
from copy import deepcopy
import sys
import run_prospective_scene_suite as base
from panda_manipulation import goal_scene_regression as protocol

POLICY='explicit_goal_scene_session_v1'


def plan(commit,family,mode,run_id,runtime,*,qualification=None,directory=None):
    body=deepcopy(base.plan(commit,family,mode,run_id,runtime,qualification=qualification,directory=directory)['body'])
    body.update(policy=POLICY,acquisition_plan=protocol.plan(commit,family,mode,run_id))
    body['spec']['policy']=POLICY
    return protocol.envelope(body,'plan_id')


def validate(value):
    b=value['body'];p=b['acquisition_plan']['body']
    expected=plan(b['source_commit'],p['family'],p['mode'],p['run_id'],b['runtime'],qualification=b['qualification'],directory=b['directory'])
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('explicit goal session changed')


class Session(base.Session):
    policy=POLICY
    validate=staticmethod(validate)
    cohort_protocol=protocol

    def summary(self):
        value=super().summary();value['policy']=POLICY
        value['explicit_goal_suite_limits_met']=value['prospective_suite_limits_met']
        value['prospective_suite_limits_met']=False
        for row in value['backends'].values():
            row['gate']={'PASS_SCENE':'PASS_GOAL','DEVELOPMENT_PASS_SCENE':'DEVELOPMENT_PASS_GOAL'}.get(row['gate'],row['gate'])
        return value


class Adapter(base.Adapter):
    def __init__(self,store):
        super().__init__(store)
        self.completed_gate='DEVELOPMENT_PASS_GOAL' if store.base['body']['mode']=='qualification' else 'PASS_GOAL'

    def command(self,store,group,row,output):
        command=super().command(store,group,row,output)
        return command+(['--placement-goal-xy',*(str(v) for v in protocol.PLACEMENT_XY)] if group=='tasks' else [])

    def grade(self,store,group,row,output,code):
        if group=='sources':
            return base.runner.old.grade_source_capture(output,row,store.plan['body']['source_commit'],store.plan['body']['runtime'],
                acquisition_plan=store.base,return_code=code,acquisition_protocol=protocol)
        source=base.runner.source_dir(store,row['scene_id'])
        binding=next(v for v in store.corpus['body']['inputs'] if v['scene_id']==row['scene_id'])
        return base.runner.old.reader.grade_capture(output,row['backend'],store.plan['body']['source_commit'],
            base.runner.old.load_snapshot(source/'snapshot.json'),return_code=code,expected_runtime=store.plan['body']['runtime'],
            scene_context=binding['context'],execution_profile=store.plan['body']['execution_profile'],placement_goal_xy=list(protocol.PLACEMENT_XY))

    def qualification_reference(self,path,commit,runtime,profile):
        return qualification_reference(path,commit,runtime,profile,self.store.base['body']['family'])


def qualification_reference(path,commit,runtime,profile,family):
    return base.qualification_reference(path,commit,runtime,profile,family,session_type=Session,adapter_type=Adapter)


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if args[:1] in (['center-candidate'],['obstacle-candidate']):
        from run_center_candidate import main as candidate_main
        return candidate_main(args[1:],select_scene=args[0]=='obstacle-candidate')
    return base.main(argv,session_type=Session,adapter_type=Adapter,make_plan=plan,qualify=qualification_reference)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
