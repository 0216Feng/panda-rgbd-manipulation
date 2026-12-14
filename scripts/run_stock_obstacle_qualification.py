#!/usr/bin/env python3
"""Six new-purpose physical qualification tasks. Does not accept or replace prior development runs."""
from copy import deepcopy
import sys
import run_explicit_goal_suite as goal
from panda_manipulation import stock_obstacle_qualification as protocol

POLICY='centered_stock_obstacle_session_v1'


def plan(commit,family,mode,run_id,runtime,*,qualification=None,directory=None,registry=protocol,session_policy=POLICY):
    body=deepcopy(goal.plan(commit,family,mode,run_id,runtime,qualification=qualification,directory=directory)['body'])
    body.update(policy=session_policy,acquisition_plan=registry.plan(commit,family,mode,run_id))
    body['spec']['policy']=session_policy
    return protocol.envelope(body,'plan_id')


def validate(value,*,registry=protocol,session_policy=POLICY):
    b=value['body'];p=b['acquisition_plan']['body']
    expected=plan(b['source_commit'],p['family'],p['mode'],p['run_id'],b['runtime'],qualification=b['qualification'],directory=b['directory'],
                  registry=registry,session_policy=session_policy)
    if protocol.canonical(value)!=protocol.canonical(expected):raise ValueError('centered session changed')


class Session(goal.base.Session):
    policy=POLICY
    cohort_protocol=protocol
    validate=staticmethod(validate)

    def summary(self):
        value=super().summary()
        value['policy']=self.policy
        value['centered_qualification_passed']=(self.state=='COMPLETED' and value['recorded_tasks']==6 and
            all(b['gate']=='DEVELOPMENT_PASS_SCENE' for b in value['backends'].values()))
        return value


class Adapter(goal.base.Adapter):
    def command(self,store,group,row,output):
        cmd=super().command(store,group,row,output)
        if group=='sources':return cmd
        return store.cohort_protocol.task_command(cmd+['--placement-goal-xy',*map(str,protocol.parent.PLACEMENT_XY)],row['backend'])

    def grade(self,store,group,row,output,code):
        b=store.plan['body'];reader=goal.base.runner.old
        if group=='sources':
            return reader.grade_source_capture(output,row,b['source_commit'],b['runtime'],acquisition_plan=store.base,
                return_code=code,acquisition_protocol=store.cohort_protocol)
        source=goal.base.runner.source_dir(store,row['scene_id'])
        binding,=[i for i in store.corpus['body']['inputs'] if i['scene_id']==row['scene_id']]
        value=reader.reader.grade_capture(output,row['backend'],b['source_commit'],reader.load_snapshot(source/'snapshot.json'),
            return_code=code,expected_runtime=b['runtime'],scene_context=binding['context'],execution_profile=b['execution_profile'],
            placement_goal_xy=list(protocol.parent.PLACEMENT_XY),stock_qualification=(store.base,binding))
        # Only the second declared slot owns the paired check, including on later read-only replay.
        first,second=[v for v in store.rows['tasks'] if v['scene_id']==row['scene_id']]
        if row['case_id']==second['case_id'] and first['verdict']['passed'] and value['passed']:
            from panda_manipulation.start_scene_admission import paired_admission_errors
            def task(directory,backend):
                return reader.reader.read(directory/'result.json')['native_result' if backend=='native' else 'pipeline_result']
            peer=task(store.root/first['attempts'][-1]['directory'],first['backend']);current=task(output,row['backend'])
            errors=paired_admission_errors(peer['start_scene_admission'],current['start_scene_admission'])
            if errors:value.update(passed=False,integrity_verified=False,errors=value['errors']+errors)
        return value


if __name__=='__main__':
    try:raise SystemExit(goal.base.main(session_type=Session,adapter_type=Adapter,make_plan=plan))
    except (OSError,ValueError,KeyError,TypeError) as exc:
        print('REFUSED: '+str(exc),file=sys.stderr);raise SystemExit(2)
