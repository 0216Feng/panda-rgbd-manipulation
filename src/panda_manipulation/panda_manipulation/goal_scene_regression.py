"""A separately named placement-goal protocol over unchanged scene schedules/limits."""
from copy import deepcopy
from . import prospective_scene_regression as parent
from . import object_placement_goal

POLICY='explicit_goal_scene_source_v1'
SOURCE_BINDING_POLICY='explicit_goal_rgbd_acquisition_v1'
PLACEMENT_XY=(.50,-.30)
SOURCE_FILES=parent.SOURCE_FILES
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,family,mode='qualification',run_id='0'*32):
    base=parent.plan(commit,family,mode,run_id)
    return envelope(dict(base['body'],policy=POLICY,parent_plan=base,placement_goal_xy=list(PLACEMENT_XY),
        object_goal=dict(policy=object_placement_goal.POLICY,frame_id='panda_link0',center=object_placement_goal.center(PLACEMENT_XY),
            orientation_xyzw=[0.,0.,0.,1.],settled_goal_rule='table top plus object half height, transformed into world'),
        goal_scope='new endpoint contract; not the original fixed/obstacle gate'),'plan_id')


def initial_journal(frozen):
    b=frozen['body'];expected=plan(b['source_commit'],b['family'],b['mode'],b['run_id'])
    if canonical(frozen)!=canonical(expected):raise ValueError('explicit goal plan changed')
    value=parent.initial_journal(b['parent_plan']);value.update(policy=POLICY,plan_id=frozen['plan_id'])
    return value


def _project(frozen,journal):
    value=deepcopy(journal);value.update(policy=parent.POLICY,plan_id=frozen['body']['parent_plan']['plan_id'])
    return value


def validate_journal(frozen,journal):
    initial_journal(frozen)
    if journal['policy']!=POLICY or journal['plan_id']!=frozen['plan_id']:raise ValueError('explicit goal journal identity differs')
    parent.validate_journal(frozen['body']['parent_plan'],_project(frozen,journal))


def source_capture_binding(frozen,scene_id):
    initial_journal(frozen)
    value=parent.source_capture_binding(frozen['body']['parent_plan'],scene_id)
    value.update(policy=SOURCE_BINDING_POLICY,plan_id=frozen['plan_id'],placement_goal_xy=list(PLACEMENT_XY))
    return value


def validate_binding(binding,source,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,source['scene_id'])):
        raise ValueError('explicit goal source purpose/goal binding differs')
    projected=deepcopy(binding)
    projected['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_plan'],source['scene_id'])
    parent.validate_binding(projected,source,commit,sensor,frozen['body']['parent_plan'])


def make_corpus(frozen,journal,runtime):
    validate_journal(frozen,journal);projected=_project(frozen,journal)
    for row in projected['sources']:
        if row['status']!='RECORDED' or not row['verdict']['passed']:raise ValueError('all explicit-goal sources must pass')
        value=row['verdict']['input_binding']
        validate_binding(value,row,journal['source_commit'],runtime['selected_sensor_runtime'],frozen)
        value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_plan'],row['scene_id'])
    checked=parent.make_corpus(frozen['body']['parent_plan'],projected,runtime)
    return envelope(dict(checked['body'],policy=POLICY,plan_id=frozen['plan_id'],placement_goal_xy=list(PLACEMENT_XY),
        inputs=[deepcopy(row['verdict']['input_binding']) for row in journal['sources']]),'corpus_id')


def summary(frozen,journal):
    validate_journal(frozen,journal)
    value=parent.summary(frozen['body']['parent_plan'],_project(frozen,journal))
    value.update(policy=POLICY,plan_id=frozen['plan_id'],placement_goal_xy=list(PLACEMENT_XY))
    return value
