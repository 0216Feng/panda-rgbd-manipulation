"""Single new center-barrier Python source/task diagnostic, not qualification."""
from copy import deepcopy
from . import goal_scene_regression as parent
from .open_reverse_branch import POLICY as REVERSE

POLICY='python_open_reverse_source_v1'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,'obstacle','qualification',run_id)
    source=deepcopy(original['body']['sources'][0])
    task=next(deepcopy(r) for r in original['body']['tasks'] if r['scene_id']==source['scene_id'] and r['backend']=='python')
    return envelope(dict(policy=POLICY,source_commit=commit,run_id=run_id,parent_plan=original,
        sources=[source],tasks=[task],planning_policy=REVERSE,qualification_input_allowed=False,
        new_physical_task_count=1,replacements_allowed=False),'plan_id')


def source_capture_binding(frozen,scene_id):
    b=frozen['body']
    if canonical(frozen)!=canonical(plan(b['source_commit'],b['run_id'])) or scene_id!=b['sources'][0]['scene_id']:
        raise ValueError('open reverse probe source declaration changed')
    return dict(parent.source_capture_binding(b['parent_plan'],scene_id),policy=POLICY,plan_id=frozen['plan_id'],
        mode='diagnostic',qualification_input_allowed=False,planning_policy=REVERSE)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('open reverse probe source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_plan'])
