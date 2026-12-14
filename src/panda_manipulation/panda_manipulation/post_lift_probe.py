"""New source purpose for one explicitly refreshed private-loaded diagnostic."""
from copy import deepcopy
from . import private_loaded_probe as parent
from .post_lift_refresh import POLICY as REFRESH, SPEC

POLICY='python_post_lift_refresh_source_v1'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_loaded_plan=original,post_lift_refresh_policy=REFRESH,
        post_lift_refresh_spec=deepcopy(SPEC),qualification_input_allowed=False)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('post-lift source declaration changed')
    return dict(parent.source_capture_binding(body['parent_loaded_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],post_lift_refresh_policy=REFRESH,post_lift_refresh_spec=deepcopy(SPEC))


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('post-lift source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_loaded_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_loaded_plan'])
