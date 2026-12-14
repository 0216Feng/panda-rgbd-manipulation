"""Separate fresh source/task purpose for gravity-aligned private conditioning."""
from copy import deepcopy
from . import private_loaded_probe as parent
from .upright_grasp import POLICY as GRASP, SPEC

POLICY='python_upright_grasp_source_v1'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_loaded_plan=original,upright_grasp_policy=GRASP,
        upright_grasp_spec=deepcopy(SPEC),post_lift_refresh_policy='none',qualification_input_allowed=False)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('upright grasp source declaration changed')
    return dict(parent.source_capture_binding(body['parent_loaded_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],upright_grasp_policy=GRASP,upright_grasp_spec=deepcopy(SPEC),post_lift_refresh_policy='none')


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('upright grasp source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_loaded_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_loaded_plan'])
