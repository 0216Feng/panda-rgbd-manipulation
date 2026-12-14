"""Separate fresh-source purpose for an explicitly non-manipulating endpoint survey."""
from copy import deepcopy
from . import private_loaded_probe as parent
from .endpoint_survey import POLICY as SURVEY,SPEC

POLICY='python_endpoint_survey_source_v1'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_loaded_plan=original,endpoint_survey_policy=SURVEY,
        endpoint_survey_spec=deepcopy(SPEC),manipulation_action_forbidden=True,qualification_input_allowed=False)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('endpoint survey source declaration changed')
    return dict(parent.source_capture_binding(body['parent_loaded_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],endpoint_survey_policy=SURVEY,endpoint_survey_spec=deepcopy(SPEC),
        manipulation_action_forbidden=True)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('endpoint survey source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_loaded_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_loaded_plan'])
