"""Fresh source purpose for original contact-normal-aligned endpoint observations."""
from copy import deepcopy
from . import endpoint_survey_probe as parent
from .endpoint_survey import CONTACT_POLICY,contract

POLICY='python_contact_face_endpoint_source_v4'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_original_survey_plan=original,endpoint_survey_policy=CONTACT_POLICY,
        endpoint_survey_spec=contract(CONTACT_POLICY),tool_down_required=False,conditioned_wrist_seed=False)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('contact-face endpoint source declaration differs')
    return dict(parent.source_capture_binding(body['parent_original_survey_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],endpoint_survey_policy=CONTACT_POLICY,endpoint_survey_spec=contract(CONTACT_POLICY),
        tool_down_required=False,conditioned_wrist_seed=False)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('contact-face endpoint source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_original_survey_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_original_survey_plan'])
