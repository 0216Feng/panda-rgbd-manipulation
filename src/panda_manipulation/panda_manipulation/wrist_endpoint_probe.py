"""Distinct fresh-source purpose for unchanged-goal wrist-seeded endpoint observations."""
from copy import deepcopy
from . import endpoint_survey_probe as parent
from .endpoint_survey import WRIST_POLICY,contract
from .wrist_seed import POLICY as WRIST_SEED,SPEC as WRIST_SPEC

POLICY='python_wrist_endpoint_source_v2'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_original_survey_plan=original,endpoint_survey_policy=WRIST_POLICY,
        endpoint_survey_spec=contract(WRIST_POLICY),wrist_seed_policy=WRIST_SEED,wrist_seed_spec=deepcopy(WRIST_SPEC))
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('wrist endpoint source declaration differs')
    return dict(parent.source_capture_binding(body['parent_original_survey_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],endpoint_survey_policy=WRIST_POLICY,endpoint_survey_spec=contract(WRIST_POLICY),
        wrist_seed_policy=WRIST_SEED,wrist_seed_spec=deepcopy(WRIST_SPEC))


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('wrist endpoint source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_original_survey_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_original_survey_plan'])
