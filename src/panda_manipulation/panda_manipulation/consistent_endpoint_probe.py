"""Fresh source purpose for the versioned read-only wrist-consistency neighborhood."""
from copy import deepcopy
from . import wrist_endpoint_probe as parent
from .endpoint_survey import CONSISTENT_POLICY,contract
from .ik_consistency import POLICY as CONSISTENCY,WINDOW

POLICY='python_consistent_wrist_endpoint_source_v3'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_wrist_survey_plan=original,endpoint_survey_policy=CONSISTENT_POLICY,
        endpoint_survey_spec=contract(CONSISTENT_POLICY),ik_consistency_policy=CONSISTENCY,
        guided_joint7_consistency_rad=WINDOW,seed0_consistency_rad=0.)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    body=frozen['body']
    if canonical(frozen)!=canonical(plan(body['source_commit'],body['run_id'])):
        raise ValueError('consistent wrist endpoint declaration differs')
    return dict(parent.source_capture_binding(body['parent_wrist_survey_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],endpoint_survey_policy=CONSISTENT_POLICY,endpoint_survey_spec=contract(CONSISTENT_POLICY),
        ik_consistency_policy=CONSISTENCY,guided_joint7_consistency_rad=WINDOW,seed0_consistency_rad=0.)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('consistent wrist endpoint source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_wrist_survey_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_wrist_survey_plan'])
