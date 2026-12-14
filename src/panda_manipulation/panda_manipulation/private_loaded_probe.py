"""One fresh source/task for combined private approach and loaded branch diagnosis."""
from copy import deepcopy
from . import open_reverse_probe as parent
from .private_loaded_reverse import POLICY as PLACEMENT

POLICY='python_private_loaded_source_v1'
canonical=parent.canonical
envelope=parent.envelope


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_approach_plan=original,placement_policy=PLACEMENT,
                use_cartesian_pre_place_transfer=False,qualification_input_allowed=False)
    return envelope(body,'plan_id')


def source_capture_binding(frozen,scene_id):
    b=frozen['body']
    if canonical(frozen)!=canonical(plan(b['source_commit'],b['run_id'])):
        raise ValueError('private loaded source declaration changed')
    return dict(parent.source_capture_binding(b['parent_approach_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],placement_policy=PLACEMENT)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('private loaded source purpose differs')
    value=deepcopy(binding)
    value['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_approach_plan'],row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,frozen['body']['parent_approach_plan'])
