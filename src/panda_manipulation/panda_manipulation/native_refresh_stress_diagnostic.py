"""Three preregistered torque exposures, distinct from the natural-operation matrix."""
from copy import deepcopy
from . import native_refresh_diagnostic as parent,calibration_refresh_stress as stress
POLICY='native_refresh_controlled_stress_source_v1'
canonical=parent.canonical
envelope=parent.envelope
SOURCE_FILES=parent.SOURCE_FILES


def plan(commit,run_id):
    original=parent.plan(commit,run_id);body=deepcopy(original['body'])
    body.update(policy=POLICY,parent_diagnostic_plan=original,controlled_intervention=True,unmodified_operation=False)
    for row,profile in zip(body['tasks'],stress.PROFILES):row['stress_profile']=profile
    return envelope(body,'plan_id')


def _parent(frozen):
    b=frozen['body']
    if canonical(frozen)!=canonical(plan(b['source_commit'],b['run_id'])):raise ValueError('stress plan changed')
    return b['parent_diagnostic_plan']


def initial_journal(frozen):
    value=parent.initial_journal(_parent(frozen));value.update(policy=POLICY,plan_id=frozen['plan_id'])
    for row,task in zip(value['tasks'],frozen['body']['tasks']):row['stress_profile']=task['stress_profile']
    return value


def _project(frozen,journal):
    _parent(frozen)
    if journal['policy']!=POLICY or journal['plan_id']!=frozen['plan_id']:raise ValueError('stress journal differs')
    value=deepcopy(journal);value.update(policy=parent.POLICY,plan_id=_parent(frozen)['plan_id'])
    for row,task in zip(value['tasks'],frozen['body']['tasks']):
        if row.pop('stress_profile',None)!=task['stress_profile']:raise ValueError('stress task profile changed')
    return value


def source_capture_binding(frozen,scene_id):
    return dict(parent.source_capture_binding(_parent(frozen),scene_id),policy=POLICY,plan_id=frozen['plan_id'],
        controlled_intervention=True,unmodified_operation=False)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):raise ValueError('stress source purpose differs')
    value=deepcopy(binding);value['acquisition_binding']=parent.source_capture_binding(_parent(frozen),row['scene_id'])
    parent.validate_binding(value,row,commit,sensor,_parent(frozen))


def make_corpus(frozen,journal,runtime):
    value=_project(frozen,journal)
    for row in value['sources']:
        if row['status']!='RECORDED' or not row['verdict']['passed']:raise ValueError('stress sources incomplete')
        binding=row['verdict']['input_binding'];validate_binding(binding,row,journal['source_commit'],runtime['selected_sensor_runtime'],frozen)
        binding['acquisition_binding']=parent.source_capture_binding(_parent(frozen),row['scene_id'])
    checked=parent.make_corpus(_parent(frozen),value,runtime)
    return envelope(dict(checked['body'],policy=POLICY,plan_id=frozen['plan_id'],controlled_intervention=True,
        inputs=[deepcopy(r['verdict']['input_binding']) for r in journal['sources']]),'corpus_id')


def summary(frozen,journal):
    value=parent.summary(_parent(frozen),_project(frozen,journal))
    value.update(policy=POLICY,controlled_intervention=True,unmodified_operation=False)
    return value
