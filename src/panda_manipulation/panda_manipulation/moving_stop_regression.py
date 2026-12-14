"""Distinct stop-purpose acquisitions and a 10/10 gate on the existing session ledger."""
from copy import deepcopy
from functools import partial
from types import SimpleNamespace
from . import prospective_scene_regression as parent, regression_cohorts as original
from .arm_stop_feedback import PROBE_SPEC, STOP_SPEC
from .sdk_render_workers import EIGHT,STOCK
from .finger_contact_geometry import PAD_FORMAL_STOP_POLICY,PAD_STOP_POLICY,FLAT

POLICY='prospective_moving_arm_stop_v1'
SOURCE_FILES=parent.SOURCE_FILES
canonical=parent.canonical
envelope=parent.envelope
EIGHT_POLICY='prospective_eight_worker_moving_arm_stop_v1'


def plan(commit,mode,run_id,*,worker_profile=STOCK,pads=False):
    if pads and worker_profile!=EIGHT:
        raise ValueError('flat-pad stop requires the common eight-worker runtime')
    fixed=parent.plan(commit,'fixed',mode,run_id)
    base=fixed['body']
    ids={s['scene_id'] for s in base['sources']}
    tasks=[dict(t,scene_id='fixed'+t['case_id'][4:].rsplit('.',1)[0]) for t in original.matrix('stop')]
    if worker_profile not in (STOCK,EIGHT):raise ValueError('unregistered stop worker profile')
    override={} if worker_profile==STOCK else dict(sdk_render_worker_profile=EIGHT,
        hand_contract='shared_hand_effort_execution_v2',hand_release_waveform='quintic_release_v1')
    if pads:override['finger_contact_profile']=FLAT
    policy=(PAD_FORMAL_STOP_POLICY if mode=='cohort' else PAD_STOP_POLICY) if pads else (
        POLICY if worker_profile==STOCK else EIGHT_POLICY)
    return envelope(dict(base,policy=policy,family='stop',parent_plan=fixed,
        tasks=[t for t in tasks if t['scene_id'] in ids],probe=PROBE_SPEC,stationarity=STOP_SPEC,
        task_success_required=False,formal_stop_slots=0 if mode=='qualification' else 20,**override),'plan_id')


def initial_journal(frozen,*,worker_profile=STOCK,pads=False):
    b=frozen['body']
    if frozen!=plan(b['source_commit'],b['mode'],b['run_id'],worker_profile=worker_profile,pads=pads):raise ValueError('stop acquisition plan changed')
    j=parent.initial_journal(b['parent_plan'])
    return dict(j,policy=b['policy'],family='stop',plan_id=frozen['plan_id'],
                tasks=[dict(row,status='UNRUN',verdict=None) for row in b['tasks']])


def source_capture_binding(frozen,scene_id,*,worker_profile=STOCK,pads=False):
    initial_journal(frozen,worker_profile=worker_profile,pads=pads)
    b=frozen['body']
    return dict(parent.source_capture_binding(b['parent_plan'],scene_id),
                policy=b['policy'],family='stop',plan_id=frozen['plan_id'])


def validate_binding(binding,source,commit,sensor,frozen,*,worker_profile=STOCK,pads=False):
    if binding['acquisition_binding']!=source_capture_binding(frozen,source['scene_id'],worker_profile=worker_profile,pads=pads):
        raise ValueError('stop input must be acquired for this plan and purpose')
    base=frozen['body']['parent_plan']
    parent.validate_binding(dict(binding,acquisition_binding=parent.source_capture_binding(base,source['scene_id'])),
                            source,commit,sensor,base)


def project(frozen,journal,*,worker_profile=STOCK,pads=False):
    need=initial_journal(frozen,worker_profile=worker_profile,pads=pads)
    if any(journal[k]!=need[k] for k in ('policy','family','plan_id','source_commit','mode')):
        raise ValueError('stop journal identity differs')
    if len(need['tasks'])!=len(journal['tasks']):raise ValueError('stop denominator changed')
    for t,declared in zip(journal['tasks'],frozen['body']['tasks'],strict=True):
        if {k:t[k] for k in declared}!=declared:raise ValueError('declared stop row changed')
        if t['status']=='RECORDED' and t['verdict']['passed'] and (
                t['verdict'].get('task_state')!='FAILED' or t['verdict'].get('physics_state')!='FAILED'
                or t['verdict'].get('stop_state')!='SUCCESS'):
            raise ValueError('stop pass must retain task and physics failure')
    base=frozen['body']['parent_plan']
    projected=deepcopy(journal)
    projected.update(policy=parent.POLICY,plan_id=base['plan_id'],family='fixed')
    for row in projected['tasks']:row['case_id']='fixed'+row['case_id'][4:]
    parent.validate_journal(base,projected)
    return projected


def make_corpus(frozen,journal,runtime,*,worker_profile=STOCK,pads=False):
    j=project(frozen,journal,worker_profile=worker_profile,pads=pads);base=frozen['body']['parent_plan']
    for source in j['sources']:
        if source['status']!='RECORDED' or not source['verdict']['passed']:raise ValueError('stop inputs incomplete')
        b=source['verdict']['input_binding']
        validate_binding(b,source,j['source_commit'],runtime['selected_sensor_runtime'],frozen,worker_profile=worker_profile,pads=pads)
        b['acquisition_binding']=parent.source_capture_binding(base,source['scene_id'])
    checked=parent.make_corpus(base,j,runtime,allow_bounded_render=pads)
    return envelope(dict(checked['body'],policy=frozen['body']['policy'],family='stop',plan_id=frozen['plan_id'],
        inputs=[deepcopy(s['verdict']['input_binding']) for s in journal['sources']]),'corpus_id')


def summary(frozen,journal,*,worker_profile=STOCK,pads=False):
    s=parent.summary(frozen['body']['parent_plan'],project(frozen,journal,worker_profile=worker_profile,pads=pads))
    for row in s['backends'].values():
        if row['gate'] in ('PASS','DEVELOPMENT_PASS') and row['successes']!=row['planned']:row['gate']='FAIL'
    s.pop('prospective_suite_limits_met')
    return dict(s,policy=frozen['body']['policy'],family='stop',plan_id=frozen['plan_id'],
                stop_limits_met=journal['mode']=='cohort' and s['recorded_tasks']==20 and
                all(b['gate']=='PASS' and b['successes']==10 for b in s['backends'].values()))


eight=SimpleNamespace(POLICY=EIGHT_POLICY,SOURCE_FILES=SOURCE_FILES,canonical=canonical,envelope=envelope,
    **{f.__name__:partial(f,worker_profile=EIGHT) for f in (
        plan,initial_journal,source_capture_binding,validate_binding,project,make_corpus,summary)})

pad=SimpleNamespace(POLICY=PAD_STOP_POLICY,SOURCE_FILES=SOURCE_FILES,canonical=canonical,envelope=envelope,
    **{f.__name__:partial(f,worker_profile=EIGHT,pads=True) for f in (
        plan,initial_journal,source_capture_binding,validate_binding,project,make_corpus,summary)})
