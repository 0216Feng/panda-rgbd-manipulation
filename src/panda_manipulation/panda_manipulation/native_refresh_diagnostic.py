"""Three fixed positive-Y trials; development branch coverage, never qualification."""
from copy import deepcopy
from hashlib import sha256
from . import goal_scene_regression as parent,random_regression as common
from . import sensor_regression,execution_profiles as profiles
from .native_calibration_refresh import POLICY as REFRESH

POLICY='native_refresh_diagnostic_source_v1'
canonical=parent.canonical
envelope=parent.envelope
SOURCE_FILES=parent.SOURCE_FILES


def plan(commit,run_id):
    base=parent.plan(commit,'obstacle','cohort',run_id)
    sources=[s for s in base['body']['sources'] if s['scenario']=='positive_y_barrier' and s['repetition']<=3]
    ids={s['scene_id'] for s in sources}
    tasks=[r for r in base['body']['tasks'] if r['backend']=='native' and r['scene_id'] in ids]
    return envelope(dict(policy=POLICY,source_commit=commit,run_id=run_id,mode='diagnostic',family='obstacle',
        parent_plan=base,sources=sources,tasks=tasks,execution_profile=profiles.FULL_RESET,
        placement_goal_xy=list(parent.PLACEMENT_XY),refresh_policy=REFRESH,
        qualification_input_allowed=False,replacements_allowed=False,stable_acceptance_completed=False),'plan_id')


def initial_journal(frozen):
    b=frozen['body']
    if canonical(frozen)!=canonical(plan(b['source_commit'],b['run_id'])):raise ValueError('diagnostic plan changed')
    return dict(policy=POLICY,plan_id=frozen['plan_id'],source_commit=b['source_commit'],mode='diagnostic',family='obstacle',
        sources=[dict(v,status='UNRUN',verdict=None) for v in b['sources']],
        tasks=[dict(v,status='UNRUN',verdict=None) for v in b['tasks']],corpus_id=None,halt_reason=None)


def source_capture_binding(frozen,scene_id):
    initial_journal(frozen)
    if scene_id not in {s['scene_id'] for s in frozen['body']['sources']}:raise ValueError('undeclared diagnostic source')
    return dict(parent.source_capture_binding(frozen['body']['parent_plan'],scene_id),policy=POLICY,
        plan_id=frozen['plan_id'],mode='diagnostic',qualification_input_allowed=False)


def validate_binding(binding,row,commit,sensor,frozen):
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,row['scene_id'])):
        raise ValueError('diagnostic source purpose differs')
    projected=deepcopy(binding);projected['acquisition_binding']=parent.source_capture_binding(frozen['body']['parent_plan'],row['scene_id'])
    parent.validate_binding(projected,row,commit,sensor,frozen['body']['parent_plan'])


def validate_journal(frozen,journal):
    expected=initial_journal(frozen)
    if set(journal)!=set(expected):raise ValueError('diagnostic journal fields differ')
    for key in ('policy','plan_id','source_commit','mode','family'):
        if journal[key]!=expected[key]:raise ValueError('diagnostic identity differs')
    for group in ('sources','tasks'):
        if len(journal[group])!=len(expected[group]):raise ValueError('diagnostic denominator changed')
        for row,base in zip(journal[group],expected[group]):
            static=lambda r:{k:v for k,v in r.items() if k not in ('status','verdict','collector_return_code')}
            if canonical(static(row))!=canonical(static(base)):raise ValueError('diagnostic order changed')
            if row['status'] not in ('UNRUN','RUNNING','RECORDED') or (row['status']=='RECORDED')!=isinstance(row['verdict'],dict):
                raise ValueError('diagnostic verdict/state differs')
            if row['status']=='RECORDED' and canonical(common._verdict(row['verdict'],group=='tasks'))!=canonical(row['verdict']):
                raise ValueError('unsafe diagnostic grade')
            if group=='tasks' and row['status']=='RECORDED':
                v=row['verdict'];count=v.get('native_refresh_count')
                unknown=count is None and v['passed'] is False and v['integrity_verified'] is False
                if ((not unknown and (type(count) is not int or not 0<=count<=1))
                        or type(v.get('refresh_branch_verified')) is not bool
                        or v['refresh_branch_verified']!=(v['passed'] and count==1)):
                    raise ValueError('diagnostic refresh coverage is unbound')
    complete=all(r['status']=='RECORDED' and r['verdict']['passed'] for r in journal['sources'])
    if journal['corpus_id'] is not None and not complete:raise ValueError('corpus before diagnostic sources')
    if any(r['status']!='UNRUN' for r in journal['tasks']) and journal['corpus_id'] is None:raise ValueError('task before corpus')


def make_corpus(frozen,journal,runtime):
    validate_journal(frozen,journal)
    if runtime.get('source_commit')!=journal['source_commit'] or runtime.get('dirty')!='':raise ValueError('diagnostic source/runtime differs')
    sensor=runtime['selected_sensor_runtime']
    if (sensor['sdk_sha256']!=sensor_regression.SPEC['sdk_sha256'] or sensor['selected_sensor']['sha256']!=sensor_regression.SPEC['sensor_sha256']
            or sensor['selected_sensor']['implementation']!='serialized'):
        raise ValueError('diagnostic sensor runtime differs')
    bindings=[]
    for row in journal['sources']:
        if row['status']!='RECORDED' or not row['verdict']['passed']:raise ValueError('all diagnostic sources must pass')
        binding=row['verdict']['input_binding'];validate_binding(binding,row,journal['source_commit'],sensor,frozen);bindings.append(deepcopy(binding))
    return envelope(dict(policy=POLICY,plan_id=frozen['plan_id'],inputs=bindings,
        runtime_sha256=sha256(canonical(runtime).encode()).hexdigest(),qualification_input_allowed=False),'corpus_id')


def summary(frozen,journal):
    validate_journal(frozen,journal)
    sources=[r for r in journal['sources'] if r['status']=='RECORDED'];tasks=[r for r in journal['tasks'] if r['status']=='RECORDED']
    passed=sum(r['verdict']['passed'] for r in tasks)
    verified=sum(r['verdict']['passed'] and r['verdict'].get('refresh_branch_verified') is True for r in tasks)
    gate='INCOMPLETE' if len(tasks)!=3 else 'REFRESH_DIAGNOSTIC_VERIFIED' if verified else 'REFRESH_DIAGNOSTIC_UNVERIFIED'
    return dict(policy=POLICY,planned_sources=3,recorded_sources=len(sources),source_successes=sum(r['verdict']['passed'] for r in sources),
        planned_tasks=3,recorded_tasks=len(tasks),corpus_id=journal['corpus_id'],formal_random_gate_passed=False,
        backends={'native':dict(planned=3,recorded=len(tasks),successes=passed,failures=len(tasks)-passed,gate=gate)},
        refresh_verified_trials=verified,qualification_input_allowed=False,stable_acceptance_completed=False)
