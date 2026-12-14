"""Preregistered fresh-input fixed/obstacle suites; original protocols stay separate."""
from copy import deepcopy
from functools import partial
from hashlib import sha256
import re
from types import SimpleNamespace

from . import random_regression as common,regression_cohorts as original,regression_scene as scene
from . import sensor_regression,execution_profiles as profiles
from .sensor_runtime import BOUNDED_RENDER_KEY

POLICY='prospective_fixed_obstacle_source_v1'
SOURCE_BINDING_POLICY='prospective_scene_plan_rgbd_acquisition_v1'
FAMILIES=('fixed','obstacle')
SOURCE_FILES=common.SOURCE_FILES
canonical=common.canonical
envelope=common.envelope


def protocol_manifest(family,*,registered_random=False):
    if family not in FAMILIES and not (registered_random and family=='random'):
        raise ValueError('prospective family must be fixed or obstacle unless random is registered')
    return envelope(dict(policy=POLICY,family=family,parent_protocol_id=sensor_regression.protocol_manifest()['manifest_id'],
        numeric_spec={k:deepcopy(v) for k,v in original.SPEC.items() if k not in ('policy','scope','fixed_snapshot_id','fixed_world_sha256')},
        base_world_sha256=original.SPEC['fixed_world_sha256'],sensor_sdk_sha256=sensor_regression.SPEC['sdk_sha256'],
        sensor_library_sha256=sensor_regression.SPEC['sensor_sha256'],source_order=scene.scenes(family),
        task_order=original.matrix(family),source_files=list(SOURCE_FILES),acquisition_timeout_s=120,
        execution_profile=profiles.manifest(profiles.FULL_RESET),qualification_sources=1 if family=='fixed' else 3,
        acquisition_policy='all fresh sources pass and corpus freezes before task dispatch',
        qualification_policy='same source/runtime and fresh purpose-bound inputs; every paired task must pass',
        orchestration_policy='append-only task-boundary resume; bounded user interruptions; recorded failures never replaced',
        old_protocols_unchanged=True,old_v1_gate_awarded=False,stable_acceptance_completed=False), 'manifest_id')


def plan(commit,family,mode='qualification',run_id='0'*32,*,registered_random=False):
    if not isinstance(commit,str) or not re.fullmatch('[0-9a-f]{40}',commit):raise ValueError('exact clean source required')
    if mode not in ('qualification','cohort') or not isinstance(run_id,str) or not re.fullmatch('[0-9a-f]{32}',run_id):
        raise ValueError('prospective mode/run identity malformed')
    protocol=protocol_manifest(family,registered_random=registered_random);sources=scene.scenes(family)
    if mode=='qualification':sources=sources[:protocol['body']['qualification_sources']]
    ids={s['scene_id'] for s in sources}
    tasks=[dict(row,scene_id=row['case_id'].rsplit('.',1)[0]) for row in original.matrix(family) if row['case_id'].rsplit('.',1)[0] in ids]
    return envelope(dict(policy=POLICY,protocol=protocol,source_commit=commit,family=family,mode=mode,run_id=run_id,
        sources=sources,tasks=tasks,execution_profile=profiles.FULL_RESET,stable_acceptance_completed=False),'plan_id')


def initial_journal(frozen,*,registered_random=False):
    b=frozen['body']
    if canonical(frozen)!=canonical(plan(b['source_commit'],b['family'],b['mode'],b['run_id'],
                                       registered_random=registered_random)):raise ValueError('prospective plan changed')
    return dict(policy=POLICY,plan_id=frozen['plan_id'],source_commit=b['source_commit'],family=b['family'],mode=b['mode'],
        sources=[dict(v,status='UNRUN',verdict=None) for v in b['sources']],
        tasks=[dict(v,status='UNRUN',verdict=None) for v in b['tasks']],corpus_id=None,halt_reason=None)


def source_capture_binding(frozen,scene_id,*,registered_random=False):
    initial_journal(frozen,registered_random=registered_random)
    if scene_id not in {s['scene_id'] for s in frozen['body']['sources']}:raise ValueError('undeclared prospective source')
    b=frozen['body']
    return dict(policy=SOURCE_BINDING_POLICY,plan_id=frozen['plan_id'],run_id=b['run_id'],family=b['family'],
        mode=b['mode'],source_commit=b['source_commit'],scene_id=scene_id)


def validate_journal(frozen,journal,*,registered_random=False):
    expected=initial_journal(frozen,registered_random=registered_random)
    if set(expected)!=set(journal):raise ValueError('prospective journal fields differ')
    for key in ('policy','plan_id','source_commit','family','mode'):
        if journal[key]!=expected[key]:raise ValueError('prospective journal identity differs')
    for group in ('sources','tasks'):
        if len(journal[group])!=len(expected[group]):raise ValueError('prospective denominator differs')
        for row,base in zip(journal[group],expected[group]):
            static={k:v for k,v in row.items() if k not in ('status','verdict','collector_return_code')}
            if canonical(static)!=canonical({k:v for k,v in base.items() if k not in ('status','verdict')}):raise ValueError('prospective order changed')
            if row['status'] not in ('UNRUN','RUNNING','RECORDED') or (row['status']=='RECORDED')!=isinstance(row['verdict'],dict):
                raise ValueError('prospective state/verdict differs')
            if row['status']=='RECORDED' and canonical(common._verdict(row['verdict'],group=='tasks'))!=canonical(row['verdict']):
                raise ValueError('unsafe prospective verdict')
    if journal['corpus_id'] is not None and (not isinstance(journal['corpus_id'],str) or not re.fullmatch('[0-9a-f]{64}',journal['corpus_id'])):
        raise ValueError('prospective corpus identity malformed')
    if journal['corpus_id'] is not None and not all(r['status']=='RECORDED' and r['verdict']['passed'] for r in journal['sources']):
        raise ValueError('prospective corpus before complete source acquisition')
    if any(r['status']!='UNRUN' for r in journal['tasks']) and journal['corpus_id'] is None:raise ValueError('prospective tasks before corpus')


def validate_binding(binding,source,commit,sensor,frozen,*,registered_random=False):
    if set(binding)!={'scene_id','snapshot_id','world_sha256','context','files_sha256','acquisition_binding'}:
        raise ValueError('prospective source binding fields differ')
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(
            frozen,source['scene_id'],registered_random=registered_random)):
        raise ValueError('prospective source purpose/plan/run differs')
    if binding['scene_id']!=source['scene_id'] or set(binding['files_sha256'])!=set(SOURCE_FILES):raise ValueError('source file inventory differs')
    for value in (binding['snapshot_id'],binding['world_sha256'],*binding['files_sha256'].values()):
        if not isinstance(value,str) or not re.fullmatch('[0-9a-f]{64}',value):raise ValueError('source digest malformed')
    context=binding['context'];b=context['body'];record=b['scene'];expected=scene.definition(source['scene_id'])
    pose_fields={'target_pose_acquisition'} if scene.bound_target_pose_profile(record) else set()
    if (set(b)!={'policy','scene','snapshot_id','derived_world_sha256','sensor_runtime','source_capture_commit','scope'}
            or set(record)!=set(expected)|pose_fields|{'policy','parent_protocol_id','base_world_sha256','scene_world_sha256',
                'setup_truth_used_for_planner_target','formal_cohort_qualified'}
            or canonical(context)!=canonical(envelope(b,'context_id')) or b['policy']!=scene.CAPTURE_POLICY
            or b['source_capture_commit']!=commit or b['snapshot_id']!=binding['snapshot_id']
            or b['derived_world_sha256']!=binding['world_sha256'] or canonical(b['sensor_runtime'])!=canonical(sensor)
            or b['scope']!='single development capture; unchanged limits, no random/obstacle gate awarded'
            or record['policy']!=scene.POLICY or record['parent_protocol_id']!=sensor_regression.protocol_manifest()['manifest_id']
            or record['setup_truth_used_for_planner_target'] is not False or record['formal_cohort_qualified'] is not False
            or record['base_world_sha256']!=original.SPEC['fixed_world_sha256']
            or not isinstance(record['scene_world_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',record['scene_world_sha256'])
            or any(canonical(record.get(k))!=canonical(v) for k,v in expected.items())):
        raise ValueError('prospective context/world/source/runtime differs')


def make_corpus(frozen,journal,runtime,*,registered_random=False,allow_bounded_render=False):
    validate_journal(frozen,journal,registered_random=registered_random)
    if runtime.get('source_commit')!=journal['source_commit'] or runtime.get('dirty')!='':
        raise ValueError('prospective corpus requires clean matching execution source/runtime')
    if not all(r['status']=='RECORDED' and r['verdict']['passed'] for r in journal['sources']):raise ValueError('all prospective sources must pass')
    sensor=runtime['selected_sensor_runtime']
    try:
        render=scene.require_sensor_runtime(sensor,allow_bounded_render=allow_bounded_render)
    except ValueError as error:
        raise ValueError('prospective registered sensor runtime differs: '+str(error)) from error
    if ((BOUNDED_RENDER_KEY in runtime)!=(render is not None) or runtime.get(BOUNDED_RENDER_KEY)!=render):
        raise ValueError('prospective execution and capture render policies differ')
    target_pose=scene.world_options(runtime)['target_pose']
    bindings=[]
    for row in journal['sources']:
        value=row['verdict']['input_binding']
        validate_binding(value,row,journal['source_commit'],sensor,frozen,registered_random=registered_random)
        if scene.bound_target_pose_profile(value['context']['body']['scene']) != target_pose:
            raise ValueError('source pose acquisition profile differs from the corpus runtime')
        bindings.append(deepcopy(value))
    return envelope(dict(policy=POLICY,plan_id=frozen['plan_id'],family=journal['family'],mode=journal['mode'],
        source_commit=journal['source_commit'],runtime_sha256=sha256(canonical(runtime).encode()).hexdigest(),inputs=bindings),'corpus_id')


def summary(frozen,journal,*,registered_random=False):
    validate_journal(frozen,journal,registered_random=registered_random);qualification=journal['mode']=='qualification';backends={}
    for backend in ('native','python'):
        selected=[r for r in journal['tasks'] if r['backend']==backend];done=[r for r in selected if r['status']=='RECORDED']
        safe=all(r['verdict']['integrity_verified'] and not r['verdict']['controller_failure'] for r in done)
        successes=sum(r['verdict']['passed'] for r in done);strata={}
        for name in sorted({r['scenario'] for r in selected}):
            rows=[r for r in selected if r['scenario']==name];complete=[r for r in rows if r['status']=='RECORDED']
            strata[name]=dict(planned=len(rows),recorded=len(complete),successes=sum(r['verdict']['passed'] for r in complete))
        family=journal['family']
        family_limit=original.SPEC[{'fixed':'fixed_required','random':'random_stratum_required',
                                    'obstacle':'obstacle_family_required'}[family]]
        limit=len(selected) if qualification else (
            original.SPEC['random_required'] if family=='random' else family_limit*len(strata))
        quality=successes>=limit and (qualification or all(s['successes']>=family_limit for s in strata.values()))
        gate='INCOMPLETE' if len(done)!=len(selected) else ('DEVELOPMENT_PASS' if qualification else 'PASS') if safe and quality else 'FAIL'
        backends[backend]=dict(planned=len(selected),recorded=len(done),unrun=len(selected)-len(done),successes=successes,
            failures=len(done)-successes,strata=strata,gate=gate)
    done=[r for r in journal['sources'] if r['status']=='RECORDED']
    return dict(policy=POLICY,source_commit=journal['source_commit'],family=journal['family'],mode=journal['mode'],
        plan_id=frozen['plan_id'],run_id=frozen['body']['run_id'],planned_sources=len(journal['sources']),recorded_sources=len(done),
        source_successes=sum(r['verdict']['passed'] for r in done),source_failures=sum(not r['verdict']['passed'] for r in done),
        planned_tasks=len(journal['tasks']),recorded_tasks=sum(r['status']=='RECORDED' for r in journal['tasks']),
        corpus_id=journal['corpus_id'],backends=backends,halt_reason=journal['halt_reason'],
        prospective_suite_limits_met=not qualification and all(r['gate']=='PASS' for r in backends.values()),
        stable_acceptance_completed=False)


registered=SimpleNamespace(POLICY=POLICY,SOURCE_FILES=SOURCE_FILES,canonical=canonical,envelope=envelope,
    **{f.__name__:partial(f,registered_random=True) for f in (
        plan,initial_journal,source_capture_binding,validate_journal,validate_binding,make_corpus,summary)})
