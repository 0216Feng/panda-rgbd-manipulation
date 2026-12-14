"""Frozen random corpus and paired scheduling; never implements robot control."""
from copy import deepcopy
import csv
from hashlib import sha256
import io
import json
from math import isfinite
import re
from statistics import fmean

from . import regression_cohorts as original, regression_scene as scene, sensor_regression, execution_profiles as profiles

POLICY = 'frozen_random_scene_regression_v1'
SOURCE_BINDING_POLICY = 'random_plan_rgbd_acquisition_v1'
SOURCE_FILES = ('source_manifest.json', 'experiment_config.json', 'world.sdf', 'snapshot.json',
                'owned_sdk_sensor.json', 'cleanup.json', 'result.json', 'launch.log')
STRATA = ('negative_y', 'center_y', 'positive_y')


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def envelope(body, key):
    return {key: sha256(canonical(body).encode()).hexdigest(), 'body': body}


def protocol_manifest(execution_profile=profiles.LEGACY):
    profiles.require(execution_profile)
    body = dict(policy=POLICY, parent_protocol_id=sensor_regression.protocol_manifest()['manifest_id'],
                spec=deepcopy(sensor_regression.SPEC), source_order=scene.scenes('random'),
                task_order=original.matrix('random'), qualification_scene_ids=[value['scene_id'] for value in scene.scenes('random')[:3]],
                acquisition_timeout_s=120, source_files=list(SOURCE_FILES),
                acquisition_policy='all declared action-free sources pass and corpus freezes before any task',
                qualification_policy='same clean source/runtime; three fresh sources and six complete tasks; no probe inputs',
                no_resume=True, no_replacements=True, default_plan_only=True,
                fresh_cli_run_id=True, snapshot_binds_acquisition_plan_and_mode=True,
                single_capture_context_awards_no_cohort_gate=True, stable_acceptance_completed=False)
    if execution_profile!=profiles.LEGACY:
        body['execution_profile']=profiles.manifest(execution_profile)
    return envelope(body, 'manifest_id')


def plan(commit, mode='cohort', run_id='0'*32, *, execution_profile=profiles.LEGACY):
    if not isinstance(commit, str) or not re.fullmatch('[0-9a-f]{40}', commit):
        raise ValueError('exact committed source required')
    if mode not in ('cohort', 'qualification'):
        raise ValueError('unknown random-run mode')
    if not isinstance(run_id,str) or not re.fullmatch('[0-9a-f]{32}',run_id):
        raise ValueError('random run identity malformed')
    sources = scene.scenes('random') if mode == 'cohort' else scene.scenes('random')[:3]
    selected = {value['scene_id'] for value in sources}
    tasks = [dict(value, scene_id=value['case_id'].rsplit('.', 1)[0]) for value in original.matrix('random')
             if value['case_id'].rsplit('.', 1)[0] in selected]
    body=dict(policy=POLICY, protocol=protocol_manifest(execution_profile), source_commit=commit, mode=mode,run_id=run_id,
              sources=sources, tasks=tasks, stable_acceptance_completed=False)
    if execution_profile!=profiles.LEGACY:
        body['execution_profile']=execution_profile
    return envelope(body,'plan_id')


def initial_journal(frozen):
    if canonical(frozen) != canonical(plan(frozen['body']['source_commit'], frozen['body']['mode'],frozen['body']['run_id'],
            execution_profile=frozen['body'].get('execution_profile',profiles.LEGACY))):
        raise ValueError('random plan changed after declaration')
    return dict(policy=POLICY, plan_id=frozen['plan_id'], source_commit=frozen['body']['source_commit'], mode=frozen['body']['mode'],
                sources=[dict(value, status='UNRUN', verdict=None) for value in frozen['body']['sources']],
                tasks=[dict(value, status='UNRUN', verdict=None) for value in frozen['body']['tasks']],
                corpus_id=None, halt_reason=None)


def source_capture_binding(frozen, scene_id):
    initial_journal(frozen)
    if scene_id not in {row['scene_id'] for row in frozen['body']['sources']}:
        raise ValueError('source scene is not declared by acquisition plan')
    return dict(policy=SOURCE_BINDING_POLICY,plan_id=frozen['plan_id'],run_id=frozen['body']['run_id'],
                mode=frozen['body']['mode'],source_commit=frozen['body']['source_commit'],scene_id=scene_id)


def validate_journal(frozen, journal):
    initial = initial_journal(frozen)
    if set(journal) != set(initial):
        raise ValueError('random journal fields differ')
    for key in ('policy', 'plan_id', 'source_commit', 'mode'):
        if canonical(journal[key]) != canonical(initial[key]):raise ValueError('random journal identity differs')
    if journal['corpus_id'] is not None and (not isinstance(journal['corpus_id'],str)
            or not re.fullmatch('[0-9a-f]{64}',journal['corpus_id'])):
        raise ValueError('random corpus identity malformed')
    for group in ('sources', 'tasks'):
        if len(journal[group]) != len(initial[group]):raise ValueError('random denominator changed')
        for row, expected in zip(journal[group], initial[group]):
            static = {key: value for key, value in row.items() if key not in ('status', 'verdict', 'collector_return_code')}
            baseline = {key: value for key, value in expected.items() if key not in ('status', 'verdict')}
            if canonical(static) != canonical(baseline):raise ValueError('random case/order changed')
            if row['status'] not in ('UNRUN', 'RUNNING', 'RECORDED'):
                raise ValueError('unknown random case state')
            if (row['status'] == 'RECORDED') != isinstance(row['verdict'], dict):
                raise ValueError('random verdict/state mismatch')
            if row['status'] == 'RECORDED':
                keys = ('passed', 'integrity_verified') + (('controller_failure',) if group == 'tasks' else ())
                if any(type(row['verdict'].get(key)) is not bool for key in keys):raise ValueError('random verdict types differ')
                if row['verdict']['passed'] and (not row['verdict']['integrity_verified'] or row['verdict'].get('controller_failure')):
                    raise ValueError('unsafe random success')
    if journal['corpus_id'] is not None and not all(row['status']=='RECORDED' and row['verdict']['passed'] for row in journal['sources']):
        raise ValueError('corpus cannot precede complete sources')
    if any(row['status']!='UNRUN' for row in journal['tasks']) and journal['corpus_id'] is None:
        raise ValueError('tasks cannot precede frozen corpus')


def validate_binding(binding, source, commit, sensor, frozen):
    if set(binding) != {'scene_id', 'snapshot_id', 'world_sha256', 'context', 'files_sha256','acquisition_binding'}:
        raise ValueError('corpus binding fields differ')
    if canonical(binding['acquisition_binding'])!=canonical(source_capture_binding(frozen,source['scene_id'])):
        raise ValueError('corpus acquisition plan/mode/run differs')
    if binding['scene_id'] != source['scene_id'] or set(binding['files_sha256']) != set(SOURCE_FILES):
        raise ValueError('corpus input inventory differs')
    hashes = [binding['snapshot_id'], binding['world_sha256'], *binding['files_sha256'].values()]
    if any(not isinstance(value, str) or not re.fullmatch('[0-9a-f]{64}', value) for value in hashes):
        raise ValueError('corpus input digest malformed')
    context = binding['context'];body = context['body']
    if canonical(context) != canonical(envelope(body, 'context_id')):
        raise ValueError('corpus context identity differs')
    expected = dict(scene.definition(source['scene_id']))
    record=body['scene']
    if (set(body)!={'policy','scene','snapshot_id','derived_world_sha256','sensor_runtime','source_capture_commit','scope'}
            or set(record)!=set(expected)|{'policy','parent_protocol_id','base_world_sha256','scene_world_sha256',
                                         'setup_truth_used_for_planner_target','formal_cohort_qualified'}
            or body['scope']!='single development capture; unchanged limits, no random/obstacle gate awarded'
            or record['policy']!=scene.POLICY or record['parent_protocol_id']!=sensor_regression.protocol_manifest()['manifest_id']
            or record['base_world_sha256']!=sensor_regression.SPEC['base_world_sha256']
            or record['setup_truth_used_for_planner_target'] is not False or record['formal_cohort_qualified'] is not False
            or not isinstance(record['scene_world_sha256'],str) or not re.fullmatch('[0-9a-f]{64}',record['scene_world_sha256'])
            or body['policy'] != scene.CAPTURE_POLICY or body['source_capture_commit'] != commit
            or canonical(body['sensor_runtime']) != canonical(sensor)
            or body['snapshot_id'] != binding['snapshot_id'] or body['derived_world_sha256'] != binding['world_sha256']
            or any(canonical(body['scene'].get(key)) != canonical(value) for key, value in expected.items())):
        raise ValueError('corpus context/source/runtime differs')


def make_corpus(frozen, journal, runtime):
    validate_journal(frozen, journal)
    if not all(row['status'] == 'RECORDED' and row['verdict']['passed'] for row in journal['sources']):
        raise ValueError('all declared sources must pass before corpus freeze')
    bindings = []
    sensor=runtime['selected_sensor_runtime']
    if (sensor['sdk_sha256']!=sensor_regression.SPEC['sdk_sha256']
            or sensor['selected_sensor']['sha256']!=sensor_regression.SPEC['sensor_sha256']
            or sensor['selected_sensor']['implementation']!='serialized'):
        raise ValueError('random corpus runtime differs from pinned sensor')
    for row in journal['sources']:
        binding = row['verdict']['input_binding']
        validate_binding(binding, row, journal['source_commit'], runtime['selected_sensor_runtime'],frozen)
        bindings.append(deepcopy(binding))
    return envelope(dict(policy=POLICY, plan_id=frozen['plan_id'], mode=journal['mode'],
                         source_commit=journal['source_commit'], protocol_id=frozen['body']['protocol']['manifest_id'],
                         runtime_sha256=sha256(canonical(runtime).encode()).hexdigest(), inputs=bindings), 'corpus_id')


def _verdict(value, task):
    try:
        canonical(value)
        keys = ('passed', 'integrity_verified') + (('controller_failure',) if task else ())
        if not isinstance(value, dict) or any(type(value.get(key)) is not bool for key in keys):
            raise ValueError('invalid grade types')
        value = deepcopy(value)
    except (ValueError, TypeError) as error:
        value = dict(passed=False, integrity_verified=False, errors=['invalid grade: ' + str(error)], raw_grade_repr=repr(value)[:4000])
        if task:value['controller_failure'] = False
    if not value['integrity_verified'] or value.get('controller_failure'):value['passed'] = False
    return value


def execute(frozen, journal, *, runtime, identity, frozen_identity, invoke_source, grade_source,
            freeze, verify_corpus, invoke_task, grade_task, persist):
    if canonical(journal) != canonical(initial_journal(frozen)):
        raise ValueError('random runs cannot resume or replace prior positions')
    halt = None
    for group, invoke, grade in (('sources', invoke_source, grade_source), ('tasks', invoke_task, grade_task)):
        if group == 'tasks':
            try:
                corpus = make_corpus(frozen, journal, runtime)
                freeze(corpus)
                journal['corpus_id'] = corpus['corpus_id']
                persist(journal)
            except Exception as error:
                halt = 'corpus freeze: ' + type(error).__name__ + ': ' + str(error);break
        for row in journal[group]:
            task = group == 'tasks'
            try:
                if canonical(identity()) != canonical(frozen_identity):raise ValueError('source/runtime/plan changed before dispatch')
                if task and verify_corpus(corpus) is not True:raise ValueError('corpus/input verification failed')
            except Exception as error:
                halt = 'identity before dispatch: ' + type(error).__name__ + ': ' + str(error);break
            row['status'] = 'RUNNING';persist(journal)
            code = None
            try:
                code = invoke(row)
                value = grade(row, code)
            except Exception as error:
                value = dict(passed=False, integrity_verified=False, errors=['attempt: ' + type(error).__name__ + ': ' + str(error)])
                if task:value['controller_failure'] = False
            value = _verdict(value, task)
            if not task and value['passed']:
                try:validate_binding(value['input_binding'],row,journal['source_commit'],runtime['selected_sensor_runtime'],frozen)
                except Exception as error:
                    value.update(passed=False,integrity_verified=False)
                    value.setdefault('errors',[]).append('invalid source binding: '+type(error).__name__+': '+str(error))
            try:
                if canonical(identity()) != canonical(frozen_identity):raise ValueError('source/runtime/plan changed after dispatch')
                if task and verify_corpus(corpus) is not True:raise ValueError('corpus/input changed after dispatch')
            except Exception as error:
                value.update(passed=False, integrity_verified=False)
                value.setdefault('errors', []).append('identity after dispatch: ' + type(error).__name__ + ': ' + str(error))
            row.update(status='RECORDED', verdict=value, collector_return_code=code)
            if not value['integrity_verified'] or group == 'sources' and not value['passed']:
                halt = 'source/input integrity or acquisition failed: ' + row.get('case_id', row['scene_id'])
            journal['halt_reason'] = halt;persist(journal)
            if halt:break
        if halt:break
    journal['halt_reason'] = halt;persist(journal)
    return summary(frozen, journal)


def summary(frozen, journal):
    validate_journal(frozen, journal)
    qualification = journal['mode'] == 'qualification'
    backends = {};metrics = {}
    for backend in ('native', 'python'):
        selected = [row for row in journal['tasks'] if row['backend'] == backend]
        recorded = [row for row in selected if row['status'] == 'RECORDED']
        successes = sum(row['verdict']['passed'] for row in recorded)
        strata = {}
        for name in STRATA:
            declared = [row for row in selected if row['scenario'] == name]
            done = [row for row in declared if row['status'] == 'RECORDED']
            strata[name] = dict(planned=len(declared), recorded=len(done), successes=sum(row['verdict']['passed'] for row in done))
        safe = all(row['verdict']['integrity_verified'] and not row['verdict']['controller_failure'] for row in recorded)
        complete = len(recorded) == len(selected) and journal['corpus_id'] is not None
        enough = (successes == len(selected) if qualification else successes >= original.SPEC['random_required']
                  and all(value['successes'] >= original.SPEC['random_stratum_required'] for value in strata.values()))
        gate = ('DEVELOPMENT_PASS' if qualification else 'PASS') if enough and safe else 'FAIL'
        backends[backend] = dict(planned=len(selected), recorded=len(recorded), unrun=len(selected)-len(recorded),
            successes=successes, failures=len(recorded)-successes, strata=strata, gate=gate if complete else 'INCOMPLETE',
            success_fraction_planned=successes/len(selected),
            success_rate_recorded=successes/len(recorded) if recorded else None,
            wilson_95_recorded=original.wilson(successes,len(recorded)))
        metrics[backend] = {}
        for key in ('elapsed_s','lift_delta_m','place_error_m','final_tilt_deg'):
            values = [(row['verdict'].get(key) if key == 'elapsed_s' else row['verdict'].get('metrics',{}).get(key)) for row in recorded]
            values = [value for value in values if type(value) in (int,float) and isfinite(value)]
            metrics[backend][key] = dict(valid_n=len(values),mean=fmean(values) if values else None,
                minimum=min(values) if values else None,maximum=max(values) if values else None)
    sources = journal['sources'];done = [row for row in sources if row['status']=='RECORDED']
    result=dict(policy=POLICY,mode=journal['mode'],source_commit=journal['source_commit'],plan_id=frozen['plan_id'],run_id=frozen['body']['run_id'],
        planned_sources=len(sources),recorded_sources=len(done),
        source_successes=sum(row['verdict']['passed'] for row in done),source_failures=sum(not row['verdict']['passed'] for row in done),
        source_unrun=sum(row['status']=='UNRUN' for row in sources),source_running=sum(row['status']=='RUNNING' for row in sources),
        planned_tasks=len(journal['tasks']),recorded_tasks=sum(row['status']=='RECORDED' for row in journal['tasks']),
        task_unrun=sum(row['status']=='UNRUN' for row in journal['tasks']),task_running=sum(row['status']=='RUNNING' for row in journal['tasks']),corpus_id=journal['corpus_id'],
        backends=backends,metrics_all_finite_attempts=metrics,halt_reason=journal['halt_reason'],
        formal_random_gate_passed=not qualification and all(value['gate']=='PASS' for value in backends.values()),
        stable_acceptance_completed=False)
    if 'execution_profile' in frozen['body']:
        result['execution_profile']=frozen['body']['execution_profile']
    return result


def reports(frozen, journal):
    report = summary(frozen,journal);output = io.StringIO()
    fields = ['case_id','scene_id','backend','status','passed','integrity_verified','controller_failure',
              'elapsed_s','lift_delta_m','place_error_m','final_tilt_deg','errors']
    writer = csv.DictWriter(output,fieldnames=fields,lineterminator='\n');writer.writeheader()
    for row in journal['tasks']:
        value = row['verdict'] or {}
        data = {key:row[key] for key in fields[:4]}
        data.update({key:value.get(key) for key in fields[4:8]})
        data.update({key:value.get('metrics',{}).get(key) for key in fields[8:11]})
        data['errors'] = json.dumps(value.get('errors',[]),allow_nan=False);writer.writerow(data)
    lines = ['# Frozen Random Regression', '', 'Mode: '+journal['mode']+'. Source acquisitions are not physical tasks.',
             'No replacements/resume; UNRUN positions remain in the planned denominator. Not full stable acceptance.', '',
             '| Backend | Planned | Recorded | Successes | Unrun | Gate |', '| --- | ---: | ---: | ---: | ---: | --- |']
    if 'execution_profile' in frozen['body']:
        lines[2]+=' Execution profile: '+frozen['body']['execution_profile']+'.'
    for name,value in report['backends'].items():
        lines.append(f"| {name} | {value['planned']} | {value['recorded']} | {value['successes']} | {value['unrun']} | {value['gate']} |")
    lines += ['', 'Per-stratum counts, Wilson intervals over recorded attempts, and all finite metrics (including failures) are in summary.json.',
              'Remaining framework-policy differences prohibit ranking frameworks from these observations.']
    return output.getvalue(),'\n'.join(lines)+'\n'
