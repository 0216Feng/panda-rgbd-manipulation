"""Offline random scheduling/binding fixtures, never physical acceptance data."""
from copy import deepcopy
import csv
import gzip
from hashlib import sha256
import io
import json
from pathlib import Path
import sys
import pytest
from archived_inputs import original as private_fixture

from panda_manipulation import random_regression as random
from panda_manipulation import regression_cohorts as original,regression_scene as scene,sensor_regression,execution_profiles as profiles

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
COMMIT='a'*40
SENSOR=dict(policy='pinned_sdk_sensor_runtime_v1',sdk_path='/unit/gzserver',sdk_sha256=sensor_regression.SPEC['sdk_sha256'],
    selected_sensor=dict(policy='sdk_sensor_selection_v2',implementation='serialized',library_path='/unit/libgz-sim-sensors-system.so',
                         sha256=sensor_regression.SPEC['sensor_sha256']))
RUNTIME=dict(selected_sensor_runtime=SENSOR)


def binding(unit,frozen=None):
    frozen=frozen or random.plan(COMMIT)
    digest=sha256(unit['scene_id'].encode()).hexdigest()
    record=dict(scene.definition(unit['scene_id']),policy=scene.POLICY,
        parent_protocol_id=sensor_regression.protocol_manifest()['manifest_id'],
        base_world_sha256=sensor_regression.SPEC['base_world_sha256'],scene_world_sha256='b'*64,
        setup_truth_used_for_planner_target=False,formal_cohort_qualified=False)
    body=dict(policy=scene.CAPTURE_POLICY,scene=record,snapshot_id=digest,derived_world_sha256='c'*64,
        sensor_runtime=deepcopy(SENSOR),source_capture_commit=COMMIT,
        scope='single development capture; unchanged limits, no random/obstacle gate awarded')
    return dict(scene_id=unit['scene_id'],snapshot_id=digest,world_sha256='c'*64,context=random.envelope(body,'context_id'),
                files_sha256={name:'d'*64 for name in random.SOURCE_FILES},acquisition_binding=random.source_capture_binding(frozen,unit['scene_id']))


def source_grade(unit,code=0,frozen=None):
    return dict(passed=code==0,integrity_verified=True,input_binding=binding(unit,frozen) if code==0 else None,
                original_state='SUCCESS' if code==0 else 'FAILED',errors=[] if code==0 else ['unit acquisition failure'])


def task_grade(unit,code=0):
    return dict(passed=code==0,integrity_verified=True,controller_failure=False,elapsed_s=100.,
        metrics=dict(lift_delta_m=.12,place_error_m=.001,final_tilt_deg=0.),errors=[] if code==0 else ['unit planning failure'])


def drive(mode='cohort',execution_profile=profiles.LEGACY,**overrides):
    frozen=random.plan(COMMIT,mode,execution_profile=execution_profile);journal=random.initial_journal(frozen);calls=[];states=[];corpus=[]
    def freeze(value):calls.append(('freeze',value['corpus_id']));corpus.append(value)
    def invoke_task(row):
        assert corpus and sum(kind=='source' for kind,_ in calls)==len(frozen['body']['sources'])
        calls.append(('task',row['case_id']));return 0
    options=dict(runtime=RUNTIME,identity=lambda:{'same':True},frozen_identity={'same':True},
        invoke_source=lambda row:calls.append(('source',row['scene_id'])) or 0,grade_source=lambda row,code:source_grade(row,code,frozen),
        freeze=freeze,verify_corpus=lambda value:True,invoke_task=invoke_task,grade_task=task_grade,
        persist=lambda value:states.append(deepcopy(value)))
    options.update(overrides)
    report=random.execute(frozen,journal,**options)
    return frozen,journal,report,calls,states


def test_protocol_preserves_original_counts_limits_seed_order_and_parent_manifests():
    manifest=random.protocol_manifest()
    assert manifest['body']['task_order']==original.matrix('random')
    assert manifest['body']['source_order']==scene.scenes('random')
    assert manifest['body']['spec']==sensor_regression.SPEC
    assert json.loads((ROOT/'docs/random_regression_v1.json').read_text())==manifest
    assert json.loads((ROOT/'docs/regression_cohorts_v1.json').read_text())==original.protocol_manifest()
    assert json.loads((ROOT/'docs/regression_cohorts_v2.json').read_text())==sensor_regression.protocol_manifest()


@pytest.mark.parametrize('mode,sources,tasks,gate',[('cohort',30,60,'PASS'),('qualification',3,6,'DEVELOPMENT_PASS')])
@pytest.mark.parametrize('profile',profiles.PROFILES)
def test_exact_source_phase_then_freeze_then_counterbalanced_tasks(mode,sources,tasks,gate,profile):
    frozen,journal,report,calls,_=drive(mode,profile)
    assert [kind for kind,_ in calls]==['source']*sources+['freeze']+['task']*tasks
    assert [name for kind,name in calls if kind=='task']==[row['case_id'] for row in frozen['body']['tasks']]
    assert all(value['gate']==gate for value in report['backends'].values())
    assert report['formal_random_gate_passed'] is (mode=='cohort') and report['stable_acceptance_completed'] is False
    assert report['recorded_sources']==sources and report['recorded_tasks']==tasks and report['task_unrun']==0
    assert report['metrics_all_finite_attempts']['native']['elapsed_s']['valid_n']==tasks//2


@pytest.mark.parametrize('fault',['source','mode','order','bool_type','protocol','started'])
def test_plan_or_existing_journal_cannot_be_changed_resumed_or_shrunk(fault):
    frozen=random.plan(COMMIT);journal=random.initial_journal(frozen)
    if fault=='source':frozen['body']['source_commit']='b'*40
    elif fault=='mode':frozen['body']['mode']='qualification'
    elif fault=='order':frozen['body']['tasks'].reverse()
    elif fault=='bool_type':frozen['body']['protocol']['body']['spec']['no_replacements']=1
    elif fault=='protocol':frozen['body']['protocol']['body']['spec']['random_required']=26
    else:journal['sources'][0]['status']='RUNNING'
    with pytest.raises(ValueError):random.execute(frozen,journal,runtime=RUNTIME,identity=lambda:None,frozen_identity=None,
        invoke_source=lambda _:pytest.fail('dispatch'),grade_source=None,freeze=None,verify_corpus=None,invoke_task=None,grade_task=None,persist=None)


@pytest.mark.parametrize('fault',['failed_source','incomplete_binding','context','extra_context','boolean_context','runtime_context'])
def test_first_invalid_source_retains_failure_and_all_sixty_task_positions(fault):
    def grade(unit,code):
        value=source_grade(unit,1 if fault=='failed_source' else 0)
        if fault=='incomplete_binding':value['input_binding']['files_sha256'].pop('snapshot.json')
        elif fault in ('context','extra_context','boolean_context','runtime_context'):
            body=value['input_binding']['context']['body']
            if fault=='context':body['scene']['target_xy'][0]+=.001
            elif fault=='extra_context':body['scope']='formal gate passed'
            elif fault=='boolean_context':body['scene']['formal_cohort_qualified']=0
            else:body['sensor_runtime']['sdk_sha256']='a'*64
            value['input_binding']['context']=random.envelope(body,'context_id')
        return value
    _,journal,report,calls,_=drive(grade_source=grade)
    assert calls==[('source','random.negative_y.01')]
    assert report['source_unrun']==29 and report['task_unrun']==60 and report['corpus_id'] is None
    assert journal['sources'][0]['verdict']['passed'] is False and all(row['status']=='UNRUN' for row in journal['tasks'])
    assert all(value['gate']=='INCOMPLETE' for value in report['backends'].values())


def test_success_rate_threshold_cannot_hide_a_failed_stratum_and_failed_metrics_remain():
    def distributed(row,code):return task_grade(row,1 if row['repetition']==1 else 0)
    _,_,report,_,_=drive(grade_task=distributed)
    assert all(value['successes']==27 and value['gate']=='PASS' for value in report['backends'].values())
    assert report['metrics_all_finite_attempts']['native']['elapsed_s']['valid_n']==30
    def concentrated(row,code):return task_grade(row,1 if row['scenario']=='negative_y' and row['repetition']<=3 else 0)
    _,_,report,_,_=drive(grade_task=concentrated)
    assert all(value['successes']==27 and value['strata']['negative_y']['successes']==7 and value['gate']=='FAIL' for value in report['backends'].values())


def test_even_one_unexplained_controller_failure_fails_the_completed_backend():
    def grade(row,code):
        value=task_grade(row)
        if row['case_id']=='random.negative_y.01.native':value['controller_failure']=True
        return value
    _,journal,report,calls,_=drive(grade_task=grade)
    assert sum(kind=='task' for kind,_ in calls)==60
    assert report['backends']['native']['successes']==29 and report['backends']['native']['gate']=='FAIL'
    assert report['backends']['python']['gate']=='PASS'
    assert journal['tasks'][0]['verdict']['passed'] is False


@pytest.mark.parametrize('fault',['identity_before','identity_after','freeze','corpus_before','corpus_after','task_integrity','invalid_verdict'])
def test_identity_corpus_and_task_integrity_fail_closed_without_replacement(fault):
    options={};count=[0]
    def identity():
        count[0]+=1
        return {'same':False} if count[0]==(1 if fault=='identity_before' else 2) else {'same':True}
    if fault.startswith('identity'):options['identity']=identity
    if fault=='freeze':options['freeze']=lambda _:(_ for _ in ()).throw(ValueError('unit freeze failure'))
    if fault.startswith('corpus'):
        def verify(value):
            count[0]+=1
            return count[0]!=(1 if fault=='corpus_before' else 2)
        options['verify_corpus']=verify
    if fault=='task_integrity':options['grade_task']=lambda row,code:dict(task_grade(row),integrity_verified=False)
    if fault=='invalid_verdict':options['grade_task']=lambda row,code:dict(task_grade(row),passed=1)
    frozen,journal,report,calls,_=drive(**options)
    assert report['halt_reason'] and report['formal_random_gate_passed'] is False
    assert report['task_unrun']==(59 if fault in ('corpus_after','task_integrity','invalid_verdict') else 60)
    if fault=='identity_before':assert not calls and report['source_unrun']==30
    elif fault=='identity_after':assert report['recorded_sources']==1 and report['source_unrun']==29
    elif fault in ('corpus_after','task_integrity','invalid_verdict'):
        assert journal['tasks'][0]['verdict']['passed'] is False and journal['tasks'][0]['verdict']['integrity_verified'] is False
    csv_text,_=random.reports(frozen,journal)
    assert len(list(csv.DictReader(io.StringIO(csv_text))))==60


def test_grade_exception_retains_collector_exit_and_never_starts_another_case():
    def grade(*args):raise ValueError('unit reader failure')
    _,journal,report,calls,_=drive(invoke_source=lambda row:7,grade_source=grade)
    assert report['recorded_sources']==1 and journal['sources'][0]['collector_return_code']==7
    assert 'unit reader failure' in journal['sources'][0]['verdict']['errors'][0]


def test_empty_reports_keep_both_planned_denominators_and_qualifications_cannot_award_cohort_gate():
    for mode,task_count in (('cohort',60),('qualification',6)):
        frozen=random.plan(COMMIT,mode);journal=random.initial_journal(frozen)
        output,markdown=random.reports(frozen,journal)
        assert len(list(csv.DictReader(io.StringIO(output))))==task_count
        assert random.summary(frozen,journal)['formal_random_gate_passed'] is False and 'INCOMPLETE' in markdown
        journal['corpus_id']=False
        with pytest.raises(ValueError):random.summary(frozen,journal)


@pytest.mark.parametrize('mode,execute,readiness',[('cohort',False,False),('qualification',False,False),
    ('cohort',True,False),('cohort',True,True)])
@pytest.mark.parametrize('profile',profiles.PROFILES)
def test_cli_plan_or_rejected_readiness_has_zero_ros_dispatch(tmp_path,monkeypatch,mode,execute,readiness,profile):
    import run_random_regression as runner
    root=tmp_path/'repo';(root/'docs').mkdir(parents=True)
    for name in profiles.PROFILES:
        (root/'docs'/profiles.machine_filename(name)).write_text(json.dumps(random.protocol_manifest(name)))
    monkeypatch.setattr(runner,'ROOT',root)
    monkeypatch.setattr(runner.reader,'git',lambda *args:COMMIT if args[0]=='rev-parse' else '')
    monkeypatch.setattr(runner,'runtime_identity',lambda:dict(RUNTIME,source_commit=COMMIT,dirty=''))
    monkeypatch.setattr(runner,'grade_qualification',lambda *args,**kwargs:dict(passed=False,errors=['old source']))
    calls=[]
    monkeypatch.setattr(runner.subprocess,'run',lambda *args,**kwargs:calls.append(args))
    args=['--output-dir',str(root/'artifacts/runs/check'),'--mode',mode,'--execution-profile',profile]
    if execute:args+=['--execute']
    if readiness:args+=['--qualification-dir','/old']
    assert runner.main(args)==(2 if execute else 0)
    report=json.loads((root/'artifacts/runs/check/summary.json').read_text())
    assert not calls and report['recorded_sources']==report['recorded_tasks']==0
    assert report['task_unrun']==(60 if mode=='cohort' else 6)


@pytest.mark.parametrize('fault',['none','old_source','runtime_type','failed_task','corpus'])
@pytest.mark.parametrize('profile',profiles.PROFILES)
def test_qualification_replays_three_sources_and_six_tasks_not_a_green_summary(tmp_path,monkeypatch,fault,profile):
    import run_random_regression as runner
    frozen,journal,_,_,_=drive('qualification',profile)
    runtime=dict(RUNTIME,unit_metadata=True)
    corpus=random.make_corpus(frozen,journal,runtime)
    journal['corpus_id']=corpus['corpus_id']
    if fault=='old_source':frozen=random.plan('b'*40,'qualification',execution_profile=profile)
    if fault=='failed_task':journal['tasks'][0]['verdict']['passed']=False
    recorded_runtime=deepcopy(runtime)
    if fault=='runtime_type':recorded_runtime['unit_metadata']=1
    if fault=='corpus':corpus['body']['inputs'][0]['snapshot_id']='e'*64
    for name,value in (('plan.json',frozen),('journal.json',journal),('runtime_identity.json',recorded_runtime),('corpus.json',corpus)):
        (tmp_path/name).write_text(json.dumps(value))
    calls=[]
    monkeypatch.setattr(runner,'verify_inputs',lambda *args:True)
    monkeypatch.setattr(runner,'load_snapshot',lambda *args:{'unit_fixture_only':True})
    def source(base,row,*args,**kwargs):
        calls.append(('source',row['scene_id']));return deepcopy(row['verdict'])
    def task(base,*args,**kwargs):
        assert kwargs['execution_profile']==profile
        calls.append(('task',base.name))
        return deepcopy(next(row['verdict'] for row in journal['tasks'] if row['case_id']==base.name))
    monkeypatch.setattr(runner,'grade_source_capture',source)
    monkeypatch.setattr(runner.reader,'grade_capture',task)
    value=runner.grade_qualification(tmp_path,COMMIT,runtime,execution_profile=profile)
    assert value['passed'] is (fault=='none'),value.get('errors')
    if fault in ('old_source','runtime_type','corpus'):assert not calls
    else:assert [kind for kind,_ in calls]==['source']*3+['task']*6


def test_every_frozen_input_file_is_checked_before_a_task(tmp_path,monkeypatch):
    import run_random_regression as runner
    unit=scene.scenes('random')[0];value=binding(unit)
    base=tmp_path/'sources'/unit['scene_id'];base.mkdir(parents=True)
    for name in random.SOURCE_FILES:(base/name).write_text('{}\n')
    value['files_sha256']=runner.file_hashes(base)
    corpus={'body':{'inputs':[value]}}
    monkeypatch.setattr(runner,'load_snapshot',lambda *args:{'body':{'acquisition_binding':value['acquisition_binding']}})
    def context(*args,pacing,target_pose):
        assert pacing is None and target_pose is None
        return value['context']
    monkeypatch.setattr(runner.scene,'capture_context',context)
    assert runner.verify_inputs(tmp_path,corpus,RUNTIME) is True
    for name in random.SOURCE_FILES:
        path=base/name;original_bytes=path.read_bytes();path.write_bytes(original_bytes+b'changed')
        with pytest.raises(ValueError,match='frozen source file changed'):runner.verify_inputs(tmp_path,corpus,RUNTIME)
        path.write_bytes(original_bytes)


@pytest.mark.parametrize('fault',['none','source','world','scene_type','snapshot','sdk_map','tracer_type','sdk_pid',
    'deadline_type','exception_policy','motion','missing_exception','snapshot_source','retry_record','sdk_state','valid_exception_failure',
    'missing_acquisition','wrong_acquisition_mode','wrong_run','wrong_planid','ordered_exit_receipts'])
@pytest.mark.parametrize('fixture_sensor_path',('/unit/sensor_fixture.so','/unit/relocated checkout/sensor_fixture.so'))
@pytest.mark.parametrize('acquisition_family',('random','fixed','obstacle','goal_obstacle','refresh_diag','pad_pose'))
def test_source_reader_replays_real_archive_structure_but_never_counts_fixture_as_an_observation(tmp_path,monkeypatch,fault,fixture_sensor_path,acquisition_family):
    import run_random_regression as runner
    from panda_manipulation.controlled_target_snapshot import canonical_id
    archived=private_fixture('source_exception_provenance_20261018/evidence/qualification/sources/random.negative_y.01')
    base=tmp_path/'fixture';base.mkdir()
    for path in archived.iterdir():
        data=gzip.decompress(path.read_bytes()) if path.suffix=='.gz' else path.read_bytes()
        name=path.name[:-3] if path.suffix=='.gz' else path.name
        (base/name).write_text(data.decode().replace('REPO',ROOT.as_posix()))
    config=runner.reader.read(base/'experiment_config.json');result=runner.reader.read(base/'result.json')
    from panda_manipulation.capture_log import POLICY as LOG_POLICY
    archived_log=(base/'launch.log').read_bytes();log_sha=sha256(archived_log).hexdigest()
    config['capture_log_policy']=LOG_POLICY
    result['capture_log']=dict(policy=LOG_POLICY,verified=True,errors=[],retries_added=0,filesystem_type='ext4',
        writer_group_closed=True,writer_stream_closed=True,copy_after_close=True,temporary_removed=True,
        bytes=len(archived_log),hot_log_sha256=log_sha,archive_sha256=log_sha)
    # Rebase a synthetic fixture, never an archived physical observation or its verdict.
    config['sensor_selection']['library_path']=fixture_sensor_path
    config['sensor_runtime_before']['selected_sensor']['library_path']=fixture_sensor_path
    result['sensor_runtime_before']['selected_sensor']['library_path']=fixture_sensor_path
    result['actual_sdk_sensor']['selected_sensor']['library_path']=fixture_sensor_path
    observed=runner.reader.read(base/'owned_sdk_sensor.json');observed['selected_sensor']['library_path']=fixture_sensor_path
    (base/'owned_sdk_sensor.json').write_text(json.dumps(observed))
    commit=config['source_commit'];runtime=dict(selected_sensor_runtime=deepcopy(config['sensor_runtime_before']))
    from panda_manipulation import prospective_scene_regression,goal_scene_regression,native_refresh_diagnostic
    acquisition_protocol=random if acquisition_family=='random' else native_refresh_diagnostic if acquisition_family=='refresh_diag' else goal_scene_regression if acquisition_family=='goal_obstacle' else prospective_scene_regression
    family='obstacle' if acquisition_family in ('goal_obstacle','refresh_diag','pad_pose') else acquisition_family
    if acquisition_family=='pad_pose':
        from panda_manipulation.bounded_obstacle_qualification import pad_formal_registry
        acquisition_protocol=pad_formal_registry
        frozen=acquisition_protocol.plan(commit,family,'cohort','1'*32)
        runtime[runner.scene.PACING_KEY]=runner.scene.PACED_055
        runtime[runner.scene.TARGET_POSE_PROFILE_KEY]=runner.scene.TARGET_POSE_100_HZ
        config['target_pose_acquisition_plan_id']=runner.scene.source_acquisition_plan(frozen,runtime)['plan_id']
    else:
        frozen=(native_refresh_diagnostic.plan(commit,'1'*32) if acquisition_family=='refresh_diag' else
            random.plan(commit) if family=='random' else acquisition_protocol.plan(commit,family,'cohort'))
    unit=frozen['body']['sources'][0]
    acquisition_binding=acquisition_protocol.source_capture_binding(frozen,unit['scene_id'])
    snapshot=runner.reader.read(base/'snapshot.json')
    world,scene_record=runner.scene.prepare_world(runner.reader.WORLD.read_bytes(),unit['scene_id'],
                                                **runner.scene.world_options(runtime))
    derived,world_binding,_=runner.sensor_runtime.prepare_sensor_world(world,runtime['selected_sensor_runtime']['selected_sensor'],'absolute_sdf')
    world_sha=sha256(derived).hexdigest();(base/'world.sdf').write_bytes(derived)
    config.update(regression_scene=scene_record,world_binding=world_binding,world_sha256=world_sha,base_world_sha256=sha256(world).hexdigest())
    result['world_sha256']=world_sha;snapshot['body']['world_sha256']=world_sha
    snapshot['body']['acquisition_binding']=acquisition_binding
    snapshot['snapshot_id']=canonical_id(snapshot['body'])
    (base/'snapshot.json').write_text(json.dumps(snapshot))
    config['acquisition_binding']=deepcopy(acquisition_binding)
    result.update(acquisition_binding=deepcopy(acquisition_binding),source_snapshot=deepcopy(snapshot),snapshot_id=snapshot['snapshot_id'])
    if fault=='source':config['source_commit']='b'*40
    elif fault=='world':(base/'world.sdf').write_bytes((base/'world.sdf').read_bytes()+b'changed')
    elif fault=='scene_type':config['regression_scene']['formal_cohort_qualified']=0
    elif fault in ('snapshot','snapshot_source'):
        value=runner.reader.read(base/'snapshot.json')
        if fault=='snapshot':value['body']['selected_pose']['position']['x']+=.01
        else:
            value['body']['source_commit']='b'*40;value['snapshot_id']=canonical_id(value['body'])
            result['source_snapshot']=deepcopy(value);result['snapshot_id']=value['snapshot_id']
        (base/'snapshot.json').write_text(json.dumps(value))
    elif fault=='sdk_map':result['actual_sdk_sensor']['selected_sensor']['sha256']='b'*64
    elif fault=='tracer_type':result['actual_sdk_sensor']['identity']['tracer_pid']=False
    elif fault=='sdk_pid':result['actual_sdk_sensor']['identity']['pid']=1
    elif fault=='deadline_type':config['acquisition_timeout_s']=True
    elif fault=='exception_policy':result['exception_provenance_policy']='untracked'
    elif fault=='motion':result['manipulation_action_commanded']=True
    elif fault=='missing_exception':
        result.update(final_state='FAILED',errors=['source acquisition: original No data available'],acquisition_exceptions=[])
    elif fault=='retry_record':
        result.update(final_state='FAILED',errors=['source acquisition: original No data available'],acquisition_exceptions=[
            dict(policy=runner.acquisition.EXCEPTION_POLICY,operation='read_startup_log',exception_type='builtins.OSError',
                 traceback='unit injected trace, not an observed failure',retries_added=1,elapsed_s=1.)])
    elif fault=='sdk_state':result['actual_sdk_sensor']['identity']['state']='T'
    elif fault=='ordered_exit_receipts':
        from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY, ORDERED_WARMED_RGBD_EXIT
        contract=dict(policy=ORDERED_WARMED_RGBD_EXIT,bridge_sha256='e'*64,stop_client_sha256='f'*64)
        runtime[EXIT_RUNTIME_KEY]=contract
        runtime[runner.acquisition.SOURCE_EXIT_RUNTIME_KEY]=deepcopy(contract)
        config['source_bridge_exit']=deepcopy(contract)
        result['source_bridge_exit']=deepcopy(contract)
    elif fault=='valid_exception_failure':
        try:raise OSError(61,'unit injected No data available','/unit/file')
        except OSError as error:event=runner.acquisition.acquisition_exception_record(error,'write_owned_sdk_sensor',1.)
        result.update(final_state='FAILED',errors=['source acquisition: unit injected No data available'],acquisition_exceptions=[event])
    elif fault in ('missing_acquisition','wrong_acquisition_mode','wrong_run','wrong_planid'):
        snapshot=runner.reader.read(base/'snapshot.json')
        if fault=='missing_acquisition':
            snapshot['body'].pop('acquisition_binding');config.pop('acquisition_binding');result.pop('acquisition_binding')
        else:
            changed=deepcopy(acquisition_binding)
            changed[{'wrong_acquisition_mode':'mode','wrong_run':'run_id','wrong_planid':'plan_id'}[fault]]=(
                'qualification' if fault=='wrong_acquisition_mode' else 'e'*(32 if fault=='wrong_run' else 64))
            snapshot['body']['acquisition_binding']=changed
            config['acquisition_binding']=deepcopy(changed);result['acquisition_binding']=deepcopy(changed)
        snapshot['snapshot_id']=canonical_id(snapshot['body'])
        (base/'snapshot.json').write_text(json.dumps(snapshot))
        result.update(source_snapshot=deepcopy(snapshot),snapshot_id=snapshot['snapshot_id'])
    (base/'experiment_config.json').write_text(json.dumps(config));(base/'result.json').write_text(json.dumps(result))
    monkeypatch.setattr(runner.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('source replay dispatched a process'))
    value=runner.grade_source_capture(base,unit,commit,runtime,acquisition_plan=frozen,return_code=0 if result['final_state']=='SUCCESS' else 1,
                                    source_check=lambda *args:None,acquisition_protocol=acquisition_protocol)
    assert value['passed'] is (fault=='none'),value['errors']
    if fault=='none':
        acquisition_protocol.validate_binding(value['input_binding'],unit,commit,runtime['selected_sensor_runtime'],frozen)
        assert value['input_binding']['files_sha256']==runner.file_hashes(base)
        if acquisition_family=='pad_pose':
            assert runner.scene.bound_target_pose_profile(value['input_binding']['context']['body']['scene'])==runner.scene.TARGET_POSE_100_HZ
            config.pop('target_pose_acquisition_plan_id')
            (base/'experiment_config.json').write_text(json.dumps(config))
            unbound=runner.grade_source_capture(base,unit,commit,runtime,acquisition_plan=frozen,return_code=0,
                                              source_check=lambda *args:None,acquisition_protocol=acquisition_protocol)
            assert not unbound['integrity_verified']
            assert unbound['errors']==['source target pose acquisition plan differs']
    else:assert value['input_binding'] is None and value['errors']
    if fault=='ordered_exit_receipts':
        assert any(error.startswith('source ordered exit:') for error in value['errors'])
    if fault in ('missing_exception','retry_record'):
        assert value['original_errors']==['source acquisition: original No data available']
    if fault=='valid_exception_failure':assert value['integrity_verified'] is True


@pytest.mark.parametrize('other_mode,other_run',[('cohort','0'*32),('qualification','e'*32)])
def test_input_purpose_or_run_identity_cannot_be_reused(other_mode,other_run):
    original_plan=random.plan(COMMIT,'qualification')
    unit=original_plan['body']['sources'][0]
    value=binding(unit,original_plan)
    other=random.plan(COMMIT,other_mode,other_run)
    with pytest.raises(ValueError,match='plan/mode/run'):
        random.validate_binding(value,unit,COMMIT,SENSOR,other)


def test_cli_uses_distinct_run_identity_even_for_same_source_and_mode(tmp_path,monkeypatch):
    import run_random_regression as runner
    root=tmp_path/'repo';(root/'docs').mkdir(parents=True)
    (root/'docs/random_regression_v1.json').write_text(json.dumps(random.protocol_manifest()))
    monkeypatch.setattr(runner,'ROOT',root)
    monkeypatch.setattr(runner.reader,'git',lambda *args:COMMIT if args[0]=='rev-parse' else '')
    values=[]
    for name in ('one','two'):
        output=root/'artifacts/runs'/name
        assert runner.main(['--output-dir',str(output)])==0
        values.append(json.loads((output/'plan.json').read_text()))
    assert values[0]['body']['run_id']!=values[1]['body']['run_id'] and values[0]['plan_id']!=values[1]['plan_id']
