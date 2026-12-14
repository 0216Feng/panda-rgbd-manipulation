"""New identities, unchanged denominators/limits/order; old admission stays strict."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import pytest

from panda_manipulation import sensor_regression as new
from panda_manipulation import regression_cohorts as old
from panda_manipulation import fixed_regression as base
from panda_manipulation.sensor_runtime import bind_sensor_world,verify_full_capture_sensor

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))


def snapshot():
    return dict(snapshot_id=new.SPEC['fixed_snapshot_id'],body=dict(world_sha256=new.SPEC['fixed_world_sha256']))


def test_v2_only_changes_declared_input_and_sensor_identities_not_any_old_limit():
    for key,value in old.SPEC.items():
        if key not in ('policy','fixed_snapshot_id','fixed_world_sha256'):assert new.SPEC[key]==value,key
    assert new.protocol_manifest()['body']['order']==old.protocol_manifest()['body']['order']
    assert new.SPEC['fixed_snapshot_id']!=old.SPEC['fixed_snapshot_id'] and new.SPEC['fixed_world_sha256']!=old.SPEC['fixed_world_sha256']
    with pytest.raises(ValueError):base.plan('a'*40,snapshot(),new.SPEC['fixed_world_sha256'])
    with pytest.raises(ValueError):new.plan('a'*40,dict(snapshot_id=old.SPEC['fixed_snapshot_id'],body=dict(world_sha256=old.SPEC['fixed_world_sha256'])))


@pytest.mark.parametrize('fault',['protocol','boolean_type','order','source','input','started'])
def test_new_plan_and_journal_cannot_change_or_resume(fault):
    frozen=new.plan('a'*40,snapshot());journal=new.initial_journal(frozen)
    if fault=='protocol':frozen['body']['protocol']['body']['spec']['fixed_required']=8
    elif fault=='boolean_type':frozen['body']['debugger_enabled']=0
    elif fault=='order':frozen['body']['cases'].reverse()
    elif fault=='source':frozen['body']['source_commit']='b'*40
    elif fault=='input':frozen['body']['snapshot_id']='c'*64
    else:journal[0]['status']='RUNNING'
    with pytest.raises(ValueError):new.execute(frozen,journal,identity=lambda:{},frozen_identity={},invoke=lambda _:0,grade=lambda *args:{},persist=lambda *args:None)


def test_counts_order_and_failure_denominators_are_reused_without_replacement():
    frozen=new.plan('a'*40,snapshot());journal=new.initial_journal(frozen);calls=[]
    def invoke(case):calls.append(case['case_id']);return 1 if len(calls)==1 else 0
    def grade(case,code):
        return dict(passed=code==0,controller_failure=False,integrity_verified=True,task_terminal_verified=True,
                    metrics=dict(lift_delta_m=.1,place_error_m=.01,final_tilt_deg=0),elapsed_s=100,errors=[])
    report,halt=new.execute(frozen,journal,identity=lambda:{'same':True},frozen_identity={'same':True},invoke=invoke,grade=grade,persist=lambda *args:None)
    assert halt is None and calls==[case['case_id'] for case in old.matrix('fixed')]
    assert report['planned']==report['recorded']==20 and report['backends']['native']['successes']==9
    assert report['backends']['native']['gate']=='PASS' and report['backends']['python']['successes']==10
    assert journal[0]['verdict']['passed'] is False and report['policy']==new.RUNNER_POLICY


def test_integrity_failure_keeps_remaining_cases_unrun_and_reports_incomplete():
    frozen=new.plan('a'*40,snapshot());journal=new.initial_journal(frozen)
    report,halt=new.execute(frozen,journal,identity=lambda:{},frozen_identity={},invoke=lambda _:0,
        grade=lambda *args:dict(passed=True,controller_failure=False,integrity_verified=False,errors=['missing stop']),persist=lambda *args:None)
    assert halt and report['recorded']==1 and report['unrun']==19
    assert all(value['gate']=='INCOMPLETE' for value in report['backends'].values())


def test_new_commands_keep_existing_full_profile_and_add_only_explicit_sensor_flags():
    for case in old.matrix('fixed')[:2]:
        original=base.command(case,Path('/out'),Path('/snapshot'),'python3')
        assert new.command(case,Path('/out'),Path('/snapshot'),'python3')==original+[
            '--sensor-implementation','serialized','--sensor-binding','absolute_sdf']


def sensor_fixture():
    source=b'<sdf version="1.9"><world name="test"><plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"/><model name="target"><pose>.52 0 .76 0 0 0</pose></model></world></sdf>'
    selection=dict(policy='sdk_sensor_selection_v2',implementation='serialized',library_path='/explicit/libgz-sim-sensors-system.so',sha256='c'*64)
    world,binding=bind_sensor_world(source,selection)
    frozen=dict(policy='pinned_sdk_sensor_runtime_v1',sdk_path='/sdk/gzserver',sdk_sha256='d'*64,selected_sensor=selection)
    config=dict(selected_sensor_runtime_before=frozen,sensor_implementation='serialized',sensor_binding='absolute_sdf',sensor_world_binding=binding)
    observed=dict(policy='owned_sdk_sensor_maps_v1',identity=dict(pid=123,parent=222,group=222,start_ticks=100,
        executable='/sdk/gzserver',state='S',tracer_pid=0),selected_sensor=selection,sdk_sha256='d'*64,
        observed_monotonic_s=1.,actual_process_maps=True,read_only=True,debugger_involved=False,process_signals_sent=False)
    result=dict(selected_sensor_runtime=dict(policy='full_capture_sensor_runtime_v1',frozen_runtime=frozen,observed_sdk=observed,
        verified=True,files_unchanged=True,errors=[]))
    spec=dict(sensor_implementation='serialized',sensor_binding='absolute_sdf',sensor_sha256='c'*64,sdk_sha256='d'*64,
              base_world_sha256=sha256(source).hexdigest(),fixed_world_sha256=sha256(world).hexdigest())
    return config,result,world,source,spec,deepcopy(frozen)


@pytest.mark.parametrize('fault',['none','no_expected','before','policy','library','missing_map','trace','trace_bool','dead',
                                 'owner','observed_time','changed_files','geometry','binding','path'])
def test_full_sensor_replay_requires_frozen_actual_untraced_identity_and_unchanged_world(fault):
    config,result,world,source,spec,expected=sensor_fixture()
    observed=result['selected_sensor_runtime']['observed_sdk']
    if fault=='no_expected':expected=None
    elif fault=='before':config['selected_sensor_runtime_before']=dict(expected,sdk_sha256='b'*64)
    elif fault=='policy':config['sensor_implementation']='stock'
    elif fault=='library':observed['selected_sensor']=dict(observed['selected_sensor'],sha256='f'*64)
    elif fault=='missing_map':result['selected_sensor_runtime']['observed_sdk']=None
    elif fault=='trace':observed['identity']['tracer_pid']=5
    elif fault=='trace_bool':observed['identity']['tracer_pid']=False
    elif fault=='dead':observed['identity']['state']='Z'
    elif fault=='owner':observed['identity']['group']=333
    elif fault=='observed_time':observed['observed_monotonic_s']=float('nan')
    elif fault=='changed_files':result['selected_sensor_runtime']['files_unchanged']=False
    elif fault=='geometry':
        world=world.replace(b'.52 0 .76',b'.55 0 .76');spec['fixed_world_sha256']=sha256(world).hexdigest();config['sensor_world_binding']['derived_world_sha256']=spec['fixed_world_sha256']
    elif fault=='binding':config['sensor_world_binding']['world_geometry_changed']=True
    elif fault=='path':config['sensor_world_binding']['selected_sensor_filename']='/other.so'
    assert bool(verify_full_capture_sensor(config,result,world,source,spec,expected))==(fault!='none')


def test_context_rejects_type_changes_even_when_python_equality_would_accept_them():
    context=new.protocol_manifest();context['body']['spec']['maximum_unverified_cleanup']=False
    with pytest.raises(ValueError):new.validate_context(context,snapshot())


def test_committed_v2_manifest_exactly_matches_generator_and_original_is_unchanged():
    assert json.loads((ROOT/'docs/regression_cohorts_v2.json').read_text())==new.protocol_manifest()
    assert json.loads((ROOT/'docs/regression_cohorts_v1.json').read_text())==old.protocol_manifest()


@pytest.mark.parametrize('mode',['plan','missing_qualification','inspection_failure'])
def test_new_cli_is_plan_only_or_refuses_before_any_dispatch(tmp_path,monkeypatch,mode):
    import run_sensor_fixed_regression as runner
    root=tmp_path/'repo';(root/'docs').mkdir(parents=True)
    (root/'docs/regression_cohorts_v2.json').write_text(json.dumps(new.protocol_manifest()))
    monkeypatch.setattr(runner,'ROOT',root)
    monkeypatch.setattr(runner.legacy,'git',lambda *args:'a'*40 if args[0]=='rev-parse' else '')
    monkeypatch.setattr(runner,'load_snapshot',lambda _:snapshot())
    calls=[]
    monkeypatch.setattr(runner.subprocess,'run',lambda *args,**kwargs:calls.append(args))
    def identity():raise RuntimeError('missing SDK identity')
    monkeypatch.setattr(runner,'runtime_identity',identity)
    args=['--output-dir',str(root/'artifacts/runs/check'),'--snapshot-file',str(tmp_path/'unused')]
    if mode!='plan':args+=['--execute']
    if mode=='inspection_failure':args+=['--readiness-native','/native','--readiness-python','/python']
    code=runner.main(args)
    assert code==(0 if mode=='plan' else 2) and calls==[]
    report=json.loads((root/'artifacts/runs/check/summary.json').read_text())
    assert report['planned']==report['unrun']==20 and report['attempted']==0
