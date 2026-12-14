"""Opt-in normal captures share sensor identity without changing frozen task rules."""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
import sys
import io
from types import SimpleNamespace as NS
import json
import pytest
from panda_manipulation import sensor_runtime as runtime

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import run_gazebo_physics_benchmark as physics
import run_mtc_gazebo_smoke as native
import run_shared_hand_python_smoke as python


def frozen_fixture(tmp_path):
    sdk=tmp_path/'sdk';sdk.write_bytes(b'SDK')
    library=tmp_path/runtime.SENSOR_NAME;library.write_bytes(b'sensor')
    selection=dict(policy='sdk_sensor_selection_v2',implementation='serialized',library_path=str(library),sha256=sha256(library.read_bytes()).hexdigest())
    return runtime.freeze_sensor_runtime(selection,sdk=sdk),library


def test_legacy_world_preparation_remains_byte_identical_and_has_no_observer():
    source=b'original world'
    assert runtime.prepare_capture_sensor(ROOT,source)==(source,None,None,None)
    with pytest.raises(ValueError):runtime.prepare_capture_sensor(ROOT,source,binding='absolute_sdf')


def test_observer_waits_for_startup_then_freezes_one_read_only_map(tmp_path,monkeypatch):
    frozen,library=frozen_fixture(tmp_path);calls=[]
    def read(*args):
        calls.append(True)
        if len(calls)==1:raise runtime.SensorRuntimePending('not mapped yet')
        return dict(selected_sensor=deepcopy(frozen['selected_sensor']),actual_process_maps=True)
    monkeypatch.setattr(runtime,'read_owned_sdk_sensor',read)
    observer=runtime.SensorRuntimeObserver(frozen)
    observer.tick(tmp_path/'log',123,{},0.);observer.tick(tmp_path/'log',123,{},.1)
    assert len(calls)==1 and not observer.errors and observer.observation is None
    observer.tick(tmp_path/'log',123,{},.2);observer.tick(tmp_path/'log',123,{},1.)
    report=observer.report();assert report['verified'] and len(calls)==2
    library.write_bytes(b'changed')
    assert not observer.report()['verified'] and not observer.report()['files_unchanged']


def test_wrong_identity_is_not_polled_until_it_looks_successful(tmp_path,monkeypatch):
    frozen,_=frozen_fixture(tmp_path);calls=[]
    def read(*args):calls.append(True);raise ValueError('wrong sensor map')
    monkeypatch.setattr(runtime,'read_owned_sdk_sensor',read)
    observer=runtime.SensorRuntimeObserver(frozen)
    observer.tick(tmp_path/'log',123,{},0.);observer.tick(tmp_path/'log',123,{},1.)
    assert calls==[True] and not observer.report()['verified'] and 'wrong sensor map' in observer.errors


@pytest.mark.parametrize('fault',['health','ack','sdk_exit','group','missing'])
def test_all_native_service_captures_keep_strict_sdk_exit_not_only_cancel_probes(fault):
    health=dict(verified=True);cleanup=dict(residual_owned_group=False,gazebo_stop_service=dict(acknowledged=True,clean_exit_observed=True))
    assert native.native_service_shutdown_verified(health,cleanup)
    if fault=='health':health['verified']=False
    elif fault=='ack':cleanup['gazebo_stop_service']['acknowledged']=False
    elif fault=='sdk_exit':cleanup['gazebo_stop_service']['clean_exit_observed']=False
    elif fault=='group':cleanup['residual_owned_group']=True
    else:cleanup.pop('gazebo_stop_service')
    assert not native.native_service_shutdown_verified(health,cleanup)


@pytest.mark.parametrize('backend',['native','python'])
@pytest.mark.parametrize('mode',['not_strict','debugger','binding_without_selection'])
def test_incompatible_sensor_capture_cannot_launch(tmp_path,monkeypatch,backend,mode):
    monkeypatch.setattr(physics.subprocess,'Popen',lambda *args,**kwargs:pytest.fail('launched'))
    args=['--output-dir',str(tmp_path/'capture')]
    if mode=='binding_without_selection':args+=['--sensor-binding','absolute_sdf']
    else:args+=['--sensor-implementation','serialized']
    if mode=='debugger':args+=['--require-clean-shutdown','--debug-gazebo']
    if backend=='native':args+=['--native-services']
    with pytest.raises(SystemExit) as error:
        if backend=='native':native.main(args)
        else:
            monkeypatch.setattr(sys,'argv',['runner']+args);python.main()
    assert error.value.code==2


def test_full_collectors_delegate_to_same_binder_and_observer():
    for name in ('run_shared_hand_python_smoke.py','run_mtc_gazebo_smoke.py'):
        source=(ROOT/'scripts'/name).read_text()
        assert 'sensor_runtime.prepare_capture_sensor(' in source
        assert 'selected_sensor_runtime_before' in source and "'selected_sensor_runtime'" in source
    assert 'SensorRuntimeObserver' in (ROOT/'scripts/run_gazebo_physics_benchmark.py').read_text()
    assert 'SensorRuntimeObserver' in (ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()


def test_physics_runner_cannot_mix_sensor_identity_with_non_native_or_debugger(tmp_path):
    with pytest.raises(ValueError):physics.run_trial(1,240.,tmp_path,selected_sensor_runtime={})
    with pytest.raises(ValueError):physics.run_trial(1,240.,tmp_path,require_clean_shutdown=True,show_gazebo_gui=True,selected_sensor_runtime={})


@pytest.mark.parametrize('wrong_map',[False,True])
def test_python_trial_runtime_gate_cannot_be_hidden_by_physical_success(tmp_path,monkeypatch,wrong_map):
    import python_execution_lifecycle as lifecycle
    frozen,_=frozen_fixture(tmp_path)
    stream=io.StringIO('physical success\n')
    process=NS(pid=123,stdout=stream,returncode=0,poll=lambda:None)
    class Selector:
        def register(self,*args):pass
        def select(self,timeout):return [(NS(fileobj=stream),1)]
        def close(self):pass
    def read(*args):
        if wrong_map:raise ValueError('actual library mismatch')
        return dict(selected_sensor=deepcopy(frozen['selected_sensor']),actual_process_maps=True)
    monkeypatch.setattr(runtime,'read_owned_sdk_sensor',read)
    monkeypatch.setattr(physics,'stop_gazebo_world',lambda *args:None)
    monkeypatch.setattr(physics.subprocess,'Popen',lambda *args,**kwargs:process)
    monkeypatch.setattr(physics.selectors,'DefaultSelector',Selector)
    monkeypatch.setattr(physics,'parse_validation',lambda line:dict(final_state='SUCCESS'))
    monkeypatch.setattr(physics,'merge_perception_validation',lambda physical,*args:physical)
    monkeypatch.setattr(physics,'validation_to_row',lambda *args:dict(final_state='SUCCESS',reason='physical success'))
    monkeypatch.setattr(lifecycle,'finish_launch',lambda *args,**kwargs:dict(
        cleanup=dict(residual_owned_group=False),shutdown_health=dict(verified=True),strict_shutdown_verified=True))
    row=physics.run_trial(1,240.,tmp_path,require_clean_shutdown=True,selected_sensor_runtime=frozen)
    assert row['selected_sensor_runtime']['verified'] is not wrong_map
    assert row['final_state']==('FAILED' if wrong_map else 'SUCCESS')
    if wrong_map:assert 'actual library mismatch' in row['reason']


def test_new_pair_keeps_original_limits_but_does_not_rewrite_old_frozen_inputs():
    protocol=json.loads((ROOT/'docs/protocols/full_sensor_normal_pair_v1.json').read_text())
    assert protocol['computation_budget_s']==40 and protocol['outer_timeout_s']==240
    assert protocol['minimum_lift_m']==.05 and protocol['maximum_place_error_m']==.05 and protocol['maximum_final_tilt_deg']==15
    assert protocol['stop_exit_wait_s']==5 and protocol['old_frozen_protocol_modified'] is False
    assert [case['backend'] for case in protocol['cases']]==['native','python']
    from panda_manipulation.fixed_regression import SPEC
    assert protocol['source_snapshot_id']!=SPEC['fixed_snapshot_id']
    assert protocol['derived_world_sha256']!=SPEC['fixed_world_sha256']
