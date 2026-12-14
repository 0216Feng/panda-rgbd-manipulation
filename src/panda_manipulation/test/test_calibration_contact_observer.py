"""Passive bounds, raw evidence replay, source purpose and no hidden actuation."""
import ast
from copy import deepcopy
import importlib.util
import json
import symtable
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import calibration_contact_observer as observer, calibration_contact_probe as protocol
from panda_manipulation import resumable_experiment as flow
from test_calibration_refresh_stress import trigger

ROOT = Path(__file__).resolve().parents[3]


def contacts(frame=''):
    wrench = dict(header=dict(frame_id=frame, stamp=dict(sec=1, nanosec=5)),
        body_1_name=dict(data='target_cube::target_link'), body_2_name=dict(data='panda::panda_leftfinger'),
        body_1_wrench=dict(force=dict(x=1., y=0., z=0.), torque=dict(x=0., y=.1, z=0.)))
    return dict(header=dict(frame_id='', stamp=dict(sec=1, nanosec=5)), contacts=[dict(wrenches=[wrench])])


def capture():
    value = observer.Capture()
    for i, stream in enumerate(('pose', 'joints', 'contacts')):
        value.observe(stream, contacts() if stream=='contacts' else dict(original_header='kept'), 9.9+i*.01, 990000000)
    value.observe('progress', trigger(), 10.01, 1010000000)
    for i, stream in enumerate(('pose', 'joints', 'contacts')):
        value.observe(stream, contacts() if stream=='contacts' else dict(original_header='kept'), 10.1+i*.01, 1100000000)
    return value


def test_raw_window_first_checkpoint_replay_and_unknown_frame_are_not_world_torque():
    value = capture(); report = value.report(12.02); before = deepcopy(report)
    assert observer.readback_errors(report, dict(calibration_stress_checkpoints=[trigger()])) == []
    assert report['counts'] == dict(pose=2, joints=2, contacts=2, progress=1, disturbance=0)
    summary = observer.raw_contact_summary(report)
    assert summary['packets_with_raw_wrenches'] == 2 and summary['raw_wrench_header_frames'] == ['']
    assert 'target_cube::target_link' in summary['raw_wrench_body_names']
    assert not summary['contact_frame_verified'] and not summary['transferred_world_torque_verified']
    assert report == before
    assert not report['execution_modified'] and not report['qualification_passed']


@pytest.mark.parametrize('fault', ('stale', 'second', 'applied', 'wrong_policy'))
def test_unfresh_or_second_transaction_does_not_open_a_recording_window(fault):
    value = trigger()
    if fault=='stale': value['started_monotonic_s']=9.
    elif fault=='second': value['transaction']=2
    elif fault=='applied': value['model_applied']=True
    else: value['refresh_policy']='none'
    recorder = observer.Capture(); recorder.observe('progress', value, 10.01, 1010000000)
    assert recorder.trigger is None and recorder.report(12.1)['errors']


def test_only_latest_pretrigger_packets_are_retained_and_window_never_extends():
    value = observer.Capture()
    for i in range(50): value.observe('pose', dict(i=i), 9.+i*.01, 900000000)
    value.observe('progress', trigger(), 10.01, 1010000000)
    assert value.packets[0]['data']==dict(i=49)
    value.observe('pose', dict(outside=True), 12.02, 3020000000)
    value.observe('progress', dict(trigger(),transaction=2), 12.03, 3030000000)
    assert value.finished and len(value.packets)==2


@pytest.mark.parametrize('fault', ('capacity', 'bytes', 'depth', 'leaves', 'clock', 'bad_clock'))
def test_capacity_and_malformed_data_fail_closed_without_truncating_a_success(fault, monkeypatch):
    value = capture()
    if fault=='capacity': monkeypatch.setitem(observer.SPEC, 'maximum_packets_per_stream', 2)
    elif fault=='bytes': monkeypatch.setitem(observer.SPEC, 'maximum_encoded_bytes', value.bytes)
    data = {}; wall=10.2; ros=1200000000
    if fault=='depth':
        for _ in range(20): data=dict(nested=data)
    elif fault=='leaves': data=dict(values=[0]*20001)
    elif fault=='clock': wall=10.05
    elif fault=='bad_clock': ros=True
    value.observe('contacts', data, wall, ros)
    assert value.finished and value.report(12.1)['errors']


def test_nonfinite_effort_readings_are_explicit_not_silently_zeroed_and_replayable():
    value = capture(); value.observe('joints', dict(effort=[float('nan'),float('inf'),-float('inf')]),10.3,1300000000)
    report = value.report(12.1)
    assert report['packets'][-1]['data']['effort']==[dict(nonfinite_float=v) for v in ('nan','+inf','-inf')]
    json.dumps(report, allow_nan=False)
    assert observer.readback_errors(report, dict(calibration_stress_checkpoints=[trigger()]))==[]


@pytest.mark.parametrize('fault', ('frame_claim', 'task_checkpoint', 'packet_order', 'missing_stream', 'count', 'timestamp', 'window', 'spec'))
def test_independent_reader_rejects_unbound_incomplete_or_promoted_evidence(fault):
    report = capture().report(12.1); task=dict(calibration_stress_checkpoints=[trigger()])
    if fault=='frame_claim': report['contact_frame_verified']=True
    elif fault=='task_checkpoint': task['calibration_stress_checkpoints'][0]['transaction']=2
    elif fault=='packet_order': report['packets'][-2:]=reversed(report['packets'][-2:])
    elif fault=='missing_stream': report['packets']=[p for p in report['packets'] if p['stream']!='contacts']
    elif fault=='count': report['counts']['pose']=0
    elif fault=='timestamp': report['packets'][-1]['receipt_ros_ns']=True
    elif fault=='window': report['completed_monotonic_s']=10.2
    else: report['spec']['window_s']=3.
    assert observer.readback_errors(report,task)


def test_probe_denominator_and_purpose_are_new_not_a_closed_matrix_extension():
    from panda_manipulation import native_refresh_diagnostic as natural
    frozen=protocol.plan('a'*40,'1'*32); before=deepcopy(frozen)
    assert len(frozen['body']['sources'])==len(frozen['body']['tasks'])==1
    assert frozen['body']['stress_profile']=='refresh_y015nm_050ms_v1'
    unit=frozen['body']['sources'][0]; binding=protocol.source_capture_binding(frozen,unit['scene_id'])
    assert binding['policy']==protocol.POLICY and binding['passive_observer_enabled'] is True
    assert binding['qualification_input_allowed'] is False and binding['unmodified_operation'] is False
    with pytest.raises(ValueError): natural.initial_journal(frozen)
    altered=deepcopy(frozen); altered['body']['sources'].append(deepcopy(unit))
    with pytest.raises(ValueError): protocol.source_capture_binding(altered,unit['scene_id'])
    assert frozen==before


def test_actual_collector_flag_is_opt_in_and_raw_callback_has_no_publish_or_service():
    path=ROOT/'scripts/run_mtc_gazebo_smoke.py'; tree=ast.parse(path.read_text())
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='passive')
    attributes={n.attr for n in ast.walk(method) if isinstance(n,ast.Attribute)}
    assert not attributes.intersection({'publish','call_async','send_goal_async','create_client','create_publisher'})
    text=path.read_text()
    assert "parser.add_argument('--observe-calibration-contact',action='store_true'" in text
    reader=(ROOT/'scripts/run_fixed_regression.py').read_text()
    assert 'allow_calibration_contact=False' in reader and 'passive observation cannot qualify an existing cohort' in reader


def test_new_observer_does_not_shadow_existing_contact_validator_and_preserves_prefix_in_finally():
    text=(ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()
    scope=next(child for child in symtable.symtable(text,'collector','exec').get_children() if child.get_name()=='main')
    assert scope.lookup('contact_errors').is_global()
    tree=ast.parse(text)
    preservation=[node for node in ast.walk(tree) if isinstance(node,ast.Try) and any(
        isinstance(child,ast.Constant) and child.value=='calibration_contact_receipts.json'
        for statement in node.finalbody for child in ast.walk(statement))]
    assert preservation


def test_capture_source_allowlist_and_task_command_use_declared_fresh_purpose(tmp_path):
    spec=importlib.util.spec_from_file_location('passive_probe_cli',ROOT/'scripts/run_calibration_contact_probe.py')
    cli=importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
    frozen=cli.declaration(dict(source_commit='a'*40,dirty=''),'1'*32)
    command=cli.task_command(tmp_path,frozen)
    assert command.count('--observe-calibration-contact')==1
    assert command[command.index('--calibration-refresh-stress-profile')+1]=='refresh_y015nm_050ms_v1'
    assert command[command.index('--controlled-target-snapshot-file')+1]==str(tmp_path/'source/snapshot.json')
    import capture_controlled_rgbd_snapshot as source
    acquisition=frozen['body']['acquisition_plan']; unit=acquisition['body']['sources'][0]
    assert source.planned_source_binding(acquisition,unit['scene_id'],'a'*40)==protocol.source_capture_binding(acquisition,unit['scene_id'])


@pytest.mark.parametrize('allow,config', (
    (False, dict(observe_calibration_contact=True)),
    (True, dict(observe_calibration_contact=True,native_calibration_refresh_policy='none')),
    (True, dict(observe_calibration_contact=True,native_calibration_refresh_policy='native_unapplied_suffix_refresh_v1',
        calibration_contact_observer_policy='wrong',calibration_contact_base_scope='wrong',scope=observer.SCOPE)),
))
def test_actual_fixed_reader_refuses_instrumented_or_wrong_scope_capture(tmp_path,allow,config):
    import run_fixed_regression as reader
    for name,value in (('result.json',{}),('experiment_config.json',config),('source_manifest.json',{}),('cleanup.json',{})):
        flow.atomic(tmp_path/name,value)
    actual=reader.grade_capture(tmp_path,'native','a'*40,{},allow_native_refresh=True,allow_calibration_contact=allow)
    assert not actual['passed'] and not actual['integrity_verified']
    assert any('passive' in message for message in actual['errors'])


@pytest.mark.parametrize('failed_group', ('source','task'))
def test_probe_known_terminal_failure_never_dispatches_a_replacement(tmp_path,monkeypatch,failed_group):
    spec=importlib.util.spec_from_file_location('passive_probe_execution',ROOT/'scripts/run_calibration_contact_probe.py')
    cli=importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
    runtime=dict(source_commit='a'*40,dirty=''); frozen=cli.declaration(runtime,'1'*32)
    monkeypatch.setattr(cli.old,'runtime_identity',lambda:deepcopy(runtime))
    monkeypatch.setattr(cli,'owned_processes',lambda _:[])
    calls=[]
    def run(command,cwd,output,log,tag,pause):
        calls.append(output.name); output.mkdir()
        flow.atomic(output/'result.json',dict(final_state='FAILED' if output.name==failed_group else 'SUCCESS'))
        return dict(return_code=1 if output.name==failed_group else 0,cancelled=False,
            cleanup=dict(forced=False,remaining=[]))
    def grade_source(*args,**kwargs):
        return dict(passed=failed_group!='source',integrity_verified=True,errors=['source failed'] if failed_group=='source' else [],
            input_binding=dict(context={}))
    def grade_task(*args,**kwargs):return dict(passed=False,integrity_verified=True,errors=['task failed'])
    monkeypatch.setattr(cli,'run_collector',run);monkeypatch.setattr(cli.old,'grade_source_capture',grade_source)
    monkeypatch.setattr(cli.old,'load_snapshot',lambda _:{});monkeypatch.setattr(cli.old.reader,'grade_capture',grade_task)
    signals=NS(mode=None,reason=None)
    assert cli.execute(tmp_path,frozen,signals)==1
    before=(tmp_path/'result.json').read_bytes()
    assert cli.execute(tmp_path,frozen,signals)==1
    assert calls==(['source'] if failed_group=='source' else ['source','task'])
    assert (tmp_path/'result.json').read_bytes()==before
