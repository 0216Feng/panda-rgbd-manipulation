from copy import deepcopy
import json

import pytest

from panda_manipulation import carry_contact_window as window


def message(with_wrench=True):
    return dict(header=dict(frame_id='',stamp=dict(sec=1,nanosec=0)),contacts=[
        dict(collision1=dict(name='panda::panda_leftfinger::collision'),
             collision2=dict(name='target_cube::target_link::collision'),
             positions=[dict(x=.1,y=.2,z=.3)],normals=[dict(x=0.,y=1.,z=0.)],depths=[.001],
             wrenches=[dict(header=dict(frame_id=''),body_1_name=dict(data='finger'),
                 body_2_name=dict(data='target'),body_1_wrench=dict(force=dict(x=float('nan'),y=1.,z=0.)))]
             if with_wrench else [])])


def action(stage='ompl_to_pre_place', center=8., *, drift=True):
    return dict(stage=stage,accepted_monotonic_s=center-1.,completed_monotonic_s=center+.02 if drift else center,
        goal_uuid=list(range(16)),loaded_transfer_watch=dict(trigger=dict(monotonic_s=center) if drift else None))


def collect(stage='ompl_to_pre_place',center=8.,*,drift=True):
    capture=window.Capture()
    capture.stage(stage,'executing',center-3.)
    for i in range(150):
        capture.observe(message(),center-4.+i*.03,10**9+i)
    capture.stage('next_stage','executing',center+.48)
    return capture,dict(arm_action_deadline_events=[action(stage,center,drift=drift)])


@pytest.mark.parametrize('drift',[True,False])
def test_raw_window_is_bound_to_action_and_does_not_invent_frames(drift):
    capture,task=collect(drift=drift)
    result=capture.report(task,9.)
    assert not window.readback_errors(result,task)
    row,=result['windows']
    assert row['center_kind']==('watch_trigger' if drift else 'action_terminal')
    assert row['summary']['raw_wrench_header_frames']==['']
    assert row['summary']['packets_with_positions']==len(row['packets'])
    assert row['summary']['packets_with_normals']==len(row['packets'])
    assert row['summary']['packets_with_depths']==len(row['packets'])
    raw=row['packets'][0]['data']['contacts'][0]['wrenches'][0]
    assert raw['body_1_wrench']['force']['x']=={'nonfinite_float':'nan'}
    assert row['start_s']==7.25 and row['end_s']==8.25 and not result['execution_modified']


@pytest.mark.parametrize('damage',['uuid','clocks','raw','summary','scope','lost_window','eviction'])
def test_reader_refuses_relabelled_or_incomplete_evidence(damage):
    capture,task=collect()
    result=capture.report(task,9.)
    row=result['windows'][0]
    if damage=='uuid':row['goal_uuid'][0]=99
    elif damage=='clocks':row['center_s']+=.1
    elif damage=='raw':row['packets'][0]['data']['contacts'][0]['depths']=[0.]
    elif damage=='summary':row['summary']['before_packets']=0
    elif damage=='scope':result['transferred_world_torque_verified']=True
    elif damage=='eviction':row['coverage'].update(last_evicted_s=row['center_s'],capacity_evictions=1)
    else:result['windows']=[]
    assert window.readback_errors(result,task)


def test_capacity_refusal_is_explicit_and_never_claims_complete(monkeypatch):
    monkeypatch.setitem(window.SPEC,'maximum_packets',3)
    capture,task=collect()
    result=capture.report(task,9.)
    row,=result['windows']
    assert row['coverage']['capacity_evictions']>0
    assert 'retained window overlaps evicted contact receipts' in row['errors']
    assert window.readback_errors(result,task)


def test_high_rate_eviction_preserves_complete_recent_window():
    capture=window.Capture();capture.stage('ompl_to_pre_place','executing',4.)
    data=message()
    for index in range(1800):
        capture.observe(data,4.+index/400.,10**9+index)
    task=dict(arm_action_deadline_events=[action()])
    report=capture.report(task,8.5)
    row,=report['windows']
    assert row['coverage']['capacity_evictions']>0 and row['coverage']['last_evicted_s']<row['start_s']
    assert len(row['packets'])==401 and not row['errors']
    assert not window.readback_errors(report,task)


def test_collector_keeps_passive_report_separate_from_contact_policy(tmp_path):
    import run_shared_hand_python_smoke as collector
    capture,task=collect()
    assert 'contact_errors' not in collector.main.__code__.co_varnames
    assert callable(collector.contact_errors)
    assert not collector.carry_contact_report(tmp_path,task)['complete']
    directory=tmp_path/'trial_001_telemetry_fixture';directory.mkdir()
    (directory/'carry_contacts.json').write_text(json.dumps(capture.report(task,9.)))
    result=collector.carry_contact_report(tmp_path,task)
    assert result['complete'] and result['windows']==1 and len(result['trace_sha256'])==64


def test_multiple_stages_and_contact_absence_are_distinct():
    capture,task=collect(window.ALIGNMENT,center=8.)
    capture.stage('ompl_to_pre_place','executing',9.)
    for i in range(40):
        capture.observe(dict(header={},contacts=[]),9.+i*.03,10**9+i)
    task['arm_action_deadline_events'].append(action(center=9.8))
    result=capture.report(task,10.4)
    assert not window.readback_errors(result,task)
    assert len(result['windows'])==2 and result['windows'][1]['summary']['nonempty_contact_packets']==0
    assert result['windows'][1]['summary']['packets_with_raw_wrenches']==0
    earlier=capture.report(task,9.81)
    assert window.readback_errors(earlier,task)


def test_repeated_stage_does_not_replace_prior_contact_data():
    capture,task=collect()
    before=deepcopy(capture.report(task,9.)['windows'][0]['packets'])
    capture.stage('ompl_to_pre_place','executing',10.)
    result=capture.report(task,11.)
    assert result['windows'][0]['packets']==before
    assert window.readback_errors(result,task)


def test_stationary_window_has_no_goal_and_binds_calibrated_owner():
    from panda_manipulation.loaded_hold_probe import POLICY
    capture=window.Capture()
    capture.stage(window.HOLD,'observing',5.)
    for i in range(60):
        capture.observe(message(),5.+i*.025,10**9+i)
    capture.stage(window.HOLD,'observed',6.5)
    task=dict(loaded_hold_probe_policy=POLICY,
        loaded_reverse_execution_audits=[dict(stationary_hold=dict(started_monotonic_s=5.,
            completed_monotonic_s=6.5,source_event_sequence=7))])
    result=capture.report(task,7.)
    assert not window.readback_errors(result,task)
    row,=result['windows']
    assert row['goal_uuid'] is None and row['center_kind']=='stationary_hold_midpoint'
    assert row['center_s']==5.75 and len(row['packets'])==60 and row['source_event_sequence']==7
    row['source_event_sequence']=8
    assert window.readback_errors(result,task)


def test_previous_action_only_scope_still_replays():
    capture,task=collect()
    result=capture.report(task,9.)
    result.update(policy=window.PREVIOUS_POLICY,spec=deepcopy(window.PREVIOUS_SPEC))
    assert not window.readback_errors(result,task)


def high_rate_hold():
    from panda_manipulation.loaded_hold_probe import POLICY
    capture=window.Capture();capture.stage(window.HOLD,'observing',5.)
    payload=message()
    for i in range(1400):
        capture.observe(payload,5.+i/1000.,10**9+i)
    capture.stage(window.HOLD,'observed',6.5)
    capture.observe(payload,6.55,10**9+1450)
    task=dict(loaded_hold_probe_policy=POLICY,
        loaded_reverse_execution_audits=[dict(stationary_hold=dict(started_monotonic_s=5.,
            completed_monotonic_s=6.5,source_event_sequence=7))])
    return capture,task


def test_v4_reserves_capacity_for_full_hold_and_closes_without_action_grace():
    capture,task=high_rate_hold()
    result=capture.report(task,7.)
    row,=result['windows']
    assert len(row['packets'])==1400 and row['coverage']['capacity_evictions']==0
    assert len(capture.buffers[window.HOLD]['rows'])==1400
    assert not window.readback_errors(result,task)
    result.update(policy=window.FIRST_HOLD_POLICY,spec=deepcopy(window.FIRST_HOLD_SPEC))
    assert window.readback_errors(result,task)
    assert window.capacity(window.SPEC,'ompl_to_pre_place')==window.capacity(window.FIRST_HOLD_SPEC,'ompl_to_pre_place')


def test_previous_full_stationary_window_still_replays_under_original_budget():
    capture=window.Capture();capture.stage(window.HOLD,'observing',5.)
    for i in range(75):capture.observe(message(),5.+i*.02,10**9+i)
    task=dict(loaded_hold_probe_policy='stationary_loaded_hold_v1',loaded_reverse_execution_audits=[dict(
        stationary_hold=dict(started_monotonic_s=5.,completed_monotonic_s=6.5,source_event_sequence=7))])
    result=capture.report(task,7.)
    result.update(policy=window.FIRST_HOLD_POLICY,spec=deepcopy(window.FIRST_HOLD_SPEC))
    assert not window.readback_errors(result,task)
