"""Synthetic ledger composition tests, never physical fault samples."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
import yaml

import panda_manipulation.native_source_fault as fault

ROOT = Path(__file__).resolve().parents[3]


def ledger(monkeypatch, profile):
    for name in ('probe_errors', 'hand_errors', 'preclose_errors', 'guard_errors', 'stationarity_errors',
                 'disturbance_lifecycle_errors', 'authority_representation_errors'):
        monkeypatch.setattr(fault, name, lambda *args, **kwargs: [])
    historical = json.loads((ROOT/'artifacts/baselines/native_probe_repair_20261005/force8/result.json').read_text())
    raw = historical['native_result']['native_recovery_rollback']['source_yaml']
    expected = yaml.safe_load(raw)
    names = [f'panda_joint{i}' for i in range(1, 8)]+['panda_finger_joint1', 'panda_finger_joint2']
    feedback = dict(joint_names=names, positions=[0.]*7+[.035, .035], velocities=[0.]*9,
                    header_age_s=.01, receipt_age_s=.01)
    absent, timeout = profile=='source_absent_v1', profile=='source_timeout_v1'
    gid = 'a'*32
    source = dict(state='FAILED_CLOSED', profile=profile, reason=fault.PROFILES[profile], service=fault.SERVICE,
                  source_components=1023, restart_required=True, rollback_applied=False, motion_continued=False,
                  opened_monotonic_s=100., requested_monotonic_s=100.1, failed_monotonic_s=102.11,
                  response_monotonic_s=0. if absent or timeout else 100.3, wall_s=2. if absent or timeout else .2,
                  client_gid='b'*32, request_header_gid=gid, identity_policy='fastrtps_8_4_3_response_reader_v1',
                  request_sequence=0 if absent else 1, service_available=not absent,
                  request_submitted=not absent, pending_request_removed=timeout, expected_yaml=raw,
                  open_result=dict(stage='gripper_recovery_open', action_status=4, error_code=0, success=True,
                                   action_failure_promoted=False, measured_feedback=deepcopy(feedback)),
                  stopped_feedback=deepcopy(feedback))
    result = dict(final_state='FAILED', failure_reason=fault.PROFILES[profile], native_source_fault_profile=profile,
                  native_source_failure_handled=True, native_source_failure=source, native_recovery_attempt=0,
                  native_runtime_recovery_completed=False, native_recovery_original=None, native_recovery_retreat=None,
                  native_recovery_refresh=None, native_recovery_stationarity_acknowledged=False,
                  payload_contact_phase='ATTACHED_LIFT', trajectory_validation_passed=True,
                  native_recovery_policy='native_failed_lift_recovery_v1', total_execution_scene_readback_count=12,
                  execution_scene_readback_count=12, native_recovery_planned_at=0., native_recovery_plan_completed_at=0.,
                  native_recovery_stopped_at=0., native_payload_probe_observations=[dict(started_monotonic_s=98.,
                    evaluated_monotonic_s=99.5)])
    ready = dict(policy=fault.POLICY, event='READY', profile=profile, service=fault.SERVICE, authority_modified=False,
                 server_created=not absent, error='', pid=42, monotonic_s=90.)
    events = [ready]
    if not absent:
        mutated = deepcopy(expected)
        if profile=='source_diff_v1': mutated['is_diff']=True
        if profile=='source_acm_v1':
            acm=mutated['allowed_collision_matrix']
            i,j=acm['entry_names'].index('target_cube'),acm['entry_names'].index('panda_link1')
            acm['entry_values'][i]['enabled'][j]=acm['entry_values'][j]['enabled'][i]=True
        for kind, clock in [('REQUEST',100.15),('AUTHORITY',100.2),('RESPONSE',102.8 if timeout else 100.25)]:
            events.append(dict(ready,event=kind,monotonic_s=clock,components=1023,request_header_gid=gid,request_sequence=1,
                               source_yaml=raw,response_yaml=yaml.safe_dump(mutated)))
    authority=dict(components=1023,scene_write=False,controller_command=False,requested_monotonic_s=103.,
                   received_monotonic_s=103.01,wall_s=.01,observed_yaml=raw)
    disturbance=[dict(monotonic_ns=98010000000),{},dict(monotonic_ns=99000000000)]
    return result,profile,dict(joint_names=names),dict(final_state='FAILED',pipeline_state='FAILED'),events,authority,disturbance


@pytest.mark.parametrize('profile', list(fault.PROFILES))
def test_exact_declared_source_fault_composition(monkeypatch, profile):
    assert not fault.readback_errors(*ledger(monkeypatch, profile))


@pytest.mark.parametrize('damage', ['promoted','reason','replanned','rolled_back','continued','open_status',
    'moving','stale','gid','sequence','mutation','authority','fixture_error','deadline','late_consumed','pending',
    'component','wrong_owner','recovery','wrench_clock'])
def test_source_fault_evidence_rejects_boundary_damage(monkeypatch, damage):
    args=ledger(monkeypatch,'source_timeout_v1')
    result,_,_,physical,events,authority,disturbance=args
    source=result['native_source_failure']
    if damage=='promoted': physical['final_state']='SUCCESS'
    elif damage=='reason': result['failure_reason']='other'
    elif damage=='replanned': result['native_recovery_planned_at']=1.
    elif damage=='rolled_back': source['rollback_applied']=True
    elif damage=='continued': source['motion_continued']=True
    elif damage=='open_status': source['open_result']['action_status']=6
    elif damage=='moving': source['stopped_feedback']['velocities'][0]=.03
    elif damage=='stale': source['stopped_feedback']['receipt_age_s']=.2
    elif damage=='gid': events[1]['request_header_gid']='b'*32
    elif damage=='sequence': events[1]['request_sequence']=2
    elif damage=='mutation': events[-1]['response_yaml']='{}'
    elif damage=='authority': authority['requested_monotonic_s']=100.
    elif damage=='fixture_error': events.append(dict(events[-1],event='ERROR'))
    elif damage=='deadline': source['wall_s']=2.051
    elif damage=='late_consumed': source['response_monotonic_s']=102.8
    elif damage=='pending': source['pending_request_removed']=False
    elif damage=='component': source['source_components']=True
    elif damage=='wrong_owner': authority['observed_yaml']='{}'
    elif damage=='recovery': result['native_runtime_recovery_completed']=True
    elif damage=='wrench_clock': disturbance[-1]['monotonic_ns']=100000000000
    assert fault.readback_errors(*args)


def test_runtime_fault_capture_preserves_failure_and_guards_default_scope():
    collector=(ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()
    native=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert "source_observer = RollbackStationarityObserver() if source_fault_capture else None" in collector
    assert "source_fault_capture or errors else 'SUCCESS'" in collector
    assert 'source_fault_errors(result, args.native_source_fault_profile' in collector
    assert 'native_source_failure_handled_ && !controller_stop_unconfirmed_' in native
    assert 'native_recovery_attempt_ == 0 && payload_contact_phase_ == "ATTACHED_LIFT"' in native
