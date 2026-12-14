from copy import deepcopy
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.hand_stop_feedback import HandStopFeedback, probe_errors, stop_errors, PROBE_SPEC, probe_motion_feedback
from panda_manipulation.hand_cancellation import POLICY as CANCEL_POLICY
from panda_manipulation.shared_hand_execution import command, audit_samples
from test_shared_hand_execution import evidence, ARM_JOINTS, JOINTS
from test_home_feedback import HOME


def pipeline():
    result = evidence()
    result['gripper_command_history'] = result['gripper_command_history'][:1]
    entry = result['gripper_command_history'][0]
    feedback = entry['path_audit']['measured_feedback']
    feedback['positions'][-2:] = [.04, .04]
    entry.update(command([.04, .04], .035))
    samples = audit_samples(feedback['positions'], .035)
    entry['path_audit'].update(samples=samples, validated_samples=len(samples))
    result['gripper_execution_results'] = [dict(stage='gripper_open', success=False, action_failure_promoted=False)]
    result.update(final_state='FAILED', execute_trajectories=True, visualize_only_execution=False,
                  shared_hand_cancel_probe_contract=deepcopy(PROBE_SPEC),
                  shared_hand_cancel_probe_observation=dict(start_fingers=[.04, .04], positions=HOME + [.039, .039],
                      velocities=[0.] * 9, displacement_m=[.04-.039, .04-.039],
                      header_age_s=.01, receipt_age_s=.01, elapsed_s=.5),
                  shared_hand_cancel_probe=True, shared_hand_stop_unconfirmed=False,
                  failure_reason='gripper_open: development hand cancellation probe',
                  steps=[dict(step='gripper_open', success=False)],
                  shared_hand_cancellations=[dict(policy=CANCEL_POLICY, requested=True,
                      stage='gripper_open', original_reason='development hand cancellation probe',
                      goal_uuid=list(range(16)), ack_return_code=0, ack_goal_uuids=[list(range(16))],
                      acknowledged=True, terminal_status=5, ack_wait_s=5., terminal_wait_s=5.,
                      ack_elapsed_s=.01, terminal_elapsed_s=.02, transport_errors=[], verified=True)])
    return result


def observed():
    audit = HandStopFeedback()
    audit.on_result(pipeline(), 10.)
    for i in range(6):
        stamp_ns = 1000000000 + i * 150000000
        message = NS(name=ARM_JOINTS + JOINTS, position=HOME + [.039, .039], velocity=[0.] * 9,
                     header=NS(stamp=NS(sec=stamp_ns // 1000000000, nanosec=stamp_ns % 1000000000)))
        audit.on_joint(message, 10. + .15 * i, stamp_ns * 1e-9 + .01)
    return audit


def test_independent_window_passes_only_after_expected_failed_task_and_actual_finger_motion():
    report = observed().result(11.)
    assert report['final_state'] == 'SUCCESS' and stop_errors(report) == []
    assert report['pipeline_state'] == 'FAILED' and report['execution_modified'] is False
    json.dumps(report, allow_nan=False)


@pytest.mark.parametrize('field,value', [('shared_hand_stop_unconfirmed', True),
    ('final_state', 'SUCCESS'), ('shared_hand_cancel_probe', False),
    ('execute_trajectories', False), ('failure_reason', 'unrelated failure'),
    ('shared_hand_cancellations', None), ('gripper_command_history', None), ('steps', [None])])
def test_wrong_fault_or_malformed_pipeline_cannot_pass(field, value):
    data = pipeline()
    data[field] = value
    assert probe_errors(data)


@pytest.mark.parametrize('kind', ['uuid', 'ack', 'terminal', 'waveform', 'sweep', 'retry', 'promotion', 'arm_motion'])
def test_unowned_stop_unaudited_hand_or_continued_motion_fails(kind):
    data = pipeline()
    if kind == 'uuid':
        data['shared_hand_cancellations'][0]['ack_goal_uuids'] = [[0] * 16]
    elif kind == 'ack':
        data['shared_hand_cancellations'][0]['ack_return_code'] = 1
    elif kind == 'terminal':
        data['shared_hand_cancellations'][0]['terminal_status'] = 4
    elif kind == 'waveform':
        data['gripper_command_history'][0]['goal_time_tolerance_s'] = 5.
    elif kind == 'sweep':
        data['gripper_command_history'][0]['path_audit']['validated_samples'] = 0
    elif kind == 'retry':
        data['gripper_command_history'].append(deepcopy(data['gripper_command_history'][0]))
    elif kind == 'promotion':
        data['gripper_execution_results'][0]['success'] = True
    else:
        data['steps'].append(dict(step='ompl_to_pre_grasp', success=True))
    assert probe_errors(data)


@pytest.mark.parametrize('kind', ['elapsed_none', 'elapsed_nan', 'late', 'stale', 'header', 'moving_arm',
                                 'moving_finger', 'drift', 'no_motion', 'one_finger', 'stamps', 'order', 'missing'])
def test_stationarity_gates_fail_closed_without_relaxing_limits(kind):
    report = observed().result(11.)
    if kind.startswith('elapsed_'):
        report['elapsed_s'] = None if kind == 'elapsed_none' else float('nan')
    elif kind == 'late':
        report['elapsed_s'] = 2.001
    elif kind == 'stale':
        report['latest_receipt_age_s'] = .501
    elif kind == 'header':
        report['samples'][-1]['header_age_s'] = .501
    elif kind.startswith('moving_'):
        report['samples'][-1]['velocities'][0 if kind == 'moving_arm' else 8] = .021 if kind == 'moving_arm' else .003
    elif kind == 'drift':
        report['samples'][-1]['positions'][7] -= .0002
    elif kind == 'no_motion':
        report['command_start_fingers'] = [.039, .039]
    elif kind == 'one_finger':
        report['command_start_fingers'][1] = .039
    elif kind == 'stamps':
        report['samples'][-1]['stamp_ns'] = report['samples'][-2]['stamp_ns']
    elif kind == 'order':
        report['samples'][0]['elapsed_s'] = .9
    else:
        report['samples'][-1]['positions'] = []
    assert stop_errors(report)


def test_nonfinite_joint_input_is_retained_as_json_safe_failure():
    audit = observed()
    message = NS(name=ARM_JOINTS + JOINTS, position=HOME + [float('nan'), .039], velocity=[0.] * 9,
                 header=NS(stamp=NS(sec=2, nanosec=0)))
    audit.on_joint(message, 10.9, 2.01)
    report = audit.result(11.)
    assert report['final_state'] == 'FAILED' and report['samples'][-1]['positions'][-2] is None
    json.dumps(report, allow_nan=False)


def runner():
    path = Path(__file__).resolve().parents[3] / 'scripts/run_shared_hand_cancel_smoke.py'
    spec = importlib.util.spec_from_file_location('cancel_smoke_test', path)
    module = importlib.util.module_from_spec(spec)
    import sys
    sys.path.insert(0, str(path.parent))
    spec.loader.exec_module(module)
    return module


def test_capture_keeps_task_failure_and_binds_independent_report_to_owned_goal():
    module, data = runner(), pipeline()
    report = observed().result(11.)
    row = dict(final_state='FAILED', pipeline_state='FAILED',
               reason='pick pipeline failed: gripper_open: development hand cancellation probe',
               lifecycle=dict(strict_shutdown_verified=True))
    assert module.verify_capture(data, report, row) == []
    report['cancellation_goal_uuid'] = [0] * 16
    assert module.verify_capture(data, report, row)


def test_capture_rejects_physical_success_or_missing_shutdown():
    module = runner()
    for row in (dict(final_state='SUCCESS', pipeline_state='SUCCESS'), dict(final_state='FAILED', pipeline_state='FAILED')):
        assert module.verify_capture(pipeline(), observed().result(11.), row)


def test_missing_or_duplicate_log_observation_cannot_supply_stop_evidence():
    module = runner()
    line = '[hand_stop_feedback_observer] Hand stop feedback: ' + json.dumps(observed().result(11.))
    assert module.extract_stop(line)['final_state'] == 'SUCCESS'
    assert module.extract_stop(line + '\n' + line) == {}
    assert module.extract_stop('') == {}


def test_motion_trigger_requires_both_measured_fingers_not_wall_delay():
    message = NS(name=ARM_JOINTS + JOINTS, position=HOME + [.04, .04], velocity=[0.] * 9,
                 header=NS(stamp=NS(sec=10, nanosec=0)))
    with pytest.raises(ValueError, match='both fingers'):
        probe_motion_feedback(message, 10.1, .1, [.04, .04])
    message.position[-2:] = [.0394, .0394]
    result = probe_motion_feedback(message, 10.1, .1, [.04, .04])
    assert result['positions'][-2:] == [.0394, .0394]
    with pytest.raises(ValueError, match='fresh'):
        probe_motion_feedback(message, 10.6, .1, [.04, .04])
