from copy import deepcopy
import json
from types import SimpleNamespace as NS

import pytest

from panda_manipulation.home_feedback import (
    HOME, JOINT_NAMES, HomeFeedback, home_feedback_errors,
)
from test_mtc_gazebo_smoke import load_runner


def terminal(execute=True, visual=False, state='SUCCESS'):
    return dict(final_state=state, execute_trajectories=execute, visualize_only_execution=visual)


def joints(stamp=1, positions=None, names=None):
    return NS(name=(names or JOINT_NAMES[:]), position=(HOME + [.035, .035] if positions is None else positions),
              header=NS(stamp=NS(sec=stamp, nanosec=0)))


def measured():
    audit = HomeFeedback()
    audit.on_result(terminal(), 10.)
    for i in range(5):
        audit.on_joint(joints(i + 1), 10. + .15 * i)
    return audit


def test_home_target_and_numeric_gates_match_existing_native_collector():
    assert HOME == load_runner().HOME
    report = measured().result(11.)
    assert report['home_tolerance_rad'] == .03
    assert report['maximum_receipt_age_s'] == .5
    assert report['final_state'] == 'SUCCESS' and not report['errors']
    assert report['execution_modified'] is report['initial_home_substituted'] is False
    json.dumps(report, allow_nan=False)


def test_initial_home_or_waiting_feedback_cannot_substitute_final_measurement():
    audit = HomeFeedback()
    audit.on_joint(joints(), 1.)
    audit.on_result(dict(final_state='WAITING'), 2.)
    audit.on_joint(joints(), 3.)
    assert audit.samples == [] and audit.started_at is None
    audit.on_result(terminal(), 10.)
    assert audit.result(11.)['final_state'] == 'FAILED'


@pytest.mark.parametrize('kind', ['missing', 'duplicate', 'nan', 'inf', 'length'])
def test_invalid_measured_joint_input_is_retained_as_failure(kind):
    audit = measured()
    message = joints(7)
    if kind == 'missing':
        message.name[0] = 'unknown'
    elif kind == 'duplicate':
        message.name[0] = message.name[1]
    elif kind == 'length':
        message.position.pop()
    else:
        message.position[0] = float(kind)
    audit.on_joint(message, 10.75)
    result = audit.result(11.)
    assert result['samples'][-1]['valid'] is False and result['final_state'] == 'FAILED'
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('execute,visual,state', [(False, False, 'SUCCESS'), (True, True, 'SUCCESS'),
                                                (True, False, 'FAILED')])
def test_nonphysical_or_failed_pipeline_cannot_pass_home_gate(execute, visual, state):
    audit = HomeFeedback()
    audit.on_result(terminal(execute, visual, state), 10.)
    for i in range(5):
        audit.on_joint(joints(i + 1), 10. + .15 * i)
    assert audit.result(11.)['final_state'] == 'FAILED'


def test_stale_joint_receipts_fail_without_home_fallback():
    report = measured().result(11.2)
    assert 'final joint feedback missing or stale' in report['errors']
    assert report['final_state'] == 'FAILED'


def test_header_stamps_must_advance_even_when_receipts_are_fresh():
    audit = measured()
    for sample in audit.samples:
        sample['stamp_ns'] = 1
    assert 'joint header stamps did not advance' in audit.result(11.)['errors']


def test_measured_home_is_checked_not_terminal_home_step_claim():
    audit = measured()
    for sample in audit.samples[-3:]:
        sample['positions'][0] = .04
    assert 'independently measured final home pose failed' in audit.result(11.)['errors']


def test_final_measurements_are_not_frozen_from_prior_terminal_or_initial_feedback():
    audit = measured()
    audit.on_result(terminal(state='FAILED'), 12.)
    assert audit.started_at == 10. and audit.pipeline_state == 'SUCCESS'
    assert not audit.ready(10.9) and audit.ready(11.)
    assert len(audit.samples) == 5


def test_reordered_joint_names_are_mapped_without_mutating_message():
    message = joints(1, list(reversed(HOME + [.035, .035])), list(reversed(JOINT_NAMES)))
    original = deepcopy(message)
    audit = HomeFeedback()
    audit.on_result(terminal(), 10.)
    for i in range(5):
        message.header.stamp.sec = i + 1
        audit.on_joint(message, 10. + i * .15)
    assert audit.result(11.)['final_state'] == 'SUCCESS'
    assert message.position == original.position and message.name == original.name


def test_recomputing_from_raw_samples_detects_a_promoted_home_error():
    report = measured().result(11.)
    report['samples'][-1]['positions'][3] += .1
    assert home_feedback_errors(report)


@pytest.mark.parametrize('now', [10.8, 12.1])
def test_observation_window_cannot_be_shortened_or_unbounded(now):
    assert 'home observation window incomplete or timed out' in measured().result(now)['errors']
