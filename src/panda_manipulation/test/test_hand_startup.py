"""Initial hand admission: discovery alone is not active lifecycle state."""
from copy import deepcopy
from types import SimpleNamespace as NS
import json
from pathlib import Path
import pytest
from panda_manipulation.gazebo_gripper_smoke_test import (
    STARTUP_POLICY, controller_observation, controller_admission_errors,
    startup_feedback_errors, startup_readback_errors,
)
from panda_manipulation.sdk_interaction_probe import exercise_errors
from test_sdk_interaction_probe import report


def observation():
    return controller_observation(NS(controller=[NS(name='panda_hand_controller', state='active')]),
                                  'panda_hand_controller', 4.8, 4.9)


def admission():
    return dict(policy=STARTUP_POLICY, controller_observation=observation(), started_monotonic_s=0.,
        startup_timeout_s=30., admitted_monotonic_s=4.95, start_positions_m=[.04, .04],
        joint_receipt_age_s=.01, joint_header_age_s=.02)


@pytest.mark.parametrize('fault', ['inactive', 'missing', 'duplicate', 'late', 'stale', 'future', 'nan', 'boolean'])
def test_controller_query_must_be_unique_active_bounded_fresh_and_ordered(fault):
    value = observation()
    if fault == 'inactive':value['state'] = 'inactive'
    elif fault == 'missing':value.pop('state')
    elif fault == 'duplicate':
        with pytest.raises(ValueError):
            controller_observation(NS(controller=[NS(name='panda_hand_controller', state='active')] * 2), 'panda_hand_controller', 4.8, 4.9)
        return
    elif fault == 'late':value['query_sent_monotonic_s'] = 3.
    elif fault == 'stale':value['query_received_monotonic_s'] = 4.; value['query_sent_monotonic_s'] = 3.9
    elif fault == 'future':value['query_received_monotonic_s'] = 6.
    elif fault == 'nan':value['query_sent_monotonic_s'] = float('nan')
    else:value['query_sent_monotonic_s'] = False
    assert controller_admission_errors(value, 'panda_hand_controller', 5.)


def test_valid_query_does_not_make_wrong_or_absent_controller_ready():
    assert not controller_admission_errors(observation(), 'panda_hand_controller', 5.)
    assert controller_admission_errors(observation(), 'other', 5.)
    assert controller_admission_errors(None, 'panda_hand_controller', 5.)
    with pytest.raises(ValueError):controller_observation(NS(controller=[]), 'panda_hand_controller', 4.8, 4.9)


@pytest.mark.parametrize('positions,age,header', [([], .01, .01), ([.04], .01, .01),
    ([float('nan'), .04], .01, .01), ([.041, .04], .01, .01), ([.04, .04], .51, .01),
    ([.04, .04], .01, -.01), ([.04, .04], .01, float('inf'))])
def test_initial_feedback_cannot_mix_missing_nonfinite_or_old_fingers(positions, age, header):
    assert startup_feedback_errors(positions, age, header)


@pytest.mark.parametrize('fault', ['deadline', 'reorder', 'positions', 'state', 'receipt', 'open'])
def test_readback_is_bound_to_first_close_its_actual_start_and_original_deadline(fault):
    value = admission(); phase = report()['phases'][0]
    if fault == 'deadline':value['startup_timeout_s'] = 4.99
    elif fault == 'reorder':value['admitted_monotonic_s'] = 4.85
    elif fault == 'positions':value['start_positions_m'] = [.03, .03]
    elif fault == 'state':value['controller_observation']['state'] = 'unconfigured'
    elif fault == 'receipt':value['joint_receipt_age_s'] = .51
    else:phase['phase'] = 'open'
    assert startup_readback_errors(value, phase)


def test_optional_new_readback_does_not_regrade_legacy_cohorts():
    value = report()
    assert not exercise_errors(value)
    assert exercise_errors(value, require_startup_admission=True)
    value['startup_admission'] = admission()
    assert not startup_readback_errors(value['startup_admission'], value['phases'][0])
    assert not exercise_errors(value, require_startup_admission=True)
    value = deepcopy(value); value['startup_admission']['startup_timeout_s'] = 60.
    assert exercise_errors(value, require_startup_admission=True)


def test_v4_preserves_original_world_actions_deadlines_and_adds_only_initial_admission():
    root = Path(__file__).resolve().parents[3]
    previous = json.loads((root / 'docs/protocols/sdk_sensor_selection_v3.json').read_text())
    current = json.loads((root / 'docs/protocols/sdk_sensor_selection_v4.json').read_text())
    for key in ('cases', 'world_sha256', 'warmup_floor_s', 'readiness_timeout_s', 'dwell_s',
                'stop_exit_wait_s', 'gdb_snapshot_timeout_s', 'hand_targets_m', 'hand_start_s',
                'hand_end_s', 'hand_pause_s', 'sdk_sha256', 'stock_sensor_sha256',
                'serialized_sensor_sha256', 'candidate_source_commit', 'sensor_binding', 'world_binding_policy'):
        assert current[key] == previous[key], key
    assert current['require_hand_startup_admission'] and current['hand_startup_timeout_s'] == 30.
    assert current['controller_query_timeout_s'] == 1. and current['controller_observation_max_age_s'] == .5
    assert current['hand_startup_policy'] == STARTUP_POLICY and current['action_retry_added'] is False
