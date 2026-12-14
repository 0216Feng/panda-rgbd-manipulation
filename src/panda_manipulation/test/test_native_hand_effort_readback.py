import os

import pytest

from panda_manipulation import bounded_hand_effort as effort
from panda_manipulation.native_hand_effort_readback import POLICY, readback_errors, runtime_maps, verify_hold_interruption
from panda_manipulation.sensor_runtime import SensorRuntimePending


def capture():
    events, runtime_events, holds = [], [], []
    def add(kind, t):
        runtime_events.append(dict(kind=kind, steady_ns=t))
    for i, event in enumerate(('controller_identity_verified', 'original_parameters_verified',
            'reservation_acknowledged', 'reserved_parameters_verified', 'reserved_and_verified')):
        add(event, i + 1)
    prior, ff = .039, 0.
    for i, (stage, target) in enumerate(zip(('open gripper', 'close gripper', 'release gripper'),
                                          (.035, .024, .035)), 1):
        t, token = i * 3000000000, f'{i:032x}'
        if i != 1:
            add('controller_identity_verified', t - 2)
            add('reserved_parameters_verified', t - 1)
        add('hand_command_dispatched', t)
        add('hand_command_acknowledged', t + 1)
        terminal = t + 2
        stamp = i * 3000000000
        measured = [0.] * 7 + [prior] * 2
        goal = effort.command(measured[-2:], target, ff, previous_reference=[prior] * 2)
        sample_q = effort.audit_reference_samples(measured, [prior] * 2, target)
        events.extend((dict(event='hand_path_audit', stage=stage, measured_positions=measured, samples=sample_q,
                            target=target, validated_samples=len(sample_q), collision_policy_modified=False),
                       dict(event='controller_command', stage=stage, execution_policy=POLICY,
                            measured_positions=measured, measured_velocities=[0.] * 9,
                            header_age_s=.001, receipt_age_s=.001, **goal),
                       dict(event='hand_controller_result', stage=stage, goal_uuid_hex=token, action_status=4, error_code=0),
                       dict(event='measured_endpoint', stage=stage, positions=[0.] * 7 + [target] * 2,
                            velocities=[0.] * 9, header_age_s=.001, receipt_age_s=.001)))
        prior, ff = target, -3. if target == .024 else 0.
        raw = [dict(stamp_ns=stamp + j, observed_ros_ns=stamp + j + 1, received_steady_ns=terminal + j + 1,
                    observed_steady_ns=terminal + j + 2, reference_positions_m=[target] * 2,
                    reference_velocities_m_s=[0.] * 2, feedback_positions_m=[target] * 2,
                    feedback_velocities_m_s=[0.] * 2, error_positions_m=[0.] * 2, error_velocities_m_s=[0.] * 2,
                    commanded_output_effort_n=[ff] * 2) for j in range(0, 1200000000, 120000000)]
        holds.append(dict(target_m=target, feedforward_n=ff, terminal_ros_ns=stamp, terminal_steady_ns=terminal,
                          goal_uuid_hex=token, samples=raw))
        add('post_terminal_hold_verified', raw[-1]['observed_steady_ns'] + 1)
    for i, event in enumerate(('controller_identity_verified', 'reserved_parameters_verified', 'restoration_acknowledged',
                               'original_parameters_verified', 'restored_after_zero')):
        add(event, 12000000000 + i)
    return dict(gripper_execution_policy=POLICY, execution_events=events, native_bounded_hand_runtime=dict(
        policy=POLICY, reservation_applied=True, restoration_verified=True, contact_force_measured=False,
        holding_feedforward_n=0., maximum_command_output_n=3., events=runtime_events, holds=holds))


def test_replays_bounded_commands_and_raw_holds():
    assert readback_errors(capture()) == []


def with_first_open_clock_alignment(result):
    runtime = result['native_bounded_hand_runtime']
    at = runtime['events'][5]['steady_ns']
    future = dict(stamp_ns=2_901_000_000, observed_ros_ns=2_900_000_000,
                  received_steady_ns=at-5_010_000, observed_steady_ns=at-5_000_000)
    fresh = dict(stamp_ns=2_902_000_000, observed_ros_ns=2_902_000_000,
                 received_steady_ns=at-4_000_000, observed_steady_ns=at-3_000_000)
    good = dict(fresh, observed_steady_ns=at-1_000_000)
    report = dict(window_ns=150_000_000, quarantined=future, replacement=fresh, admitted=good)
    runtime['first_open_clock_alignment'] = report
    return report


def test_replays_first_open_with_a_new_post_quarantine_frame():
    result = capture()
    with_first_open_clock_alignment(result)
    assert not readback_errors(result)


@pytest.mark.parametrize('fault', ('window', 'no_replacement', 'duplicate', 'pre_quarantine_reception',
    'future_at_dispatch', 'stale_clock', 'expired', 'dispatch_before_readback', 'same_stamp_new_receive',
    'guessed_clock', 'timing_rejection'))
def test_rejects_unproven_first_open_clock_alignment(fault):
    result = capture()
    report = with_first_open_clock_alignment(result)
    quarantined, replacement, admitted = (report[k] for k in ('quarantined', 'replacement', 'admitted'))
    if fault == 'window':
        report['window_ns'] += 1
    elif fault == 'no_replacement':
        report['replacement'] = None
    elif fault == 'duplicate':
        replacement['stamp_ns'] = quarantined['stamp_ns']
    elif fault == 'pre_quarantine_reception':
        replacement['received_steady_ns'] = quarantined['observed_steady_ns']
    elif fault == 'future_at_dispatch':
        admitted['observed_ros_ns'] = admitted['stamp_ns'] - 1
    elif fault == 'stale_clock':
        admitted['observed_ros_ns'] = admitted['stamp_ns'] + 500_000_001
    elif fault == 'expired':
        quarantined['observed_steady_ns'] = admitted['observed_steady_ns'] - 150_000_000
        quarantined['received_steady_ns'] = quarantined['observed_steady_ns']
    elif fault == 'dispatch_before_readback':
        admitted['observed_steady_ns'] = result['native_bounded_hand_runtime']['events'][5]['steady_ns'] + 1
    elif fault == 'same_stamp_new_receive':
        admitted['received_steady_ns'] += 1
    elif fault == 'guessed_clock':
        quarantined['observed_ros_ns'] = True
    else:
        result['native_bounded_hand_runtime']['timing_rejection'] = {'cause': 'future_ros_stamp'}
    assert any('first-open clock alignment' in error for error in readback_errors(result))


def test_canceled_native_arm_replays_only_one_open_hold_and_keeps_the_reservation():
    result=capture()
    result.update(native_arm_cancel_probe=True,final_state='FAILED',controller_stop_unconfirmed=False)
    result['execution_events']=result['execution_events'][:4]
    runtime=result['native_bounded_hand_runtime']
    runtime.update(release_waveform=effort.QUINTIC_RELEASE,restoration_verified=False,holds=runtime['holds'][:1],
        events=runtime['events'][:8]+[dict(kind='reservation_retained_for_arm_stop',steady_ns=5000000000)])
    assert not readback_errors(result,initial_open_stop=True)
    assert readback_errors(result)
    runtime['events'][-1]['kind']='restored_after_zero'
    assert readback_errors(result,initial_open_stop=True)


def test_quintic_capture_must_change_the_release_and_only_the_release():
    result=capture()
    result['native_bounded_hand_runtime']['release_waveform']=effort.QUINTIC_RELEASE
    assert readback_errors(result)
    for point in result['execution_events'][9]['points']:
        point.update(velocities=[0.,0.],accelerations=[0.,0.])
    assert not readback_errors(result)
    result['execution_events'][5]['points'][0]['velocities']=[0.,0.]
    assert readback_errors(result)


@pytest.mark.parametrize('fault', ('uuid', 'waveform', 'audit', 'effort', 'gap', 'hold_clock', 'restoration', 'motion'))
def test_rejects_changed_replay_evidence(fault):
    result = capture()
    runtime = result['native_bounded_hand_runtime']
    close = runtime['holds'][1]
    if fault == 'uuid':
        close['goal_uuid_hex'] = runtime['holds'][0]['goal_uuid_hex']
    elif fault == 'waveform':
        result['execution_events'][5]['points'][-1]['effort'][0] = -2.
    elif fault == 'audit':
        result['execution_events'][4]['samples'][1][0] = .001
    elif fault == 'effort':
        close['samples'][1]['commanded_output_effort_n'][0] = -2.
    elif fault == 'gap':
        close['samples'][1]['stamp_ns'] = close['samples'][0]['stamp_ns']
    elif fault == 'hold_clock':
        close['samples'][0]['received_steady_ns'] = close['terminal_steady_ns'] - 1
    elif fault == 'restoration':
        del runtime['events'][-3]
    else:
        result['execution_events'][7]['velocities'][-1] = .007
    assert readback_errors(result)


def test_both_loaded_library_inodes_are_required(tmp_path):
    if not hasattr(os, 'makedev'):
        pytest.skip('Linux map identities')
    from hashlib import sha256
    paths = {key: tmp_path / ('lib' + key + '.so') for key in ('controller', 'pid')}
    inputs = dict(library_paths={key: str(path) for key, path in paths.items()}, files_sha256={})
    lines = []
    for path in paths.values():
        path.write_bytes(b'fixture')
        identity = path.stat()
        inputs['files_sha256'][str(path)] = sha256(b'fixture').hexdigest()
        lines.append(f'001-002 r--p 0000 {os.major(identity.st_dev):x}:{os.minor(identity.st_dev):x} {identity.st_ino} {path}')
    assert runtime_maps(lines, inputs).keys() == paths.keys()
    with pytest.raises(SensorRuntimePending):
        runtime_maps(lines[:1], inputs)
    with pytest.raises(ValueError, match='deleted|unexpected'):
        runtime_maps([lines[0] + ' (deleted)', lines[1]], inputs)


def test_replays_but_never_promotes_a_rejected_release():
    result = capture()
    runtime = result['native_bounded_hand_runtime']
    release = runtime['holds'].pop()
    first, previous, bad = release.pop('samples')[:3]
    bad.update(feedback_velocities_m_s=[.003, 0.], error_velocities_m_s=[-.003, 0.],
               commanded_output_effort_n=[-.012, 0.])
    runtime.update(restoration_verified=False, holding_feedforward_n=-3.,
                   hold_interruption=dict(release, first=first, previous=previous, rejected=bad,
                                          accepted_samples=2, violation_masks=[8, 0]))
    result.update(final_state='FAILED', reason='bounded hand terminal hold was interrupted',
                  execution_stage='release gripper')
    result['execution_events'].pop()   # No measured endpoint was admitted.
    replay = verify_hold_interruption(result)
    assert replay['violated_fields'] == [['feedback_velocities_m_s'], []]
    assert not replay['failure_promoted']
    assert readback_errors(result)
    runtime['hold_interruption']['violation_masks'] = [0, 0]
    with pytest.raises(ValueError, match='raw values'):
        verify_hold_interruption(result)
