"""Signed parent-frame rotation and honest observation gaps, not pass criteria."""
from copy import deepcopy
import importlib.util
import json
from math import cos, pi, sin
from pathlib import Path

import pytest

from panda_manipulation import calibration_response_diagnostic as diagnostic
from panda_manipulation.geometry import quaternion_multiply, Quaternion
from panda_manipulation.physical_pose_trace import PhysicalPoseTrace
from panda_manipulation import resumable_experiment as flow


def pose(q=(0., 0., 0., 1.), frame='world'):
    return dict(frame_id=frame, position=dict(x=0., y=0., z=1.), orientation=dict(zip('xyzw', q)))


@pytest.mark.parametrize('angle', (0., 1e-8, .02, -0.04, pi, -pi))
@pytest.mark.parametrize('sign', (-1, 1))
def test_shortest_rotation_sign_invariant_and_identity_axis_not_invented(angle, sign):
    q = (0., sin(angle/2), 0., cos(angle/2))
    actual = diagnostic.rotation_vector(pose(), pose([sign*v for v in q]))
    assert actual['angle_rad'] == pytest.approx(abs(angle), abs=1e-12)
    assert actual['vector_rad'][1] == pytest.approx(angle, abs=1e-12)
    assert (actual['axis'] is None) is (angle == 0.)


def test_world_delta_is_left_multiplication_not_local_axis_or_euler_difference():
    reference = Quaternion(0., 0., sin(pi/4), cos(pi/4))
    delta = Quaternion(0., sin(.02), 0., cos(.02))
    sample = quaternion_multiply(delta, reference)
    actual = diagnostic.rotation_vector(pose(tuple(reference.as_dict().values())), pose(tuple(sample.as_dict().values())))
    assert actual['axis'] == pytest.approx([0., 1., 0.], abs=1e-12)
    assert actual['angle_rad'] == pytest.approx(.04)


@pytest.mark.parametrize('case', ('frame', 'missing_frame', 'zero_q', 'nonunit', 'nan', 'bool'))
def test_malformed_rotation_fails_closed(case):
    sample = pose()
    if case == 'frame': sample['frame_id'] = 'panda_hand'
    elif case == 'missing_frame': del sample['frame_id']
    elif case == 'zero_q': sample['orientation'] = dict.fromkeys('xyzw', 0.)
    elif case == 'nonunit': sample['orientation']['w'] = 2.
    elif case == 'nan': sample['orientation']['y'] = float('nan')
    else: sample['position']['x'] = True
    with pytest.raises((ValueError, KeyError)):
        diagnostic.rotation_vector(pose(), sample)


def trace(times=(1., 1.05, 1.1, 1.15, 1.2)):
    value = PhysicalPoseTrace()
    for i, at in enumerate(times):
        value.observe([0., 0., 1.], [0., sin(i*.01), 0., cos(i*.01)],
                      int(at*1e9), round(at*1e9), int(at*1e9))
    return value.as_dict()


def report(value=None, **changes):
    arguments = dict(begin=1., applied=1.05, cleared=1.1, end=1.2, torque_world_nm=[0., .005, 0.])
    arguments.update(changes)
    return diagnostic.response_report(trace() if value is None else value, pose(), **arguments)


def test_phase_boundaries_do_not_attribute_post_clear_inertia_to_the_pulse():
    value = trace(); before = deepcopy(value); actual = report(value)
    phases = actual['phases']
    assert [phases[k]['sample_count'] for k in phases] == [1, 1, 3]
    assert phases['while_commanded']['peak']['rotation']['angle_rad'] == pytest.approx(.02)
    assert phases['after_clear']['peak']['rotation']['angle_rad'] == pytest.approx(.08)
    assert phases['after_clear']['peak']['signed_torque_axis_projection_rad'] == pytest.approx(.08)
    assert value == before
    assert any('retention interval' in warning for warning in actual['warnings'])
    for key in ('transferred_torque_measured', 'contact_force_measured', 'continuous_motion_verified',
                'physical_refresh_verified', 'qualification_passed', 'execution_modified', 'historical_verdicts_modified'):
        assert actual[key] is False


def test_missing_phase_is_unknown_not_zero_and_all_window_gaps_retained():
    actual = report(trace((1., 1.15, 1.2)))
    phase = actual['phases']['while_commanded']
    assert phase['sample_count'] == 0 and phase['peak'] is None and phase['maximum_translation_m'] is None
    assert phase['leading_unobserved_s'] is phase['trailing_unobserved_s'] is None
    assert actual['maximum_receipt_gap_s'] == pytest.approx(.15)
    assert any('response unknown' in warning for warning in actual['warnings'])


@pytest.mark.parametrize('changes', (
    dict(begin=True), dict(begin=1.1), dict(cleared=1.05), dict(end=1.09), dict(applied=float('inf')),
    dict(torque_world_nm=[0., 0., 0.]), dict(torque_world_nm=[0., True, 0.]),
    dict(torque_world_nm=[0., float('nan'), 0.]), dict(torque_world_nm=[0., .005]),
))
def test_bad_windows_or_wrench_never_generate_an_apparent_response(changes):
    with pytest.raises(ValueError): report(**changes)


def test_incomplete_trace_and_nonunit_selected_sample_fail():
    value = trace(); value['capacity_drops'] = 1
    with pytest.raises(ValueError): report(value)
    value = trace(); value['samples'][2]['quaternion'][3] = 2.
    with pytest.raises(ValueError): report(value)


def test_capture_cli_reads_retained_rejection_without_changing_input_or_creating_pass(tmp_path):
    path = Path(__file__).resolve().parents[3] / 'scripts/analyze_calibration_response.py'
    spec = importlib.util.spec_from_file_location('response_cli', path)
    cli = importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
    event = dict(event='native_calibration_stability_rejected', checkpoint='after_suffix_plan',
        reference=dict(sequence=1, pose=pose()), sample=dict(sequence=2, pose=pose((0., sin(.02), 0., cos(.02)))),
        orientation_delta_rad=.04)
    flow.atomic(tmp_path / 'result.json', dict(native_result=dict(final_state='FAILED', execution_events=[event])))
    before = (tmp_path / 'result.json').read_bytes()
    actual = cli.analyze(tmp_path)
    assert actual['original_final_state'] == 'FAILED' and actual['stress_response'] is None
    assert actual['checks'][0]['rotation']['axis'] == pytest.approx([0., 1., 0.])
    assert not actual['physical_refresh_verified'] and not actual['qualification_passed']
    assert (tmp_path / 'result.json').read_bytes() == before
    assert set(actual['inputs_sha256']) == {'result.json'}


@pytest.mark.parametrize('fault', ('none', 'reference', 'refreshed', 'lifecycle', 'concurrent_write'))
def test_capture_stress_lifecycle_reference_and_exact_consumed_bytes_are_bound(tmp_path, monkeypatch, fault):
    from test_calibration_refresh_stress import lifecycle, trigger
    from panda_manipulation import calibration_refresh_stress as stress
    path = Path(__file__).resolve().parents[3] / 'scripts/analyze_calibration_response.py'
    spec = importlib.util.spec_from_file_location('response_stress_cli', path)
    cli = importlib.util.module_from_spec(spec); spec.loader.exec_module(cli)
    events = lifecycle()
    sample = dict(sequence=1, pose=pose())
    check = dict(event='native_calibration_stability', checkpoint='after_suffix_plan', reference=sample,
        sample=dict(sequence=2, pose=pose()), orientation_delta_rad=0., observed_monotonic_s=10.2)
    task = dict(final_state='SUCCESS', execution_events=[check], calibration_stress_checkpoints=[trigger()],
        native_calibration_refresh_count=0, native_payload_calibration=dict(sample=deepcopy(sample), sampled_monotonic_s=10.))
    lines = ['[native_refresh_stress_injector] ' + json.dumps(e) for e in events]
    retained = stress.report(lines, task, stress.PROFILES[0])
    if fault == 'reference': task['native_payload_calibration']['sample']['sequence'] = 3
    elif fault == 'refreshed': task['native_calibration_refresh_count'] = 1
    elif fault == 'lifecycle': lines.pop()
    flow.atomic(tmp_path / 'result.json', dict(native_result=task))
    flow.atomic(tmp_path / 'calibration_stress_report.json', retained)
    flow.atomic(tmp_path / 'validator_physical_pose_trace.json', trace((10., 10.05, 10.1, 10.2)))
    (tmp_path / 'launch.log').write_text('\n'.join(lines))
    if fault == 'concurrent_write':
        original = cli.diagnostic.response_report
        def change_after_read(*args, **kwargs):
            value = original(*args, **kwargs)
            (tmp_path / 'result.json').write_text('{}')
            return value
        monkeypatch.setattr(cli.diagnostic, 'response_report', change_after_read)
    if fault == 'none':
        actual = cli.analyze(tmp_path)
        assert actual['command_lifecycle_replayed'] is True
        assert len(actual['inputs_sha256']) == 4
        assert actual['stress_response']['retained_window_samples'] == 4
    else:
        with pytest.raises(ValueError): cli.analyze(tmp_path)
