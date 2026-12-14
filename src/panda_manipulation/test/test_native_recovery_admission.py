"""Cross-language raw evidence parity; no native runtime recovery claim."""
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess

import pytest

from panda_manipulation.payload_recovery import SPEC, admission_errors, admitted_scene_pose, unchanged_release_errors
from test_payload_recovery import evidence

ROOT = Path(__file__).resolve().parents[3]
BINARY = ROOT / 'build/panda_manipulation_cpp/recovery_admission_audit'


def audit_raw(text):
    assert BINARY.is_file(), 'Build panda_manipulation_cpp before the native component parity suite'
    completed = subprocess.run([str(BINARY)], input=text, text=True, capture_output=True, timeout=5)
    result = json.loads(completed.stdout)
    assert completed.returncode == (0 if result['valid'] else 2)
    assert result['scope'] == 'native_recovery_admission_component_v1'
    assert result['controller_command'] is False and result['scene_write'] is False
    assert result['native_runtime_recovery_completed'] is False
    return result


def audit(value):
    return audit_raw(json.dumps(value))


def test_cpp_contract_is_exactly_the_existing_typed_python_specification():
    text = (ROOT / 'src/panda_manipulation_cpp/include/panda_manipulation_cpp/payload_recovery_admission.hpp').read_text()
    start = text.index('return R"(') + len('return R"(')
    value = json.loads(text[start:text.index(')";', start)])
    assert value == SPEC
    assert all(type(value[k]) is type(v) for k, v in SPEC.items())


@pytest.mark.parametrize('quaternion', [1., -1., 1.00005])
def test_valid_raw_admission_and_canonical_pose_agree(quaternion):
    data = evidence()
    for sample in data['samples']: sample['pose']['orientation']['w'] = quaternion
    assert admission_errors(data) == []
    result = audit(data)
    assert result['valid'] and result['errors'] == []
    assert result['canonical_scene_pose'] == admitted_scene_pose(data)
    assert data['samples'][0]['pose']['orientation']['w'] == quaternion


@pytest.mark.parametrize('damage', ['contract_extra', 'contract_bool', 'contract_integer', 'contract_missing',
    'open_failure', 'open_promoted', 'open_false', 'wrong_stage', 'status_float', 'status_bool', 'open_closed', 'open_stale',
    'hand_closed', 'hand_moving', 'finger_moving', 'hand_stale', 'hand_names', 'hand_short', 'hand_bool',
    'contact', 'right_contact', 'contact_stale', 'contact_preopen', 'contact_future', 'deadline', 'clock_reverse',
    'sample_count', 'sequence', 'sequence_float', 'sequence_bool', 'sample_preopen', 'sample_future', 'repeated_time',
    'window_short', 'sample_gap', 'stale_pose', 'frame', 'nonfinite', 'nonunit', 'support_height', 'translation',
    'tilt', 'rotation', 'unsettled_position', 'unsettled_rotation', 'missing'])
def test_same_unsafe_evidence_is_rejected_in_cpp_and_python(damage):
    data = evidence()
    if damage == 'contract_extra': data['contract']['other'] = True
    elif damage == 'contract_bool': data['contract']['collision_policy_modified'] = 0
    elif damage == 'contract_integer': data['contract']['maximum_wait_s'] = 3
    elif damage == 'contract_missing': data['contract'].pop('maximum_age_s')
    elif damage == 'open_failure': data['open_result']['error_code'] = -5
    elif damage == 'open_promoted': data['open_result']['action_failure_promoted'] = True
    elif damage == 'open_false': data['open_result']['success'] = False
    elif damage == 'wrong_stage': data['open_result']['stage'] = 'gripper_open'
    elif damage == 'status_float': data['open_result']['action_status'] = 4.
    elif damage == 'status_bool': data['open_result']['action_status'] = True
    elif damage == 'open_closed': data['open_result']['measured_feedback']['positions'][-1] = .024
    elif damage == 'open_stale': data['open_result']['measured_feedback']['receipt_age_s'] = .6
    elif damage == 'hand_closed': data['hand_feedback']['positions'][-1] = .024
    elif damage == 'hand_moving': data['hand_feedback']['velocities'][0] = .03
    elif damage == 'finger_moving': data['hand_feedback']['velocities'][-1] = .003
    elif damage == 'hand_stale': data['hand_feedback']['header_age_s'] = .2
    elif damage == 'hand_names': data['hand_feedback']['joint_names'].reverse()
    elif damage == 'hand_short': data['hand_feedback']['positions'].pop()
    elif damage == 'hand_bool': data['hand_feedback']['positions'][0] = False
    elif damage == 'contact': data['released_contacts']['left'] = ['target_cube']
    elif damage == 'right_contact': data['released_contacts']['right'] = ['target_cube']
    elif damage == 'contact_stale': data['released_contacts']['received_monotonic_s'] = 100.01
    elif damage == 'contact_preopen': data['released_contacts']['received_monotonic_s'] = 99.
    elif damage == 'contact_future': data['released_contacts']['received_monotonic_s'] = 101.
    elif damage == 'deadline': data['admitted_monotonic_s'] = 103.1
    elif damage == 'clock_reverse': data['opened_monotonic_s'] = 101.
    elif damage == 'sample_count': data['samples'].pop()
    elif damage == 'sequence': data['samples'][-1]['sequence'] = data['samples'][-2]['sequence']
    elif damage == 'sequence_float': data['samples'][-1]['sequence'] = 10.
    elif damage == 'sequence_bool': data['samples'][-1]['sequence'] = True
    elif damage == 'sample_preopen': data['samples'][0]['received_monotonic_s'] = 99.
    elif damage == 'sample_future': data['samples'][-1]['received_monotonic_s'] = 101.
    elif damage == 'repeated_time': data['samples'][-1]['received_monotonic_s'] = data['samples'][-2]['received_monotonic_s']
    elif damage == 'window_short':
        for index, sample in enumerate(data['samples']): sample['received_monotonic_s'] = 100.24 + index*.01
    elif damage == 'sample_gap': data['samples'][1]['received_monotonic_s'] = 100.20
    elif damage == 'stale_pose': data['admitted_monotonic_s'] = 100.6; data['released_contacts']['received_monotonic_s'] = 100.59
    elif damage == 'frame': data['samples'][-1]['pose']['frame_id'] = 'panda_hand'
    elif damage == 'nonfinite': data['samples'][-1]['pose']['position']['x'] = float('nan')
    elif damage == 'nonunit': data['samples'][-1]['pose']['orientation']['w'] = 0.
    elif damage in ('support_height', 'translation'):
        for sample in data['samples']: sample['pose']['position']['z' if damage == 'support_height' else 'x'] += .11
    elif damage in ('tilt', 'rotation'):
        for sample in data['samples']:
            sample['pose']['orientation']['x' if damage == 'tilt' else 'z'] = math.sin(.1)
            sample['pose']['orientation']['w'] = math.cos(.1)
    elif damage == 'unsettled_position': data['samples'][0]['pose']['position']['x'] += .002
    elif damage == 'unsettled_rotation': data['samples'][0]['pose']['orientation'].update(z=math.sin(.02), w=math.cos(.02))
    elif damage == 'missing': data.pop('released_contacts')
    else: pytest.fail('unhandled damage')
    assert admission_errors(data), damage
    result = audit(data)
    assert not result['valid'] and result['errors'] and result['canonical_scene_pose'] is None


@pytest.mark.parametrize('damage', ['none', 'open_identity', 'reference', 'pose', 'extension'])
def test_before_after_scene_update_rechecks_release_identity(damage):
    before = evidence()
    after = deepcopy(before)
    if damage == 'open_identity': after['open_result']['measured_feedback']['receipt_age_s'] += .01
    if damage == 'reference': after['reference_pose']['position']['x'] += .001
    if damage == 'pose':
        for sample in after['samples']: sample['pose']['position']['x'] += .002
    if damage == 'extension': after['open_result']['completed_monotonic_s'] = 100.
    expected = not unchanged_release_errors(before, after)
    assert audit(dict(before=before, after=after))['valid'] is expected


@pytest.mark.parametrize('now,valid', [(100.35, True), (100.30, False), (100.50, False)])
def test_scene_use_requires_fresh_admission(now, valid):
    data = evidence()
    data['scene_transaction_now_s'] = now
    assert audit(data)['valid'] is valid


@pytest.mark.parametrize('text', ['{', '[]', '{"before":{},"before":{}}', ' ' * 500001,
    '{"x":' + '['*70 + '0' + ']'*70 + '}', '{"x":[' + ','.join('0' for _ in range(8001)) + ']}',
    json.dumps(evidence()) + '\x00{"other":1}'],
    ids=['malformed', 'non_object', 'duplicate', 'byte_bound', 'depth_bound', 'node_bound', 'embedded_nul'])
def test_parser_rejects_malformed_duplicate_and_unbounded_data(text):
    result = audit_raw(text)
    assert not result['valid'] and result['errors']


@pytest.mark.parametrize('field,limit', [('arm_velocity', .02), ('finger_velocity', .002),
    ('header_age_s', .15), ('receipt_age_s', .15), ('open_header_age_s', .5), ('open_receipt_age_s', .5)])
@pytest.mark.parametrize('outside', [False, True])
def test_numeric_gate_boundaries_agree_without_epsilon_relaxation(field, limit, outside):
    data = evidence()
    value = math.nextafter(limit, math.inf) if outside else limit
    if field == 'arm_velocity':
        data['hand_feedback']['velocities'][0] = value
    elif field == 'finger_velocity':
        data['hand_feedback']['velocities'][-1] = value
    elif field.startswith('open_'):
        data['open_result']['measured_feedback'][field[len('open_'):]] = value
    else:
        data['hand_feedback'][field] = value
    assert (not admission_errors(data)) is (not outside)
    assert audit(data)['valid'] is (not outside)
