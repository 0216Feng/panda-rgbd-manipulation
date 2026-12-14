"""Shared literals, transforms and actual candidate-consumer callbacks."""

from copy import deepcopy
import json
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest

from panda_manipulation.geometry import (
    PoseSpec, Quaternion, Vector3, compose_pose, pose_from_dict, rotate_vector,
)
from panda_manipulation.shared_grasp_candidates import (
    POLICY, native_parameters, native_readback_errors, object_frame_candidates,
    shared_payload, validate_shared_payload,
)
from test_virtual_gripper_state import method


def test_installed_graph_probe_owns_the_direct_entry_point(tmp_path):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
    from check_shared_grasp_graph import generator_command
    with pytest.raises(ValueError, match='executable missing'):
        generator_command(tmp_path)
    executable = tmp_path / 'lib/panda_manipulation/grasp_pose_generator'
    executable.parent.mkdir(parents=True)
    executable.touch()
    command = generator_command(tmp_path)
    assert command == [str(executable), '--ros-args', '-p', f'grasp_candidate_policy:={POLICY}',
                       '-p', 'place_x:=0.45', '-p', 'place_y:=-0.08']
    assert 'ros2' not in command and 'run' not in command


def inputs():
    return (PoseSpec('panda_link0', Vector3(.52, -.05, .04), Quaternion(1., 0., 0., 0.)),
            PoseSpec('panda_link0', Vector3(.45, -.08, .041), Quaternion(0., 0., 0., 1.)))


@pytest.mark.parametrize('index', range(24))
def test_native_literals_and_python_world_goals_are_identical(index):
    target, place = inputs()
    payload = shared_payload(target, place)
    row = payload['candidates'][index]
    local = object_frame_candidates()[index][3]
    parameters = native_parameters()
    assert parameters['shared_grasp_ids'][index] == row['candidate_id']
    assert parameters['shared_grasp_pose_values'][index * 7:(index + 1) * 7] == [
        local.position.x, local.position.y, local.position.z,
        local.orientation.x, local.orientation.y, local.orientation.z, local.orientation.w,
    ]
    upright = pose_from_dict(row['object_pose'])
    assert upright.orientation == Quaternion(0., 0., 0., 1.)
    assert compose_pose(upright, local, target.frame_id).as_dict() == row['grasp_pose']
    reconstructed = compose_pose(pose_from_dict(row['grasp_pose']),
                                 pose_from_dict(row['object_in_hand_pose']), target.frame_id)
    assert reconstructed.position.x == pytest.approx(target.position.x, abs=1e-12)
    assert reconstructed.position.y == pytest.approx(target.position.y, abs=1e-12)
    assert reconstructed.position.z == pytest.approx(target.position.z, abs=1e-12)
    assert abs(reconstructed.orientation.w) == pytest.approx(1., abs=1e-12)
    palm_offset = pose_from_dict(row['object_in_hand_pose']).position
    assert [palm_offset.x, palm_offset.y, palm_offset.z] == pytest.approx([0., 0., .115])
    approach = rotate_vector(Vector3(0., 0., -.08), pose_from_dict(row['grasp_pose']).orientation)
    for axis in ('x', 'y', 'z'):
        assert row['pre_grasp_pose']['position'][axis] - row['grasp_pose']['position'][axis] == pytest.approx(getattr(approach, axis))
    assert validate_shared_payload(json.loads(json.dumps(payload))) == payload['candidates']


@pytest.mark.parametrize('change', [
    'policy', 'schema', 'order', 'inventory', 'id', 'pose', 'literal', 'frame', 'nan', 'bool', 'missing',
])
def test_shared_payload_tampering_fails_closed(change):
    payload = shared_payload(*inputs())
    if change == 'policy':
        payload['shared_grasp_contract']['policy'] = 'legacy'
    elif change == 'schema':
        payload['shared_grasp_contract']['schema_version'] = True
    elif change == 'order':
        payload['candidates'].reverse()
    elif change == 'inventory':
        payload['candidates'].pop()
    elif change == 'id':
        payload['candidates'][0]['candidate_id'] = 'edited'
    elif change == 'pose':
        payload['candidates'][0]['grasp_pose']['position']['x'] += .001
    elif change == 'literal':
        payload['shared_grasp_contract']['shared_grasp_pose_values'][0] += .001
    elif change == 'frame':
        payload['shared_grasp_contract']['target_center']['frame_id'] = 'camera'
    elif change == 'nan':
        payload['candidates'][0]['grasp_pose']['position']['x'] = float('nan')
    elif change == 'bool':
        payload['candidates'][0]['score'] = True
    else:
        del payload['shared_grasp_contract']
    with pytest.raises(ValueError):
        validate_shared_payload(payload)


@pytest.mark.parametrize('position,orientation', [
    (Vector3(float('nan'), 0., .04), Quaternion(0., 0., 0., 1.)),
    (Vector3(.5, float('inf'), .04), Quaternion(0., 0., 0., 1.)),
    (Vector3(.5, 0., .04), Quaternion(float('nan'), 0., 0., 1.)),
    (Vector3(.5, 0., .04), Quaternion(0., 0., 0., 0.)),
    (Vector3(True, 0., .04), Quaternion(0., 0., 0., 1.)),
])
def test_nonfinite_or_invalid_perception_input_is_not_silently_normalized(position, orientation):
    with pytest.raises(ValueError):
        shared_payload(PoseSpec('panda_link0', position, orientation), inputs()[1])


def test_actual_prevalidation_callback_consumes_all_shared_candidates_once():
    candidates = shared_payload(*inputs())['candidates']
    queued, failed = [], []
    node = NS(enable_grasp_candidate_prevalidation=True, enable_dynamic_replanning=False,
              base_candidate=candidates[0], prepare_gripper_for_approach=lambda: None,
              force_grasp_yaw_offset=False, equivalent_grasp_yaw_offsets_deg=[],
              grasp_candidate_policy=POLICY, shared_grasp_candidates=candidates,
              grasp_candidate_prevalidation_samples_per_yaw=1,
              measured_robot_state=lambda: 'measured', current_start_state=None,
              finish_failed=failed.append,
              get_logger=lambda: NS(info=lambda *_: None),
              prevalidate_next_grasp_candidate=lambda: queued.append(True))
    function = method('begin_grasp_candidate_prevalidation')
    function.__globals__['SHARED_GRASP_POLICY'] = POLICY
    function(node)
    assert not failed and queued == [True]
    assert [candidate for _, candidate in node.grasp_candidate_prevalidation_candidates] == candidates
    assert node.grasp_candidate_prevalidation_start_state == 'measured'


@pytest.mark.parametrize('policy', ['legacy', POLICY])
def test_actual_consumer_rejects_mismatched_or_malformed_input_before_any_action(policy):
    payload = shared_payload(*inputs())
    if policy == POLICY:
        payload['candidates'][0]['grasp_pose']['position']['z'] += .01
    failures = []
    node = NS(plan_once=True, has_started=False, active=False, grasp_candidate_policy=policy,
              publish_result=lambda state, reason: failures.append((state, reason)))
    function = method('on_grasp_candidates')
    accept = method('accept_grasp_candidate_payload')
    accept.__globals__.update(SHARED_GRASP_POLICY=POLICY,
                             validate_shared_payload=validate_shared_payload)
    node.accept_grasp_candidate_payload = MethodType(accept, node)
    function(node, NS(data=json.dumps(payload)))
    assert len(failures) == 1 and failures[0][0] == 'FAILED'
    assert failures[0][1].startswith('grasp candidate input:')


@pytest.mark.parametrize('change', [None, 'policy', 'ids', 'values', 'count', 'nan', 'bool', 'endpoint', 'selected'])
def test_native_parameter_readback_and_audited_endpoint_are_mandatory(change):
    result = dict(grasp_candidate_policy=POLICY, **native_parameters(),
                  shared_grasp_endpoint_verified=True,
                  shared_grasp_selected_id=native_parameters()['shared_grasp_ids'][0])
    if change == 'policy':
        result['grasp_candidate_policy'] = 'legacy'
    elif change == 'ids':
        result['shared_grasp_ids'].reverse()
    elif change == 'values':
        result['shared_grasp_pose_values'][0] += .001
    elif change == 'count':
        result['shared_grasp_pose_values'].pop()
    elif change == 'nan':
        result['shared_grasp_pose_values'][0] = float('nan')
    elif change == 'bool':
        result['shared_grasp_pose_values'][0] = False
    elif change == 'endpoint':
        result['shared_grasp_endpoint_verified'] = 1
    elif change == 'selected':
        result['shared_grasp_selected_id'] = 'missing'
    assert bool(native_readback_errors(result)) is (change is not None)
