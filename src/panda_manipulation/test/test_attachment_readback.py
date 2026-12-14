from copy import deepcopy
import importlib.util
import json
from math import pi
from pathlib import Path

import pytest

from panda_manipulation.attachment_readback import (
    AttachmentReadback, MAXIMUM_REQUESTS, compare_attachment,
)
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler
from panda_manipulation.target_object_manager import TOUCH_LINKS


def pose(x=0., pitch=-pi / 9):
    return PoseSpec('panda_hand', Vector3(x, 0., .115),
                    quaternion_from_euler(pi, pitch, 0.)).as_dict()


def candidate(x=0.):
    return dict(candidate_id='shared_palm_v1_pitch-20_yaw00', object_in_hand_pose=pose(x))


def scene():
    identity = dict(position=dict(x=0., y=0., z=0.), orientation=dict(x=0., y=0., z=0., w=1.))
    attached = dict(link_name='panda_hand', touch_links=TOUCH_LINKS[:], object=dict(
        id='target_cube', header=dict(frame_id='panda_hand'), pose=identity,
        primitives=[dict(type=1, dimensions=[.05, .05, .08])], primitive_poses=[pose()],
        meshes=[], planes=[], subframe_names=[]))
    return dict(robot_state=dict(attached_collision_objects=[attached]),
                world=dict(collision_objects=[]), allowed_collision_matrix=dict(entry_names=[]))


def start(audit=None):
    audit = audit or AttachmentReadback()
    audit.on_candidate(candidate(), 1.)
    audit.on_state(dict(step='object_attached', mode='visualized'), 1.)
    audit.on_state(dict(step='cartesian_lift', mode='executing'), 2.)
    return audit


def finish_phases(audit):
    for now, step in [(3., 'cartesian_lift'), (5., 'cartesian_place_descent_stage_6_of_6')]:
        audit.on_state(dict(step=step, mode='executing'), now - 1.)
        token = audit.begin(now)
        audit.complete(token, scene(), now + .1)
    audit.terminal = 'SUCCESS'


def test_matching_attached_box_retains_acm_without_mutating_scene():
    value = scene()
    original = deepcopy(value)
    result = compare_attachment(value, pose())
    assert result['match'] and result['position_error_m'] == 0.
    assert result['allowed_collision_matrix'] == value['allowed_collision_matrix']
    assert original == value


def test_collision_object_and_primitive_transforms_are_both_composed():
    value = scene()
    obj = value['robot_state']['attached_collision_objects'][0]['object']
    obj['pose'] = pose()
    obj['primitive_poses'][0] = dict(position=dict(x=0., y=0., z=0.),
                                    orientation=dict(x=0., y=0., z=0., w=1.))
    assert compare_attachment(value, pose())['match']


def test_quaternion_sign_is_not_a_geometry_mismatch():
    value = scene()
    obj = value['robot_state']['attached_collision_objects'][0]['object']
    for axis in ('x', 'y', 'z', 'w'):
        obj['primitive_poses'][0]['orientation'][axis] *= -1.
    assert compare_attachment(value, pose())['match']


def test_original_vertical_candidate_overwrite_is_detected():
    value = scene()
    value['robot_state']['attached_collision_objects'][0]['object']['primitive_poses'][0] = pose(pitch=0.)
    report = compare_attachment(value, pose())
    assert not report['match']
    assert report['orientation_error_rad'] == pytest.approx(pi / 9)


@pytest.mark.parametrize('mutation', ['missing', 'duplicate', 'link', 'frame', 'touch', 'mesh',
                                     'dimensions', 'primitive_type', 'zero_quaternion', 'nan', 'inf'])
def test_invalid_scene_cannot_become_a_passing_readback(mutation):
    value = scene()
    attached = value['robot_state']['attached_collision_objects'][0]
    obj = attached['object']
    if mutation == 'missing':
        value['robot_state']['attached_collision_objects'] = []
    elif mutation == 'duplicate':
        value['robot_state']['attached_collision_objects'].append(deepcopy(attached))
    elif mutation == 'link':
        attached['link_name'] = 'panda_link8'
    elif mutation == 'frame':
        obj['header']['frame_id'] = 'world'
    elif mutation == 'touch':
        attached['touch_links'].append('panda_link7')
    elif mutation == 'mesh':
        obj['meshes'].append({})
    elif mutation == 'dimensions':
        obj['primitives'][0]['dimensions'][0] = .06
    elif mutation == 'primitive_type':
        obj['primitives'][0]['type'] = 2
    elif mutation == 'zero_quaternion':
        obj['pose']['orientation'] = dict(x=0., y=0., z=0., w=0.)
    else:
        obj['primitive_poses'][0]['position']['x'] = float(mutation)
    with pytest.raises(ValueError):
        compare_attachment(value, pose())


def test_duplicate_world_representation_is_not_accepted():
    value = scene()
    value['world']['collision_objects'] = [dict(id='target_cube')]
    assert not compare_attachment(value, pose())['match']


def test_calibration_generation_frozen_at_request_and_stale_reply_cannot_count():
    audit = start()
    token = audit.begin(3.)
    assert token['expected_pose'] == pose()
    audit.on_candidate(candidate(.0002), 3.05)
    superseded = audit.complete(token, scene(), 3.1)
    assert superseded['final_state'] == 'UNOBSERVED' and not audit.errors
    assert audit.complete(token, scene(), 3.2) is None
    assert audit.begin(3.4) is None
    next_token = audit.begin(3.6)
    assert next_token['candidate_generation'] == 2
    assert next_token['expected_pose'] == pose(.0002)
    value = scene()
    value['robot_state']['attached_collision_objects'][0]['object']['primitive_poses'][0] = pose(.0002)
    assert audit.complete(next_token, value, 3.7)['final_state'] == 'SUCCESS'


def test_phase_transition_supersedes_inflight_reply():
    audit = start()
    token = audit.begin(3.)
    audit.on_state(dict(step='object_released'), 3.1)
    assert audit.complete(token, scene(), 3.2)['final_state'] == 'UNOBSERVED'
    assert audit.begin(4.) is None


def test_wall_clock_timeout_retained_and_late_reply_ignored():
    audit = start()
    token = audit.begin(3.)
    assert audit.expire(4.99) is None
    assert audit.expire(5.)['final_state'] == 'FAILED'
    assert audit.complete(token, scene(), 5.1) is None
    finish_phases(audit)
    assert audit.result()['final_state'] == 'FAILED'
    assert any('timed out' in error for error in audit.result()['errors'])


@pytest.mark.parametrize('terminal', [None, 'FAILED', 'SUCCESS'])
def test_terminal_success_without_live_coverage_cannot_pass(terminal):
    audit = AttachmentReadback()
    audit.terminal = terminal
    result = audit.result()
    assert result['final_state'] == 'FAILED' and not result['phases']


def test_matched_lift_and_descent_are_required_and_report_scope_is_limited():
    audit = start()
    finish_phases(audit)
    result = audit.result()
    assert result['final_state'] == 'SUCCESS'
    assert result['phases'] == ['descent', 'lift']
    assert result['execution_modified'] is result['collision_policy_modified'] is False
    assert result['scene_transactionally_locked'] is result['path_collision_proof'] is False
    assert audit.begin(20.) is None


def test_request_limit_is_finite_and_reported_as_failure():
    audit = start()
    audit.requests = MAXIMUM_REQUESTS
    assert audit.begin(3.) is None
    assert 'request limit reached' in audit.result()['errors']


@pytest.mark.parametrize('value', [None, {}, dict(candidate_id='bad', object_in_hand_pose=pose(), extra=float('nan'))])
def test_malformed_execution_candidates_cannot_be_substituted(value):
    audit = start()
    audit.on_candidate(value, 3.)
    assert audit.candidate is None and audit.begin(5.) is None
    assert audit.errors


def test_parser_only_accepts_observer_source_and_keeps_full_report():
    root = Path(__file__).resolve().parents[3]
    spec = importlib.util.spec_from_file_location('physics_readback_parser', root / 'scripts/run_gazebo_physics_benchmark.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    audit = start()
    finish_phases(audit)
    line = '[attachment_readback_observer-12] [INFO] Attachment readback: ' + json.dumps(audit.result())
    assert module.parse_attachment_readback(line) == audit.result()
    assert module.parse_attachment_readback(line.replace('attachment_readback_observer', 'other')) is None
    assert module.parse_attachment_readback(line.split('{')[0] + '{broken') is None


def test_real_ros_planning_scene_serialization_is_supported():
    msgs = pytest.importorskip('moveit_msgs.msg')
    shapes = pytest.importorskip('shape_msgs.msg')
    convert = pytest.importorskip('rosidl_runtime_py.convert')
    value = msgs.PlanningScene()
    attached = msgs.AttachedCollisionObject()
    attached.link_name = attached.object.header.frame_id = 'panda_hand'
    attached.object.id = 'target_cube'
    attached.touch_links = TOUCH_LINKS[:]
    attached.object.pose.orientation.w = 1.
    primitive = shapes.SolidPrimitive(type=1, dimensions=[.05, .05, .08])
    attached.object.primitives = [primitive]
    geometry = pytest.importorskip('geometry_msgs.msg')
    local = geometry.Pose()
    for axis, number in pose()['position'].items():
        setattr(local.position, axis, number)
    for axis, number in pose()['orientation'].items():
        setattr(local.orientation, axis, number)
    attached.object.primitive_poses = [local]
    value.robot_state.attached_collision_objects = [attached]
    assert compare_attachment(convert.message_to_ordereddict(value), pose())['match']
