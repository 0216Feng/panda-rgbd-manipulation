import ast
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import target_object_manager
from test_shared_placement_goal import payload
from test_placement_precheck import method as pipeline_method


def method(name, **symbols):
    tree = ast.parse(Path(target_object_manager.__file__).read_text())
    function = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = dict(json=json, String=NS, **symbols)
    exec(compile(ast.Module(body=[function], type_ignores=[]), 'target_manager_method', 'exec'), namespace)
    return namespace[name]


def message(data):
    return NS(data=json.dumps(data))


@pytest.mark.parametrize('attached', [False, True])
def test_sensor_proposals_cannot_overwrite_selected_or_calibrated_payload(attached):
    data = payload()
    updates = []
    node = NS(active_candidate_seen=False, latest_candidate=None, attached=attached,
              publish_attached=lambda: updates.append(deepcopy(node.latest_candidate)))
    propose, active = method('on_grasp_candidates'), method('on_active_grasp_candidate')
    propose(node, message(data))
    assert node.latest_candidate['candidate_id'] == data['candidates'][0]['candidate_id']
    selected = deepcopy(data['candidates'][8])
    active(node, message(selected))
    for _ in range(10):
        propose(node, message(data))
    assert node.latest_candidate == selected
    calibrated = deepcopy(selected)
    calibrated['object_in_hand_pose']['position']['x'] += .0002
    active(node, message(calibrated))
    for _ in range(10):
        propose(node, message(data))
    assert node.latest_candidate == calibrated
    assert updates == ([selected, calibrated] if attached else [])


def test_a_new_explicit_task_selection_can_replace_the_previous_one():
    data = payload()
    node = NS(active_candidate_seen=False, latest_candidate=None, attached=False)
    active = method('on_active_grasp_candidate')
    active(node, message(data['candidates'][8]))
    active(node, message(data['candidates'][16]))
    method('on_grasp_candidates')(node, message(data))
    assert node.latest_candidate == data['candidates'][16]


@pytest.mark.parametrize('invalid', [None, [], 'not a candidate'])
def test_non_dictionary_active_message_cannot_claim_ownership(invalid):
    node = NS(active_candidate_seen=False, latest_candidate='existing', attached=True)
    method('on_active_grasp_candidate')(node, message(invalid))
    assert node.active_candidate_seen is False and node.latest_candidate == 'existing'


@pytest.mark.parametrize('index', [0, 8, 16])
def test_actual_attached_scene_uses_the_execution_transform_and_keeps_touch_links(index):
    msgs = pytest.importorskip('moveit_msgs.msg')
    geometry = pytest.importorskip('geometry_msgs.msg')
    shapes = pytest.importorskip('shape_msgs.msg')
    data = payload()
    candidate = data['candidates'][index]
    scenes = []
    node = NS(active_candidate_seen=False, latest_candidate=None, attached=True,
              manage_collision_object=True, base_frame='panda_link0', attach_link='panda_hand',
              object_id='target_cube', size=[.05, .05, .08], publisher=NS(publish=scenes.append))
    node.pose_from_data = lambda value: method('pose_from_data', Pose=geometry.Pose, Dict=dict)(node, value)
    node.attached_pose = lambda: method('attached_pose', Pose=geometry.Pose)(node)
    node.collision_object = lambda *args: method(
        'collision_object', Pose=geometry.Pose, CollisionObject=msgs.CollisionObject,
        SolidPrimitive=shapes.SolidPrimitive)(node, *args)
    node.publish_attached = lambda: method(
        'publish_attached', PlanningScene=msgs.PlanningScene, CollisionObject=msgs.CollisionObject,
        AttachedCollisionObject=msgs.AttachedCollisionObject,
        TOUCH_LINKS=target_object_manager.TOUCH_LINKS)(node)
    method('on_active_grasp_candidate')(node, message(candidate))
    method('on_grasp_candidates')(node, message(data))
    node.publish_attached()
    assert len(scenes) == 2
    for scene in scenes:
        attached = scene.robot_state.attached_collision_objects[0]
        pose = attached.object.primitive_poses[0]
        local = candidate['object_in_hand_pose']
        assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx(
            tuple(local['position'][axis] for axis in ('x', 'y', 'z')))
        assert (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w) == pytest.approx(
            tuple(local['orientation'][axis] for axis in ('x', 'y', 'z', 'w')))
        assert attached.touch_links == target_object_manager.TOUCH_LINKS
        assert not scene.allowed_collision_matrix.entry_names
        assert scene.robot_state.is_diff is True and scene.is_diff is True


def test_actual_calibration_publishes_updated_transform_before_next_motion():
    data = payload()
    candidate = deepcopy(data['candidates'][8])
    calibrated = deepcopy(candidate['object_in_hand_pose'])
    calibrated['position']['x'] += .0002
    snapshots, records, failures = [], [], []
    transform = NS(transform=NS(translation=NS(x=0., y=0., z=0.), rotation=NS(x=0., y=0., z=0., w=1.)))
    node = NS(candidate=candidate, latest_physical_target_pose=[.52, 0., .76],
              physical_target_reference_pose=[.52, 0., .76],
              end_effector_link='panda_hand', base_frame='panda_link0',
              tf_buffer=NS(lookup_transform=lambda *args, **kwargs: transform),
              publish_active_candidate=lambda: snapshots.append(deepcopy(candidate)),
              record_step=lambda *args: records.append(args), finish_failed=failures.append)
    invoke = pipeline_method('calibrate_physical_object_in_hand_pose', Time=object, TransformException=Exception,
                             calibrated_object_in_hand_pose=lambda *args: calibrated,
                             translation_distance=lambda values: sum(v*v for v in values)**.5)
    assert invoke(node) is True
    assert not failures and len(snapshots) == 1
    assert snapshots[0]['object_in_hand_pose'] == calibrated
    assert records[0][0] == 'payload_grasp_calibration'
