"""Validate the opt-in SDF publisher without changing legacy defaults."""

import importlib.util
import sys
from copy import deepcopy
from pathlib import Path

from panda_manipulation.planning_world import (
    collision_world_scene, scene_geometry_matches,
)
from panda_manipulation.scene_manager import (
    DEFAULT_SCENE, merge_mounting_contacts, scene_message, sdf_scene,
)

import pytest


ROOT = Path(__file__).resolve().parents[3]
PACKAGE = ROOT / 'src/panda_manipulation'
WORLD = PACKAGE / 'worlds/panda_table.sdf'
ROBOT = PACKAGE / 'urdf/panda_gz.urdf.xacro'


def probe_module():
    """Load the actual readback contract used by the live probe."""
    scripts = str(ROOT / 'scripts')
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    spec = importlib.util.spec_from_file_location(
        'scene_readback_probe', ROOT / 'scripts/check_static_scene.py',
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def ros_scene():
    """Represent the world-frame reply with existing self-collision pairs."""
    messages = pytest.importorskip('moveit_msgs.msg')
    matrix = messages.AllowedCollisionMatrix(
        entry_names=['panda_link0', 'panda_link1'],
        entry_values=[
            messages.AllowedCollisionEntry(enabled=[False, True]),
            messages.AllowedCollisionEntry(enabled=[True, False]),
        ],
    )
    description = sdf_scene(str(WORLD), str(ROBOT))
    scene = scene_message(description, include_target=True)
    for obj in scene.world.collision_objects:
        obj.header.frame_id = 'world'
        obj.pose.position.z = 0.72
    scene.allowed_collision_matrix = merge_mounting_contacts(
        matrix, description['scene_geometry']['mounting_contacts'],
    )
    return scene, description['scene_geometry'], matrix


def test_sdf_description_uses_exact_geometry_and_keeps_default_immutable():
    """Do not silently replace the validated physical scene defaults."""
    before = deepcopy(DEFAULT_SCENE)
    scene = sdf_scene(str(WORLD), str(ROBOT))
    assert scene['scene_geometry'] == collision_world_scene(WORLD, ROBOT)
    assert len(scene['objects']) == 10
    assert {obj['type'] for obj in scene['objects']} == {'box', 'plane'}
    assert DEFAULT_SCENE == before
    assert DEFAULT_SCENE['objects'][0]['size'] == [0.9, 1.2, 0.05]


def test_box_plane_encoding_and_target_ownership():
    """Keep the payload out of repeating execution diffs by default."""
    scene, expected, _ = ros_scene()
    assert scene_geometry_matches(
        probe_module().exact_scene_readback(scene, expected), expected,
    )
    description = sdf_scene(str(WORLD), str(ROBOT))
    message = scene_message(description)
    assert message.is_diff is True
    assert message.robot_state.is_diff is True
    assert len(message.world.collision_objects) == 9
    assert 'target_cube' not in {
        obj.id for obj in message.world.collision_objects
    }
    floor = next(obj for obj in message.world.collision_objects
                 if obj.id == 'ground_plane')
    assert list(floor.planes[0].coef) == [0., 0., 1., 0.]
    assert floor.plane_poses[0].position.z == -0.72
    assert floor.pose.orientation.w == 1.0


def test_mounting_acm_merge_is_narrow_idempotent_and_preserves_original():
    """Preserve SRDF permissions and do not overwrite task ACMs repeatedly."""
    scene, expected, original = ros_scene()
    matrix = scene.allowed_collision_matrix
    assert original.entry_names == ['panda_link0', 'panda_link1']
    assert list(original.entry_values[0].enabled) == [False, True]
    assert matrix.entry_values[0].enabled[1] is True
    assert matrix.entry_values[0].enabled[2] is True
    assert matrix.entry_values[1].enabled[2] is False
    again = merge_mounting_contacts(matrix, expected['mounting_contacts'])
    assert again == matrix


@pytest.mark.parametrize('mutation', [
    'missing', 'extra', 'duplicate', 'dimensions', 'position', 'frame',
    'rotation', 'normal', 'no_mount', 'broad_mount', 'broad_default',
])
def test_readback_rejects_geometry_or_permission_mismatch(mutation):
    """Reject partial or cosmetic parity with the frozen collision world."""
    scene, expected, _ = ros_scene()
    boxes = scene.world.collision_objects
    floor = next(obj for obj in boxes if obj.id == 'ground_plane')
    matrix = scene.allowed_collision_matrix
    if mutation == 'missing':
        boxes.pop()
    elif mutation == 'extra':
        extra = deepcopy(boxes[0])
        extra.id = 'unexpected'
        boxes.append(extra)
    elif mutation == 'duplicate':
        boxes[-1].id = boxes[0].id
    elif mutation == 'dimensions':
        boxes[0].primitives[0].dimensions[0] += 0.001
    elif mutation == 'position':
        boxes[0].pose.position.z += 0.001
    elif mutation == 'frame':
        floor.header.frame_id = 'panda_link0'
    elif mutation == 'rotation':
        floor.pose.orientation.x = 0.1
    elif mutation == 'normal':
        floor.planes[0].coef[2] = -1.0
    elif mutation == 'no_mount':
        matrix.entry_values[0].enabled[2] = False
    elif mutation == 'broad_mount':
        matrix.entry_values[1].enabled[2] = True
    elif mutation == 'broad_default':
        matrix.default_entry_names = ['panda_link1']
        matrix.default_entry_values = [True]
    with pytest.raises(ValueError):
        probe_module().exact_scene_readback(scene, expected)


@pytest.mark.parametrize('invalid', ['duplicate', 'ragged', 'asymmetric'])
def test_mounting_merge_rejects_invalid_existing_acm(invalid):
    """Never replace a malformed matrix with a permissive new one."""
    _, _, matrix = ros_scene()
    if invalid == 'duplicate':
        matrix.entry_names[1] = matrix.entry_names[0]
    elif invalid == 'ragged':
        matrix.entry_values.pop()
    else:
        matrix.entry_values[0].enabled[1] = False
    with pytest.raises(ValueError):
        merge_mounting_contacts(matrix, [
            {'object': 'robot_pedestal', 'link': 'panda_link0'},
        ])


def test_launch_defaults_and_explicit_profile_forwarding():
    """Keep existing launch behavior and wire the SDF mode end to end."""
    for name in ('gazebo_pick.launch.py', 'moveit_gazebo.launch.py'):
        text = (PACKAGE / 'launch' / name).read_text()
        assert '"scene_profile", default_value="simplified"' in text
        assert '"scene_profile": LaunchConfiguration("scene_profile")' in text
    text = (PACKAGE / 'launch/moveit_gazebo.launch.py').read_text()
    assert '"collision_world_path": ParameterValue(world' in text
    assert '"include_target_collision", default_value="false"' in text
