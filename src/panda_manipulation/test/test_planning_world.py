"""Collision import must retain the actual supported SDF geometry."""

import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

from panda_manipulation.physics_benchmark import (
    CHALLENGE_SCENARIOS,
    write_trial_world,
)
from panda_manipulation.planning_world import (
    collision_world_scene,
    planning_model_manifest,
    robot_base_translation,
    scene_geometry_matches,
)

import pytest


PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds/panda_table.sdf'
ROBOT = PACKAGE / 'urdf/panda_gz.urdf.xacro'


def test_world_import_retains_all_boxes_and_infinite_ground_plane():
    """Require table dimensions, four legs, pedestal and both obstacles."""
    scene = collision_world_scene(WORLD, ROBOT)
    boxes = {box['id']: box for box in scene['boxes']}
    assert len(boxes) == 9
    assert boxes['table']['size'] == [0.9, 1.1, 0.06]
    assert boxes['table']['pose_xyz'] == [0.65, 0.0, -0.03]
    assert boxes['target_cube']['pose_xyz'] == [0.52, 0.0, 0.04]
    assert boxes['static_auxiliary_obstacle']['pose_xyz'] == [
        0.37, -0.24, 0.15,
    ]
    assert sum(key.startswith('work_table/') for key in boxes) == 4
    assert scene['planes'] == [{
        'id': 'ground_plane', 'coefficients': [0.0, 0.0, 1.0, 0.0],
        'pose_xyz': [0.0, 0.0, -0.72],
    }]
    assert scene['base_translation_world'] == [0.0, 0.0, 0.72]
    assert scene['mounting_contacts'] == [{
        'object': 'robot_pedestal', 'link': 'panda_link0',
    }]


@pytest.mark.parametrize('scenario', CHALLENGE_SCENARIOS)
def test_challenge_world_import_uses_physics_geometry(tmp_path, scenario):
    """Import all three worlds produced by the existing physical runner."""
    path = tmp_path / 'trial.sdf'
    write_trial_world(
        WORLD, path, scenario.target_x, scenario.target_y,
        scenario.obstacle_pose_xyz, scenario.obstacle_size_xyz,
    )
    scene = collision_world_scene(path, ROBOT)
    boxes = {box['id']: box for box in scene['boxes']}
    assert boxes['target_cube']['pose_xyz'] == [
        scenario.target_x, scenario.target_y, 0.04,
    ]
    assert boxes['obstacle_block']['size'] == list(scenario.obstacle_size_xyz)
    assert boxes['obstacle_block']['pose_xyz'] == list(
        scenario.obstacle_pose_xyz
    )


@pytest.mark.parametrize('xpath,text,attribute', [
    ("./world/model[@name='work_table']/link[@name='table_top']/pose",
     '0.65 0 0.69 0 0 0.2', None),
    ("./world/model[@name='target_cube']/pose", 'nan 0 0.76 0 0 0', None),
    ("./world/model[@name='target_cube']/pose", None,
     ('relative_to', 'world')),
    ("./world/model[@name='obstacle_block']/static", 'false', None),
    ("./world/model[@name='robot_pedestal']/pose", '0 0 0.30 0 0 0', None),
    ("./world/model[@name='ground_plane']"
     '/link/collision/geometry/plane/normal',
     '0 0 0', None),
    ("./world/model[@name='obstacle_block']"
     '/link/collision/geometry/box/size',
     '0.12 -0.12 0.18', None),
])
def test_invalid_geometry_fails_closed(tmp_path, xpath, text, attribute):
    """Reject rotations, frame references, bad dimensions and mounting."""
    tree = ET.parse(WORLD)
    element = tree.getroot().find(xpath)
    assert element is not None
    if text is not None:
        element.text = text
    if attribute is not None:
        element.set(*attribute)
    path = tmp_path / 'invalid.sdf'
    tree.write(path)
    with pytest.raises(ValueError):
        collision_world_scene(path, ROBOT)


@pytest.mark.parametrize('tag', ['include', 'frame', 'actor'])
def test_unresolved_world_content_is_not_silently_dropped(tmp_path, tag):
    """Do not invent transforms or omit external collision geometry."""
    tree = ET.parse(WORLD)
    ET.SubElement(tree.getroot().find('world'), tag)
    path = tmp_path / 'unsupported.sdf'
    tree.write(path)
    with pytest.raises(ValueError):
        collision_world_scene(path, ROBOT)


def test_unsupported_shape_and_duplicate_collision_fail_closed(tmp_path):
    """Reject unsupported shapes and duplicate aliases instead of guessing."""
    tree = ET.parse(WORLD)
    geometry = tree.getroot().find(
        "./world/model[@name='obstacle_block']/link/collision/geometry"
    )
    geometry.remove(geometry.find('box'))
    ET.SubElement(geometry, 'mesh')
    path = tmp_path / 'mesh.sdf'
    tree.write(path)
    with pytest.raises(ValueError):
        collision_world_scene(path, ROBOT)
    tree = ET.parse(WORLD)
    world = tree.getroot().find('world')
    world.append(deepcopy(world.find("model[@name='obstacle_block']")))
    tree.write(path)
    with pytest.raises(ValueError):
        collision_world_scene(path, ROBOT)


def test_mounting_mismatch_is_rejected(tmp_path):
    """The base transformation must come from the explicit fixed joint."""
    tree = ET.parse(ROBOT)
    origin = tree.getroot().find("./joint[@name='panda_world_joint']/origin")
    origin.set('rpy', '0 0 0.1')
    path = tmp_path / 'robot.xacro'
    tree.write(path)
    with pytest.raises(ValueError):
        robot_base_translation(path)


def test_geometry_comparison_rejects_missing_or_changed_geometry():
    """Only insignificant floating-point roundoff may differ."""
    scene = collision_world_scene(WORLD, ROBOT)
    assert scene_geometry_matches(scene, deepcopy(scene))
    actual = deepcopy(scene)
    actual['boxes'][0]['pose_xyz'][2] += 1e-10
    assert scene_geometry_matches(actual, scene)
    actual['boxes'][0]['pose_xyz'][2] += 0.001
    assert not scene_geometry_matches(actual, scene)
    assert not scene_geometry_matches({}, scene)
    actual = deepcopy(scene)
    actual['boxes'].pop()
    assert not scene_geometry_matches(actual, scene)


def test_articulated_environment_is_not_treated_as_static_link_poses(tmp_path):
    """Joint-dependent environment transforms require a real SDF resolver."""
    tree = ET.parse(WORLD)
    model = tree.getroot().find("./world/model[@name='work_table']")
    ET.SubElement(model, 'joint', name='moving_leg', type='revolute')
    path = tmp_path / 'articulated.sdf'
    tree.write(path)
    with pytest.raises(ValueError):
        collision_world_scene(path, ROBOT)


def test_model_manifest_binds_collision_assets_and_effective_configuration(
    tmp_path,
):
    """Portable signatures must change with mesh or planner inputs."""
    mesh = tmp_path / 'finger.stl'
    mesh.write_bytes(b'collision mesh fixture')
    parameters = {
        'robot_description': (
            '<robot name="panda"><link name="panda_hand"><collision>'
            f'<geometry><mesh filename="{mesh.as_uri()}"/></geometry>'
            '</collision></link></robot>'
        ),
        'robot_description_semantic': '<robot name="panda"/>',
        'ompl': {'panda_arm': {'longest_valid_segment_fraction': 0.001}},
    }
    manifest = planning_model_manifest(parameters, tmp_path)
    assert len(manifest['collision_mesh_files']) == 1
    assert str(tmp_path) not in str(manifest)
    mesh.write_bytes(b'changed collision mesh')
    changed = planning_model_manifest(parameters, tmp_path)
    assert changed['sha256'] != manifest['sha256']
    assert changed['collision_urdf_sha256'] == (
        manifest['collision_urdf_sha256']
    )
    parameters['ompl']['panda_arm']['longest_valid_segment_fraction'] = 0.01
    assert planning_model_manifest(parameters, tmp_path)['sha256'] != (
        changed['sha256']
    )
    with pytest.raises(ValueError):
        planning_model_manifest(parameters, tmp_path / 'different-package')


def test_model_manifest_rejects_unresolved_or_missing_collision_assets(
    tmp_path,
):
    """Never fingerprint an unloaded mesh or a guessed external resource."""
    for uri in (
        'https://example.com/finger.stl', 'package://panda/finger.stl',
    ):
        parameters = {'robot_description': (
            '<robot><link><collision><geometry>'
            f'<mesh filename="{uri}"/></geometry></collision></link></robot>'
        )}
        with pytest.raises(ValueError):
            planning_model_manifest(parameters, tmp_path)
    with pytest.raises(ValueError):
        planning_model_manifest({'robot_description': '<robot/>'}, tmp_path)


def test_manifest_accepts_only_known_package_and_binds_same_mesh(tmp_path):
    mesh = tmp_path / 'finger.stl'
    mesh.write_bytes(b'fixture')
    def parameters(uri):
        return {'robot_description': f'<robot><link><collision><geometry><mesh filename="{uri}"/></geometry></collision></link></robot>'}
    package_uri = 'package://moveit_resources_panda_description/finger.stl'
    assert planning_model_manifest(parameters(package_uri), tmp_path) == planning_model_manifest(parameters(mesh.as_uri()), tmp_path)
    for uri in ('package://moveit_resources_panda_description/../finger.stl', package_uri + '?query', package_uri + '#fragment'):
        with pytest.raises(ValueError):
            planning_model_manifest(parameters(uri), tmp_path)
