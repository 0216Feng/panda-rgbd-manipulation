"""Import supported Gazebo collision geometry into Panda coordinates."""

from __future__ import annotations

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path
from urllib.parse import unquote, urlparse


def finite_vector(text: str, count: int, label: str) -> list[float]:
    """Require the exact finite numeric arity of a geometry field."""
    values = [float(value) for value in text.split()]
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f'{label} requires {count} finite values')
    return values


def translation(element: ET.Element) -> list[float]:
    """Reject unsupported frame references and rotations."""
    pose = element.find('pose')
    if pose is not None and pose.attrib:
        raise ValueError('collision import requires parent-relative poses')
    values = finite_vector(
        '0 0 0 0 0 0' if pose is None else pose.text or '', 6, 'pose',
    )
    if any(abs(value) > 1e-9 for value in values[3:]):
        raise ValueError('collision import requires axis-aligned poses')
    return values[:3]


def robot_base_translation(xacro_path: str | Path) -> list[float]:
    """Read the physical pipeline's explicit fixed world-to-Panda mounting."""
    root = ET.parse(xacro_path).getroot()
    joint = root.find("./joint[@name='panda_world_joint']")
    if (
        joint is None or joint.get('type') != 'fixed' or
        joint.find('parent') is None or joint.find('child') is None or
        joint.find('parent').get('link') != 'world' or
        joint.find('child').get('link') != 'panda_link0'
    ):
        raise ValueError('fixed world-to-panda_link0 joint is missing')
    origin = joint.find('origin')
    if origin is None:
        raise ValueError('Panda mounting origin is missing')
    rotation = finite_vector(origin.get('rpy', '0 0 0'), 3, 'mount rotation')
    if any(abs(value) > 1e-9 for value in rotation):
        raise ValueError('rotated Panda mounting is not supported')
    return finite_vector(origin.get('xyz', ''), 3, 'mount translation')


def collision_world_scene(
    world_path: str | Path, xacro_path: str | Path,
) -> dict:
    """Import box/plane collisions, including legs and parked obstacles."""
    root = ET.parse(world_path).getroot()
    worlds = root.findall('world')
    if len(worlds) != 1:
        raise ValueError('collision import requires exactly one SDF world')
    world = worlds[0]
    if any(world.findall(tag) for tag in ('include', 'frame', 'actor')):
        raise ValueError('included models, actors and SDF frames unsupported')
    base = robot_base_translation(xacro_path)
    boxes, planes, ids = [], [], set()
    aliases = {
        ('work_table', 'table_top'): 'table',
        ('target_cube', 'target_link'): 'target_cube',
        ('obstacle_block', 'obstacle_link'): 'obstacle_block',
        ('dynamic_obstacle', 'dynamic_obstacle_link'):
            'static_auxiliary_obstacle',
        ('robot_pedestal', 'pedestal_link'): 'robot_pedestal',
        ('ground_plane', 'link'): 'ground_plane',
    }
    for model in world.findall('model'):
        if (
            model.findall('model') or model.findall('include') or
            model.findall('frame') or model.findall('joint') or
            model.get('placement_frame')
        ):
            raise ValueError('nested models and SDF frames are unsupported')
        links = model.findall('link')
        if not any(link.findall('collision') for link in links):
            continue
        model_name = model.get('name', '')
        if (
            model_name != 'target_cube' and
            model.findtext('static', 'false').strip() not in ('true', '1')
        ):
            raise ValueError(f'collision model must be static: {model_name}')
        model_xyz = translation(model)
        for link in links:
            link_xyz = translation(link)
            collisions = link.findall('collision')
            key = (model_name, link.get('name', ''))
            if key in aliases and len(collisions) != 1:
                raise ValueError(f'aliased link requires one shape: {key}')
            for collision in collisions:
                object_id = aliases.get(key, '/'.join([
                    model_name, link.get('name', ''),
                    collision.get('name', ''),
                ]))
                if (
                    not model_name or not link.get('name') or
                    not collision.get('name') or object_id in ids
                ):
                    raise ValueError(f'duplicate/missing id: {object_id}')
                ids.add(object_id)
                xyz = [round(a + b + c - d, 9) for a, b, c, d in zip(
                    model_xyz, link_xyz, translation(collision), base,
                )]
                if not all(math.isfinite(value) for value in xyz):
                    raise ValueError('collision position overflow')
                geometry = collision.find('geometry')
                if geometry is None or len(geometry) != 1:
                    raise ValueError(f'one shape required: {object_id}')
                box, plane = geometry.find('box'), geometry.find('plane')
                if box is not None:
                    size = finite_vector(
                        box.findtext('size', ''), 3, 'box size',
                    )
                    if any(value <= 0 for value in size):
                        raise ValueError('box dimensions must be positive')
                    boxes.append({
                        'id': object_id, 'size': size, 'pose_xyz': xyz,
                    })
                elif plane is not None:
                    normal = finite_vector(
                        plane.findtext('normal', ''), 3, 'plane normal',
                    )
                    norm = math.sqrt(sum(value * value for value in normal))
                    if not math.isfinite(norm) or norm < 1e-9:
                        raise ValueError('plane normal is zero')
                    normal = [value / norm for value in normal]
                    # SDF collision planes are infinite; size is visual-only.
                    planes.append({
                        'id': object_id,
                        'coefficients': [round(v, 9) for v in normal] + [0.0],
                        'pose_xyz': xyz,
                    })
                else:
                    raise ValueError(f'unsupported shape: {object_id}')
    required = {'table', 'target_cube', 'obstacle_block', 'robot_pedestal'}
    if not required <= {box['id'] for box in boxes}:
        raise ValueError('required Panda task boxes are missing')
    pedestal = next(b for b in boxes if b['id'] == 'robot_pedestal')
    if (
        abs(pedestal['pose_xyz'][2] + pedestal['size'][2] / 2) > 1e-8 or
        any(
            abs(pedestal['pose_xyz'][i]) > pedestal['size'][i] / 2
            for i in (0, 1)
        )
    ):
        raise ValueError('pedestal is not the Panda mounting support')
    return {
        'frame_id': 'panda_link0',
        'base_translation_world': base,
        'boxes': boxes,
        'planes': planes,
        'mounting_contacts': [
            {'object': 'robot_pedestal', 'link': 'panda_link0'}
        ],
    }


def scene_geometry_matches(actual: object, expected: object) -> bool:
    """Compare consumed geometry, allowing only floating-point roundoff."""
    if type(expected) in (int, float):
        return (
            type(actual) in (int, float) and math.isfinite(actual) and
            math.isclose(actual, expected, abs_tol=1e-8, rel_tol=0.0)
        )
    if type(actual) is not type(expected):
        return False
    if isinstance(expected, dict):
        return actual.keys() == expected.keys() and all(
            scene_geometry_matches(actual[key], value)
            for key, value in expected.items()
        )
    if isinstance(expected, list):
        return len(actual) == len(expected) and all(
            scene_geometry_matches(a, b) for a, b in zip(actual, expected)
        )
    return actual == expected


def planning_model_manifest(parameters: dict, panda_share: str | Path) -> dict:
    """Bind effective kinematics, meshes and planner configuration."""
    share = Path(panda_share).resolve()
    robot = ET.fromstring(parameters['robot_description'])
    collision_robot = ET.Element('robot', robot.attrib)
    meshes = {}
    for element in robot:
        if element.tag == 'joint':
            collision_robot.append(deepcopy(element))
        elif element.tag == 'link':
            link = ET.SubElement(collision_robot, 'link', element.attrib)
            for collision in element.findall('collision'):
                copy = deepcopy(collision)
                for mesh in copy.findall('geometry/mesh'):
                    uri = urlparse(mesh.get('filename', ''))
                    if uri.query or uri.fragment:
                        raise ValueError('collision resource query/fragment is unsupported')
                    if uri.scheme == 'package' and uri.netloc == 'moveit_resources_panda_description':
                        path = (share / unquote(uri.path).lstrip('/')).resolve()
                    elif uri.scheme == 'file' and not uri.netloc:
                        path = Path(unquote(uri.path)).resolve()
                    else:
                        raise ValueError('expected resolved local Panda mesh')
                    relative = path.relative_to(share).as_posix()
                    resource = (
                        'package://moveit_resources_panda_description/'
                        + relative
                    )
                    meshes[resource] = hashlib.sha256(
                        path.read_bytes()
                    ).hexdigest()
                    mesh.set('filename', resource)
                link.append(copy)
    if not meshes:
        raise ValueError('Panda collision mesh inputs are missing')
    canonical = ET.canonicalize(ET.tostring(
        collision_robot, encoding='unicode',
    ))
    configuration = {
        key: value for key, value in parameters.items()
        if key != 'robot_description'
    }
    manifest = {
        'schema_version': 1,
        'collision_urdf_sha256': hashlib.sha256(
            canonical.encode('utf-8')
        ).hexdigest(),
        'collision_mesh_files': meshes,
        'planning_configuration_sha256': hashlib.sha256(
            json.dumps(configuration, sort_keys=True,
                       allow_nan=False).encode('utf-8')
        ).hexdigest(),
    }
    manifest['sha256'] = hashlib.sha256(json.dumps(
        manifest, sort_keys=True, allow_nan=False,
    ).encode('utf-8')).hexdigest()
    return manifest
