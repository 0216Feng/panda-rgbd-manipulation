"""Opt-in fingertip collision geometry for a Gazebo contact experiment."""
from math import pi
from hashlib import sha256
import csv
import re
from xml.etree import ElementTree as ET

STOCK = 'stock'
FLAT = 'flat_pad_v1'
PROFILES = (STOCK, FLAT)
PAD_SIZE_M = (.015, .0006, .012)
PAD_CENTER_M = (0., -.00005, .044)
FINGER_LINKS = ('panda_leftfinger', 'panda_rightfinger')
FIXED_PAD_SCENE = 'fixed.nominal.01'
PAD_QUALIFICATION_POLICY = 'bounded_hand_flat_pad_qualification_v1'
PAD_STOP_POLICY = 'prospective_flat_pad_moving_arm_stop_v1'
PAD_FORMAL_POLICY = 'bounded_hand_flat_pad_formal_v1'
PAD_FORMAL_STOP_POLICY = 'prospective_flat_pad_formal_stop_v1'
PAD_SPAWN_MARKER = 'flat_pad_v1 Gazebo robot_description sha256: '


def validate_profile(profile):
    if profile not in PROFILES:
        raise ValueError('unknown diagnostic finger contact profile')
    return profile


def collision_names(profile):
    """Exact Gazebo names for the two opposed surfaces, not all contacts on each link."""
    suffix = '_diagnostic_flat_pad_collision_1' if validate_profile(profile) == FLAT else '_collision'
    return tuple(f'panda::{link}::{link}{suffix}' for link in FINGER_LINKS)


def pad_source_binding(snapshot):
    body=(snapshot or {}).get('body',{})
    binding=body.get('acquisition_binding')
    if isinstance(binding,dict) and binding.get('policy') in (PAD_QUALIFICATION_POLICY,PAD_FORMAL_POLICY):
        if binding.get('source_commit')!=body.get('source_commit'):
            raise ValueError('pad acquisition binding and RGB-D source differ')
    return binding


def qualified_pad_scene(scene, binding):
    modes={PAD_QUALIFICATION_POLICY:'qualification',PAD_FORMAL_POLICY:'cohort'}
    if not isinstance(binding,dict) or binding.get('policy') not in modes:
        return False
    from .regression_scene import definition
    try:
        declared=definition(scene)
    except ValueError:
        return False
    return (binding.get('scene_id')==scene and binding.get('family')==declared['family']
            and binding.get('mode')==modes[binding['policy']] and binding.get('candidate')=='outside_stock_pivot40_v1'
            and all(isinstance(binding.get(k),str)
                and re.fullmatch(pattern,binding[k]) for k,pattern in (('source_commit','[0-9a-f]{40}'),
                    ('plan_id','[0-9a-f]{64}'),('run_id','[0-9a-f]{32}'))))


def fixed_pad_scope(enabled, profile, *, scene, guarded, lift_time, hand, release, binding=None):
    if type(enabled) is not bool:
        raise ValueError('fixed pad diagnostic must be explicitly enabled')
    if enabled and not (profile==FLAT and (scene==FIXED_PAD_SCENE and binding is None or qualified_pad_scene(scene,binding))
                        and guarded is True and lift_time=='off'
                        and hand=='shared_hand_effort_execution_v2' and release=='quintic_release_v1'):
        raise ValueError('fixed pad diagnostic needs the guarded nominal simulation with original lift timing')
    return FLAT if enabled else STOCK


def native_fixed_pad_scope(scene, peer_hash, *, guarded, hand, release, binding=None):
    if not scene:
        return STOCK
    if not isinstance(peer_hash,str) or re.fullmatch('[0-9a-f]{64}',peer_hash) is None:
        raise ValueError('native fixed pad diagnostic requires the exact shared URDF hash')
    return fixed_pad_scope(True, FLAT, scene=scene, guarded=guarded, lift_time='off', hand=hand, release=release,
                           binding=binding)


def require_pad_stop(snapshot, model, *, guarded, scene=None):
    body=(snapshot or {}).get('body',{})
    binding=body.get('acquisition_binding') or {}
    from .regression_scene import definition
    bound_scene=binding.get('scene_id') if isinstance(binding,dict) else None
    try:fixed=definition(bound_scene)['family']=='fixed'
    except ValueError:fixed=False
    scope=(binding.get('policy'),binding.get('mode')) if isinstance(binding,dict) else None
    admitted=(scope==(PAD_STOP_POLICY,'qualification') and bound_scene==FIXED_PAD_SCENE
              or scope==(PAD_FORMAL_STOP_POLICY,'cohort') and fixed)
    if not (admitted and guarded is True and isinstance(model,str) and re.fullmatch('[0-9a-f]{64}',model)
            and binding.get('family')=='stop' and scene in (None,bound_scene)
            and binding.get('source_commit')==body.get('source_commit')):
        raise ValueError('flat-pad arm stop requires a dedicated sealed fixed input and guarded execution')
    for key,length in (('source_commit',40),('plan_id',64),('run_id',32)):
        value=binding.get(key)
        if not isinstance(value,str) or re.fullmatch('[0-9a-f]{'+str(length)+'}',value) is None:
            raise ValueError('flat-pad stop input identity is incomplete')


def installed_pad_spawn_digest():
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from .robot_description import build_gazebo_robot_description

    share=Path(get_package_share_directory('panda_manipulation'))
    xml=build_gazebo_robot_description(str(share/'urdf/panda_gz.urdf.xacro'))
    return sha256(configure(xml,FLAT).encode()).hexdigest()


def verify_pad_spawn(lines, expected):
    values=[line.split(PAD_SPAWN_MARKER,1)[1].strip() for line in lines if PAD_SPAWN_MARKER in line]
    if values!=[expected] or not isinstance(expected,str) or re.fullmatch('[0-9a-f]{64}',expected) is None:
        raise ValueError('actual Gazebo pad spawn model fingerprint differs')


def task_contact_profile(task):
    enabled = task.get('fixed_pad_diagnostic',False)
    binding=pad_source_binding(task.get('controlled_target_snapshot')) if enabled else None
    if 'native_postplan_hold' in task:
        return fixed_pad_scope(enabled,task.get('finger_contact_profile',STOCK),scene=task.get('fixed_pad_scene'),
            guarded=all(task.get(key) is True for key in ('native_postplan_hold','native_center_stock_pinch',
                'stock_pitch_compensation','native_release_midpoints')) and not task.get('native_arm_cancel_probe',False),
            lift_time='off',hand=task.get('gripper_execution_policy'),
            release=(task.get('native_bounded_hand_runtime') or {}).get('release_waveform'),binding=binding)
    return fixed_pad_scope(enabled, task.get('finger_contact_profile',STOCK),scene=task.get('fixed_pad_scene'),
        guarded=all(task.get(key) is True for key in ('enable_held_dispatch','batched_held_tail',
            'compact_held_read','stock_pitch_compensation','held_gc_boundary')) and not task.get('slow_checked_carry',False),
        lift_time=task.get('fixed_lift_time_profile','off'),hand=task.get('gripper_execution_policy'),
        release=(task.get('hand_effort_runtime') or {}).get('release_waveform'),binding=binding)


def require_experiment(profile, *, frozen_path, controlled, stamped_hold, calibrated_refresh, owned_stop=False):
    if validate_profile(profile) != STOCK and (
            frozen_path or not controlled or not (stamped_hold or calibrated_refresh or owned_stop is True)):
        raise ValueError('finger contact geometry requires controlled stamped hold or calibrated lift, or a sealed owned stop, without a frozen path')


def configure(xml, profile):
    if validate_profile(profile) == STOCK:
        return xml
    root = ET.fromstring(xml)
    for index, name in enumerate(FINGER_LINKS):
        links = root.findall(f'./link[@name="{name}"]')
        if len(links) != 1:
            raise ValueError('flat pads require both stock Panda finger links')
        link, = links
        original = link.findall('collision')
        mesh = original[0].find('geometry/mesh') if len(original)==1 else None
        if mesh is None or not mesh.get('filename', '').endswith('/finger.stl'):
            raise ValueError('flat pads require the original Panda finger collision mesh')
        # Keep the stock collision shell. The inner face extends 0.35 mm
        # inward from the finger link origin, ahead of the mesh high point.
        side = 1 if index == 0 else -1
        # SDFormat treats a name without the link prefix as a lumped body
        # and may omit the link's contact surface parameters.
        collision = ET.SubElement(link, 'collision', name=f'{name}_diagnostic_flat_pad')
        xyz = (PAD_CENTER_M[0], side*PAD_CENTER_M[1], PAD_CENTER_M[2])
        ET.SubElement(collision, 'origin', xyz=' '.join(map(str, xyz)), rpy=f'0 0 {index*pi}')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=' '.join(map(str, PAD_SIZE_M)))
    return ET.tostring(root, encoding='unicode')


def launch_description(context, *, base_xml, config_name, gazebo_spawn_receipt=False):
    from launch.actions import LogInfo,SetLaunchConfiguration
    from launch.substitutions import LaunchConfiguration
    profile = LaunchConfiguration('finger_contact_profile').perform(context)
    xml=configure(base_xml,profile)
    actions=[SetLaunchConfiguration(config_name,xml)]
    if profile==FLAT and gazebo_spawn_receipt:
        actions.append(LogInfo(msg=PAD_SPAWN_MARKER+sha256(xml.encode()).hexdigest()))
    return actions


def matched_peer_xml(stock,expected):
    xml=configure(stock,FLAT)
    if sha256(xml.encode()).hexdigest()!=expected:
        raise ValueError('native flat-pad URDF does not match the peer model')
    return xml


def pad_receipts(path):
    labels={'target_cube::target_link::collision',*collision_names(FLAT)}
    with path.open(newline='') as stream:
        return sum(r['bilateral_contact']=='True' and r['rotation_elevated']=='True'
                   and labels<=set(r['contact_names'].split('|')) for r in csv.DictReader(stream))
