"""Exact launch-source identity and the optional Panda hand FK witness at shared task admission."""
from hashlib import sha256
from math import asin, dist, isfinite
from pathlib import Path


HASH_KEYS = ('robot_description_sha256', 'robot_description_semantic_sha256', 'world_sha256')
FK_POLICY = 'measured_panda_hand_fk_v1'


def model_hashes(urdf, srdf, world):
    if not urdf or not srdf:
        raise ValueError('empty admission model')
    return dict(zip(HASH_KEYS, (sha256(urdf.encode()).hexdigest(), sha256(srdf.encode()).hexdigest(),
                                sha256(Path(world).read_bytes()).hexdigest()), strict=True))


def verify_model(record, expected):
    for key in HASH_KEYS:
        if not expected.get(key) or record.get(key) != expected[key]:
            raise ValueError('task launch and admission differ: ' + key)


def verify_fk(record, urdf, solver=None):
    from .start_scene_admission import NAMES
    from panda_manipulation_cpp.endpoint_fk import EndpointFk
    joint, witness = record['joint_state'], record['endpoint_fk']
    if (joint['names'] != NAMES or len(joint['positions']) != 9 or not all(map(isfinite,joint['positions']))
            or witness['policy'] != FK_POLICY or witness['joint_stamp_ns'] != joint['stamp_ns']
            or witness['frame_id'] != 'panda_link0' or witness['link'] != 'panda_hand'
            or sha256(urdf.encode()).hexdigest() != record['robot_description_sha256']):
        raise ValueError('unbound measured Panda FK')
    predicted = (solver or EndpointFk(urdf)).pose(joint['positions'][:7])
    actual = witness['moveit_pose']
    if len(actual) != 7 or not all(map(isfinite,actual)) or abs(sum(x*x for x in actual[3:])-1.) > 1e-8:
        raise ValueError('invalid MoveIt FK pose')
    # Compare antipodal unit quaternions without the precision loss of acos near identity.
    chord = min(dist(actual[3:],predicted[3:]),dist(actual[3:],[-x for x in predicted[3:]]))
    translation, angle = dist(actual[:3],predicted[:3]), 4*asin(min(1.,chord/2))
    if translation > 1e-6 or angle > 1e-6:
        raise ValueError(f'MoveIt and KDL hand FK differ: {translation} m, {angle} rad')
    return dict(position_error_m=translation, angle_error_rad=angle, pose=predicted)


def installed_descriptions(profile):
    from ament_index_python.packages import get_package_share_directory
    from .finger_contact_geometry import configure
    from moveit_configs_utils import MoveItConfigsBuilder
    share=Path(get_package_share_directory('panda_manipulation'))
    cfg=(MoveItConfigsBuilder('panda',package_name='moveit_resources_panda_moveit_config')
         .robot_description(file_path=str(share/'urdf/panda_gz.urdf.xacro')).to_moveit_configs())
    return configure(cfg.robot_description['robot_description'],profile),cfg.robot_description_semantic['robot_description_semantic']


def verify_terminal(task, world, profile):
    record=task.get('start_scene_admission')
    if not isinstance(record,dict):
        raise ValueError('shared start admission witness missing from terminal')
    urdf,srdf=installed_descriptions(profile)
    verify_model(record,model_hashes(urdf,srdf,world))
    checked=verify_fk(record,urdf)
    observed=task['endpoint_fk_agreement']
    if any(not isfinite(observed[k]) or abs(observed[k]-checked[k])>1e-12 for k in ('position_error_m','angle_error_rad')):
        raise ValueError('task FK verdict does not reproduce')
    return checked


def python_launch_binding(context):
    from launch.actions import SetLaunchConfiguration
    from launch.substitutions import LaunchConfiguration
    get=lambda name:LaunchConfiguration(name).perform(context)
    if get('start_scene_admission_policy')=='none':
        if get('verify_workcell_fk').lower()=='true':raise ValueError('FK witness requires shared start admission')
        values=dict.fromkeys(HASH_KEYS,'');urdf=''
    else:
        urdf,srdf=installed_descriptions(get('finger_contact_profile'))
        values=model_hashes(urdf,srdf,get('world'))
    return [SetLaunchConfiguration('python_expected_'+k,v) for k,v in values.items()]+[
        SetLaunchConfiguration('python_fk_xml',urdf if get('verify_workcell_fk').lower()=='true' else '')]
