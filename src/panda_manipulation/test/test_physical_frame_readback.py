"""Parent frames and rigid-link lumping, without Gazebo or controllers."""
from copy import deepcopy
from math import pi
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

import pytest
from panda_manipulation.physical_frame_readback import PoseGraph, project
from panda_manipulation.geometry import quaternion_from_euler


def fixture():
    scene = NS(model=[NS(id=1, name='panda', model=[], link=[NS(id=2, name='world'), NS(id=3, name='panda_link7')]),
                      NS(id=4, name='target_cube', model=[], link=[])])
    def pose(id, name, x, y, z, yaw=0.):
        return NS(id=id, name=name, position=NS(x=x, y=y, z=z), orientation=quaternion_from_euler(0., 0., yaw))
    message = NS(header=NS(stamp=NS(sec=1, nsec=0)), pose=[pose(1, 'panda', 1., 2., 3., pi/2),
        pose(2, 'world', 0., 0., 0.), pose(3, 'panda_link7', .2, 0., .8), pose(4, 'target_cube', 1., 2.2, 3.8)])
    urdf = ET.fromstring('<robot><joint type="fixed"><parent link="world"/><child link="panda_link0"/><origin xyz="0 0 .72"/></joint>'
        '<joint type="fixed"><parent link="panda_link7"/><child link="panda_hand"/><origin xyz=".1 0 .1" rpy="0 0 0"/></joint></robot>')
    return scene, message, urdf


def test_parent_rotation_and_fixed_lumping_are_not_assumed_world_coordinates():
    scene, message, urdf = fixture()
    result = project(scene, [message], urdf)
    frame = result['frames'][0]
    assert list(frame['physical_hand']['position'].values()) == pytest.approx([1., 2.3, 3.9])
    assert list(frame['physical_base']['position'].values()) == pytest.approx([1., 2., 3.72])
    assert result['base_anchor']['derived_rigid_frame'] and result['hand_anchor']['derived_rigid_frame']
    assert not result['joint_fk_used_for_hand_pose'] and not result['grasp_success_verified'] and not result['qualification']


@pytest.mark.parametrize('fault', ('duplicate_id', 'duplicate_path', 'zero_id', 'boolean_id', 'empty_name', 'scoped_name'))
def test_scene_identity_is_unambiguous(fault):
    scene, _, _ = fixture()
    if fault == 'duplicate_id': scene.model[0].link[0].id = 1
    elif fault == 'duplicate_path': scene.model[0].link.append(NS(id=8, name='world'))
    elif fault == 'zero_id': scene.model[0].id = 0
    elif fault == 'boolean_id': scene.model[0].id = True
    elif fault == 'empty_name': scene.model[0].name = ''
    else: scene.model[0].name = 'panda::other'
    with pytest.raises(ValueError): PoseGraph(scene)


@pytest.mark.parametrize('fault', ('duplicate', 'renamed', 'missing_parent', 'cycle', 'nan', 'zero_quaternion', 'nonnormalized'))
def test_missing_changed_or_invalid_geometry_is_rejected(fault):
    scene, message, _ = fixture()
    graph = PoseGraph(scene)
    if fault == 'duplicate': message.pose.append(deepcopy(message.pose[0]))
    elif fault == 'renamed': message.pose[2].name = 'another_link'
    elif fault == 'missing_parent': message.pose.pop(0)
    elif fault == 'cycle': graph.entities[1]['parent'] = 3
    elif fault == 'nan': message.pose[2].position.x = float('nan')
    elif fault == 'nonnormalized': message.pose[2].orientation = NS(x=0., y=0., z=0., w=2.)
    else: message.pose[2].orientation = NS(x=0., y=0., z=0., w=0.)
    with pytest.raises(ValueError): graph.world_poses(message, [3])


@pytest.mark.parametrize('fault', ('nonfixed', 'cycle', 'invalid_origin', 'missing_parent', 'duplicate_child', 'unknown_frame'))
def test_only_verified_fixed_chains_can_represent_lumped_hand(fault):
    scene, _, urdf = fixture()
    joint = urdf.findall('joint')[-1]
    if fault == 'nonfixed': joint.set('type', 'revolute')
    elif fault == 'cycle': joint.find('parent').set('link', 'panda_hand')
    elif fault == 'invalid_origin': joint.find('origin').set('xyz', 'nan 0 0')
    elif fault == 'missing_parent': joint.remove(joint.find('parent'))
    elif fault == 'duplicate_child': urdf.append(deepcopy(joint))
    with pytest.raises(ValueError): PoseGraph(scene).anchor(urdf, 'unknown' if fault == 'unknown_frame' else 'panda_hand')


@pytest.mark.parametrize('fault', ('zero', 'negative', 'nsec', 'repeat', 'rollback', 'no_frames', 'target_missing'))
def test_projection_refuses_unverifiable_time_or_target(fault):
    scene, message, urdf = fixture()
    messages = [message]
    if fault == 'zero': message.header.stamp.sec = 0
    elif fault == 'negative': message.header.stamp.sec = -1
    elif fault == 'nsec': message.header.stamp.nsec = 1000000000
    elif fault == 'repeat': messages.append(deepcopy(message))
    elif fault == 'rollback':
        messages.append(deepcopy(message)); messages[0].header.stamp.sec = 2
    elif fault == 'no_frames': messages = []
    else: scene.model.pop()
    with pytest.raises(ValueError): project(scene, messages, urdf)


def test_nested_parent_models_use_ids_even_with_reused_link_names():
    scene, _, _ = fixture()
    scene.model[0].model.append(NS(id=5, name='nested', model=[], link=[NS(id=6, name='world')]))
    graph = PoseGraph(scene)
    assert graph.paths['panda::world'] != graph.paths['panda::nested::world']


def test_cli_refuses_replacement_before_loading_runtime_or_inputs(tmp_path):
    import audit_gazebo_frames as cli
    output = tmp_path/'original.json'
    output.write_text('retained')
    with pytest.raises(SystemExit):
        cli.main(['--scene', 'missing', '--poses', 'missing', '--urdf', 'missing', '--output', str(output)])
    assert output.read_text() == 'retained'


def test_input_size_limit_is_checked_before_runtime_loading(tmp_path, monkeypatch):
    import audit_gazebo_frames as cli
    large = tmp_path/'large'
    large.write_bytes(b'123456')
    monkeypatch.setattr(cli, 'MAXIMUM_INPUT_BYTES', 5)
    monkeypatch.setattr(cli, 'message_types', lambda: pytest.fail('loaded runtime before size refusal'))
    with pytest.raises(SystemExit):
        cli.main(['--scene', str(large), '--poses', str(large), '--urdf', str(large), '--output', str(tmp_path/'report')])
    assert not (tmp_path/'report').exists()


def test_concatenated_pose_json_uses_structured_decoder_and_never_truncates(monkeypatch):
    import audit_gazebo_frames as cli
    from google.protobuf import json_format
    monkeypatch.setattr(json_format, 'ParseDict', lambda value, message: setattr(message, 'value', value))
    rows = cli.decode_messages(' \n{} {"id": 2}\n', NS)
    assert [row.value for row in rows] == [{}, {'id': 2}]
    monkeypatch.setattr(cli, 'MAXIMUM_FRAMES', 1)
    with pytest.raises(ValueError, match='limit'): cli.decode_messages('{} {}', NS)
    with pytest.raises(ValueError): cli.decode_messages('{} partial', NS)
