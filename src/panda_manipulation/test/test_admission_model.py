from copy import deepcopy
from hashlib import sha256
import pytest
from panda_manipulation.admission_model import FK_POLICY,model_hashes,verify_fk,verify_model,verify_terminal,installed_descriptions
from panda_manipulation.start_scene_admission import NAMES,HOME


def test_launch_binding_does_not_accept_well_formed_but_unrelated_hash(tmp_path):
    world=tmp_path/'world.sdf';world.write_bytes(b'world')
    expected=model_hashes('robot','semantic',world)
    for k in expected:
        with pytest.raises(ValueError):verify_model({**expected,k:'0'*64},expected)
    verify_model(expected,expected)


@pytest.mark.parametrize('task',[{},dict(start_scene_admission=None),dict(start_scene_admission=[])])
def test_terminal_without_scene_admission_retains_a_reportable_failure(monkeypatch,task):
    def unexpected(*_):
        raise AssertionError('a missing initial admission cannot be replayed as a MoveIt model')
    monkeypatch.setattr('panda_manipulation.admission_model.installed_descriptions',unexpected)
    with pytest.raises(ValueError,match='shared start admission witness missing'):
        verify_terminal(task,'unused','stock')


def test_installed_jazzy_hand_transform_and_refusals():
    from panda_manipulation_cpp.endpoint_fk import EndpointFk
    urdf,_=installed_descriptions('stock');fk=EndpointFk(urdf);pose=fk.pose(HOME[:7])
    r=dict(joint_state=dict(names=NAMES,positions=HOME,stamp_ns=7),robot_description_sha256=sha256(urdf.encode()).hexdigest(),
           endpoint_fk=dict(policy=FK_POLICY,frame_id='panda_link0',link='panda_hand',joint_stamp_ns=7,
                            moveit_pose=pose[:3]+[-v for v in pose[3:]]))
    assert verify_fk(r,urdf)['angle_error_rad']<1e-12
    for update in (dict(frame_id='world'),dict(joint_stamp_ns=8),dict(link='panda_link8'),
                   dict(moveit_pose=[pose[0]+.001,*pose[1:]]),dict(moveit_pose=pose[:3]+[0,0,0,0])):
        bad=deepcopy(r);bad['endpoint_fk'].update(update)
        with pytest.raises(ValueError):verify_fk(bad,urdf)
    with pytest.raises(ValueError):verify_fk(r,urdf+' ')
