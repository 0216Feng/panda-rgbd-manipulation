from pathlib import Path
import shutil
import subprocess
from xml.etree import ElementTree as ET

import pytest

from panda_manipulation import finger_contact_geometry as pads
from panda_manipulation.robot_description import build_gazebo_robot_description

ROOT=Path(__file__).resolve().parents[1]
XACRO=ROOT/'urdf/panda_gz.urdf.xacro'
NAMES=('panda_leftfinger','panda_rightfinger')


def moveit_xml():
    import xacro
    return xacro.process_file(str(XACRO)).toxml()


def padding(root):
    return [root.find(f'./link[@name="{finger}"]/collision[@name="{finger}_diagnostic_flat_pad"]') for finger in NAMES]


@pytest.mark.parametrize('producer',[moveit_xml,lambda:build_gazebo_robot_description(str(XACRO))])
def test_opt_in_pads_only_add_symmetric_inset_collision_geometry(producer):
    base=producer()
    assert pads.configure(base,'stock')==base
    changed=ET.fromstring(pads.configure(base,pads.FLAT))
    left,right=padding(changed)
    for index,node in enumerate((left,right)):
        assert tuple(map(float,node.find('geometry/box').get('size').split()))==(.015,.0006,.012)
        x,y,z=map(float,node.find('origin').get('xyz').split())
        assert (x,z)==(0.,.044)
        assert y==(-.00005 if index==0 else .00005)
        assert abs(y)+.0003==pytest.approx(.00035)
        changed.find(f'./link[@name="{NAMES[index]}"]').remove(node)
    assert ET.tostring(changed)==ET.tostring(ET.fromstring(base))


def test_moveit_and_simulation_share_pads_without_changing_their_mimic_policy():
    moveit=ET.fromstring(pads.configure(moveit_xml(),pads.FLAT))
    gazebo=ET.fromstring(pads.configure(build_gazebo_robot_description(str(XACRO)),pads.FLAT))
    assert [ET.tostring(v) for v in padding(moveit)]==[ET.tostring(v) for v in padding(gazebo)]
    assert moveit.find('./joint[@name="panda_finger_joint2"]/mimic') is not None
    assert gazebo.find('./joint[@name="panda_finger_joint2"]/mimic') is None


def test_sdformat_converts_both_pads(tmp_path):
    if shutil.which('gz') is None:
        pytest.skip('Gazebo command unavailable')
    path=tmp_path/'panda.urdf'
    path.write_text(pads.configure(build_gazebo_robot_description(str(XACRO)),pads.FLAT))
    result=subprocess.run(['gz','sdf','-p',str(path)],capture_output=True,text=True,check=True,timeout=20)
    sdf=ET.fromstring(result.stdout)
    for name, scoped in zip(NAMES,pads.collision_names(pads.FLAT),strict=True):
        link=sdf.find(f'.//link[@name="{name}"]')
        box,=[c for c in link.findall('collision') if 'diagnostic_flat_pad' in c.get('name','')]
        assert box.get('name')==scoped.rsplit('::',1)[1]
        assert tuple(map(float,box.findtext('geometry/box/size').split()))==(.015,.0006,.012)
        original,=[c for c in link.findall('collision') if c.find('geometry/mesh') is not None]
        assert ET.tostring(box.find('surface'))==ET.tostring(original.find('surface'))


def test_modified_or_unknown_model_is_not_silently_accepted():
    with pytest.raises(ValueError,match='profile'):
        pads.configure('<robot/>','unknown')
    with pytest.raises(ValueError,match='finger links'):
        pads.configure('<robot/>',pads.FLAT)


def test_pad_spawn_requires_one_exact_fingerprint():
    valid='a'*64
    log=['[INFO] [launch.user]: '+pads.PAD_SPAWN_MARKER+valid]
    pads.verify_pad_spawn(log,valid)
    for lines in ([],log+log,[log[0]+'unexpected']):
        with pytest.raises(ValueError,match='spawn model fingerprint'):
            pads.verify_pad_spawn(lines,valid)


def test_only_gazebo_description_produces_a_spawn_receipt():
    from launch import LaunchContext
    from launch.actions import LogInfo

    ctx=LaunchContext()
    ctx.launch_configurations['finger_contact_profile']=pads.FLAT
    model=moveit_xml()
    planning=pads.launch_description(ctx,base_xml=model,config_name='finger_contact_moveit_xml')
    spawn=pads.launch_description(ctx,base_xml=model,config_name='finger_contact_gazebo_xml',gazebo_spawn_receipt=True)
    assert not any(isinstance(action,LogInfo) for action in planning)
    assert sum(isinstance(action,LogInfo) for action in spawn)==1


def test_pivot_branch_accepts_only_the_exact_declared_pad_model():
    from panda_manipulation.admission_model import installed_descriptions
    from panda_manipulation.stock_pinch_support import verify_mount

    stock,_=installed_descriptions(pads.STOCK)
    flat,_=installed_descriptions(pads.FLAT)
    verify_mount(stock)
    verify_mount(flat,contact_profile=pads.FLAT)
    with pytest.raises(ValueError,match='stock finger'):
        verify_mount(flat)
    root=ET.fromstring(flat)
    left,_=padding(root)
    left.find('geometry/box').set('size','0.016 0.0006 0.012')
    with pytest.raises(ValueError,match='differs'):
        verify_mount(ET.tostring(root,encoding='unicode'),contact_profile=pads.FLAT)


@pytest.mark.parametrize('altered', [None,{'guarded':False},{'scene':'obstacle.center_tall_barrier.01'},
    {'lift_time':'reference'},{'release':'linear'},{'hand':'shared_hand_execution_v1'}])
def test_fixed_pad_scope_is_not_available_for_release_other_scenes_or_changed_timing(altered):
    arguments=dict(scene=pads.FIXED_PAD_SCENE,guarded=True,lift_time='off',
                   hand='shared_hand_effort_execution_v2',release='quintic_release_v1')
    assert pads.fixed_pad_scope(False,pads.FLAT,**arguments)==pads.STOCK
    if altered is None:
        assert pads.fixed_pad_scope(True,pads.FLAT,**arguments)==pads.FLAT
    else:
        with pytest.raises(ValueError,match='guarded nominal'):
            pads.fixed_pad_scope(True,pads.FLAT,**dict(arguments,**altered))


def test_peer_requires_exact_model_and_observed_bilateral_pads(tmp_path):
    from hashlib import sha256
    base=moveit_xml();xml=pads.configure(base,pads.FLAT)
    assert pads.matched_peer_xml(base,sha256(xml.encode()).hexdigest())==xml
    with pytest.raises(ValueError):pads.matched_peer_xml(base,sha256(base.encode()).hexdigest())
    path=tmp_path/'samples.csv'
    names='|'.join(['target_cube::target_link::collision']+[f'panda::{n}::{n}_diagnostic_flat_pad_collision_1' for n in NAMES])
    path.write_text('bilateral_contact,rotation_elevated,contact_names\nTrue,False,'+names+'\nTrue,True,'+names.replace('rightfinger_diagnostic_flat_pad','rightfinger')+'\n')
    assert pads.pad_receipts(path)==0
    with path.open('a') as stream:stream.write('True,True,'+names+'\n')
    assert pads.pad_receipts(path)==1


@pytest.mark.parametrize('controlled,frozen,hold,calibrated,valid', [
    (True,False,False,True,True), (True,False,True,False,True),
    (False,False,False,True,False), (True,True,False,True,False),
    (True,False,False,False,False)])
def test_pad_experiment_requires_current_controlled_input_without_frozen_path(controlled,frozen,hold,calibrated,valid):
    options=dict(controlled=controlled,frozen_path=frozen,stamped_hold=hold,calibrated_refresh=calibrated)
    pads.require_experiment(pads.STOCK,**options)
    if valid:
        pads.require_experiment(pads.FLAT,**options)
    else:
        with pytest.raises(ValueError,match='controlled stamped hold or calibrated lift'):
            pads.require_experiment(pads.FLAT,**options)
