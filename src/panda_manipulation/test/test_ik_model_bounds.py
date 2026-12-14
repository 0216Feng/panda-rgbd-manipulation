from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from panda_manipulation import ik_consistency as limits
from panda_manipulation.wrist_seed import load_model
from panda_manipulation.pick_plan_pipeline import PANDA_JOINT_LIMITS

MODEL_PATH=Path(__file__).resolve().parents[1]/'urdf/panda_balanced.urdf.xacro'


def robot():
    root=ET.Element('robot',name='test')
    for name in limits.ARM:
        joint=ET.SubElement(root,'joint',name=name,type='revolute')
        ET.SubElement(joint,'limit',lower='-3',upper='3')
        ET.SubElement(joint,'safety_controller',soft_lower_limit='-2',soft_upper_limit='2')
    return root


def test_joint_domains_use_intersection_of_hard_and_optional_soft_limits():
    root=robot();j=root.find("joint[@name='panda_joint4']")
    j.find('limit').set('upper','.05');j.find('safety_controller').set('soft_upper_limit','.1')
    root.find("joint[@name='panda_joint1']").remove(root.find("joint[@name='panda_joint1']/safety_controller"))
    value=limits.source_position_domains(ET.tostring(root))
    assert value['joint_names']==limits.ARM
    assert value['upper_bounds'][3]==.05 and value['lower_bounds'][0]==-3.
    assert value['upper_bounds'][0]==3.


@pytest.mark.parametrize('damage',['duplicate','missing','type','no_limit','nan_hard','inf_soft','empty_intersection','inverted_soft'])
def test_invalid_or_ambiguous_domains_cannot_be_used(damage):
    root=robot();joint=root.find("joint[@name='panda_joint4']")
    if damage=='duplicate':root.append(deepcopy(joint))
    elif damage=='missing':root.remove(joint)
    elif damage=='type':joint.set('type','continuous')
    elif damage=='no_limit':joint.remove(joint.find('limit'))
    elif damage=='nan_hard':joint.find('limit').set('lower','nan')
    elif damage=='inf_soft':joint.find('safety_controller').set('soft_upper_limit','inf')
    elif damage=='empty_intersection':joint.find('limit').set('upper','-2.5')
    else:joint.find('safety_controller').set('soft_lower_limit','2.1')
    with pytest.raises(ValueError):limits.source_position_domains(ET.tostring(root))


@pytest.mark.parametrize('damage',['root','duplicate_limit','duplicate_safety','missing_hard_attribute','missing_soft_attribute'])
def test_source_domain_parser_does_not_guess_ambiguous_xml(damage):
    root=robot();joint=root.find("joint[@name='panda_joint4']")
    if damage=='root':root.tag='not_robot'
    elif damage=='duplicate_limit':joint.append(deepcopy(joint.find('limit')))
    elif damage=='duplicate_safety':joint.append(deepcopy(joint.find('safety_controller')))
    elif damage=='missing_hard_attribute':del joint.find('limit').attrib['upper']
    else:del joint.find('safety_controller').attrib['soft_upper_limit']
    with pytest.raises(ValueError):limits.source_position_domains(ET.tostring(root))


def test_source_descriptor_reproduces_exact_registered_xml_without_changing_quality_limits():
    before=deepcopy(PANDA_JOINT_LIMITS);raw=MODEL_PATH.read_bytes();model=load_model(MODEL_PATH)
    assert model['variable_domains']==limits.source_position_domains(raw)
    assert limits.source_model_errors(model,raw)==[]
    assert model['variable_domains']['upper_bounds'][3]==.0175
    assert PANDA_JOINT_LIMITS==before and PANDA_JOINT_LIMITS['panda_joint4'][1]==-.0698


@pytest.mark.parametrize('damage',['hash','key','order','bound','quality_table','bool','policy','missing'])
def test_independent_source_binding_rejects_server_or_descriptor_forgery(damage):
    raw=MODEL_PATH.read_bytes();model=load_model(MODEL_PATH)
    if damage=='hash':model['source_sha256']='0'*64
    elif damage=='key':model['source_key']='other.urdf'
    elif damage=='order':model['variable_domains']['joint_names'].reverse()
    elif damage=='bound':model['variable_domains']['upper_bounds'][3]=.03
    elif damage=='quality_table':model['variable_domains']['upper_bounds'][3]=-.0698
    elif damage=='bool':model['variable_domains']['lower_bounds'][0]=False
    elif damage=='policy':model['variable_domains']['policy']='server_assertion'
    else:del model['variable_domains']
    assert limits.source_model_errors(model,raw)
