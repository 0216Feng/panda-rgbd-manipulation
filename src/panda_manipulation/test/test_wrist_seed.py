from copy import deepcopy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from panda_manipulation import endpoint_survey as survey,wrist_seed as wrist
from test_endpoint_survey import fixture as original_fixture,result as original_result

PACKAGE=Path(__file__).resolve().parents[1]
MODEL_PATH=PACKAGE/'urdf/panda_balanced.urdf.xacro'
REFERENCE=json.loads((Path(__file__).parent/'data/wrist_kdl_reference.json').read_text())


def fixture(valid_seeds=None,frame='world'):
    n,clock,scene=original_fixture(valid_seeds)
    n.endpoint_survey_policy=survey.WRIST_POLICY;n.endpoint_survey_spec=survey.contract(survey.WRIST_POLICY)
    wrist.initialize(n)
    body=CollisionObject(id=wrist.AUX['id']);body.header.frame_id=frame;body.pose.orientation.w=1.
    body.primitives=[SolidPrimitive(type=1,dimensions=wrist.AUX['size'])]
    pose=Pose();pose.orientation.w=1.;pose.position.x=.37;pose.position.y=-.24
    pose.position.z=.87 if frame=='world' else .15
    body.primitive_poses=[pose];scene.world.collision_objects.append(body)
    return n,clock,scene


def result(n):
    data=original_result(n)
    for key in ('wrist_seed_policy','wrist_seed_spec','wrist_seed_model','wrist_seed_geometry','wrist_seed_events'):
        data[key]=deepcopy(getattr(n,key))
    return data


@pytest.mark.parametrize('row',REFERENCE['rows'],ids=lambda r:str(r['query_sequence']))
def test_wrist_offset_identity_matches_independent_kdl_numeric_reference(row):
    model=wrist.load_model(MODEL_PATH)
    assert model['source_sha256']==REFERENCE['model_source_sha256']
    actual=wrist.wrist_origin(row['hand'],row['joints'][6],model)
    assert math.dist(actual,row['link5_position'])<1e-12
    assert REFERENCE['physical_pose_measurement'] is False


def test_loaded_model_does_not_share_mutable_lists_with_registered_spec():
    before=deepcopy(wrist.MODEL);model=wrist.load_model(MODEL_PATH)
    model['signature']['base_translation_world'][2]=1.
    assert wrist.MODEL==before and wrist.SPEC['expected_model']==before


@pytest.mark.parametrize('frame',['world','panda_link0'])
def test_all_three_original_seeds_are_retained_and_only_joint7_changes_in_home_seeds(frame):
    n,_,_=fixture(frame=frame);survey.Survey(n).start();data=result(n)
    assert n.endpoint_survey_completed and len(n.private_prediction_events)==12
    assert survey.readback_errors(data)==[] and wrist.readback_errors(data)==[]
    assert not n.arm_timing_events and not n.gripper_command_history and not n.endpoint_survey_action_block_events
    for item in n.wrist_seed_events:
        before=dict(zip(item['original_joint_names'],item['original_joint_positions']))
        after=dict(zip(item['conditioned_joint_names'],item['conditioned_joint_positions']))
        assert all(after[name]==value for name,value in before.items() if name!='panda_joint7')
        if item['seed_index']==0:assert before==after and item['applied'] is False
        else:
            assert item['guidance']['joint7_normalized_margin']>=.01
            assert after['panda_joint7']==item['guidance']['proposed_joint7']
            assert item['guidance']['is_ik_solution'] is False and item['guidance']['is_mesh_clearance'] is False


def test_conditioned_endpoints_can_stop_each_face_without_false_physical_success():
    n,_,_=fixture({0:1,1:1,2:1,3:1});survey.Survey(n).start();data=result(n)
    assert len(n.private_prediction_events)==8 and len(n.wrist_seed_events)==8
    assert survey.readback_errors(data)==[] and data['final_state']=='FAILED'
    assert data['failure_reason']==survey.STOP


@pytest.mark.parametrize('damage',['missing','frame','position','size','rotation','mesh','bool_shape'])
def test_actual_auxiliary_readback_is_required_before_any_ik(damage):
    n,_,scene=fixture();body=scene.world.collision_objects[-1]
    if damage=='missing':scene.world.collision_objects.pop()
    elif damage=='frame':body.header.frame_id='camera'
    elif damage=='position':body.primitive_poses[0].position.x+=.01
    elif damage=='size':body.primitives[0].dimensions[0]=.13
    elif damage=='rotation':body.primitive_poses[0].orientation.z=.1;body.primitive_poses[0].orientation.w=math.sqrt(.99)
    elif damage=='mesh':body.meshes=[];body.primitives=[]
    else:
        # ROS fields enforce integer shape type; cover boolean corruption in the saved readback below.
        survey.Survey(n).start();data=result(n)
        data['wrist_seed_geometry']['raw_object']['primitives'][0]['type']=True
        assert wrist.readback_errors(data);return
    survey.Survey(n).start()
    assert n.failures and not n.private_prediction_events and not n.endpoint_survey_completed


@pytest.mark.parametrize('damage',['offset','translation','axis','yaw','limits','parent'])
def test_unregistered_wrist_geometry_is_rejected(tmp_path,damage):
    root=ET.parse(MODEL_PATH).getroot()
    if damage=='offset':root.find("joint[@name='panda_joint7']/origin").set('xyz','.09 0 0')
    elif damage=='translation':root.find("joint[@name='panda_joint6']/origin").set('xyz','0 0 .01')
    elif damage=='axis':root.find("joint[@name='panda_joint7']/axis").set('xyz','1 0 0')
    elif damage=='yaw':root.find("joint[@name='panda_hand_joint']/origin").set('rpy','0 0 0')
    elif damage=='limits':root.find("joint[@name='panda_joint7']/safety_controller").set('soft_upper_limit','3.1')
    else:root.find("joint[@name='panda_joint8']/parent").set('link','other')
    path=tmp_path/'model.urdf';path.write_bytes(ET.tostring(root))
    with pytest.raises(ValueError):wrist.load_model(path)


@pytest.mark.parametrize('damage',['spec','model_hash','model_chain','geometry','owner','coverage','candidate','index',
    'seed0','other_joint','conditioned','goal','guidance','query','applied','ledger','request_goal','changed_payload'])
def test_independent_guidance_replay_rejects_rebinding_or_unrelated_changes(damage):
    n,_,_=fixture();survey.Survey(n).start();data=result(n)
    proof=data['wrist_seed_events'][1];event=data['private_prediction_events'][1]
    if damage=='spec':data['wrist_seed_spec']['maximum_seeds']=4
    elif damage=='model_hash':data['wrist_seed_model']['source_sha256']='invalid'
    elif damage=='model_chain':data['wrist_seed_model']['signature']['wrist_offset_x_m']=.09
    elif damage=='geometry':data['wrist_seed_geometry']['raw_object']['primitive_poses'][0]['position']['x']+=.01
    elif damage=='owner':data['wrist_seed_geometry']['source_scene_event_sequence']=2
    elif damage=='coverage':data['wrist_seed_events'].pop()
    elif damage=='candidate':proof['candidate_id']='other'
    elif damage=='index':proof['seed_index']=0
    elif damage=='seed0':data['wrist_seed_events'][0]['conditioned_joint_positions'][0]+=.01
    elif damage=='other_joint':proof['conditioned_joint_positions'][0]+=.01
    elif damage=='conditioned':proof['conditioned_joint_positions'][6]=.785
    elif damage=='goal':proof['goal']['position']['x']+=.01
    elif damage=='guidance':proof['guidance']['proposed_joint7']+=.01
    elif damage=='query':proof['private_prediction_sequence']=1
    elif damage=='applied':proof['applied']=False
    elif damage=='ledger':proof['remaining_original_budget_s']+=1.
    elif damage=='request_goal':event['request']['waypoints'][0]['position']['x']+=.01
    else:event['request']['payload']['primitive_poses'][0]['position']['z']+=.01
    assert survey.readback_errors(data) or wrist.readback_errors(data)


def test_original_v1_source_and_seed_policy_are_not_replaced():
    from panda_manipulation import endpoint_survey_probe as v1,wrist_endpoint_probe as v2
    import capture_controlled_rgbd_snapshot as capture
    first=v1.plan('a'*40,'1'*32);before=deepcopy(first);second=v2.plan('a'*40,'1'*32)
    assert first==before and second['plan_id']!=first['plan_id']
    assert first['body']['endpoint_survey_policy']==survey.POLICY
    scene=second['body']['sources'][0]['scene_id'];bound=capture.planned_source_binding(second,scene,'a'*40)
    assert bound['endpoint_survey_policy']==survey.WRIST_POLICY and bound['wrist_seed_policy']==wrist.POLICY
    assert bound['qualification_input_allowed'] is False
    assert survey.contract(survey.POLICY)==survey.SPEC and survey.WRIST_SPEC['maximum_queries']==12


@pytest.mark.parametrize('damage',['frame','nan','quaternion','direction','projection','margin'])
def test_invalid_geometry_or_outside_margin_is_refused_without_clipping(damage):
    from panda_manipulation.geometry import quaternion_from_euler
    n,_,scene=fixture();wrist.capture_geometry(n,scene)
    goal=dict(frame_id='panda_link0',position=dict(x=.5,y=-.3,z=.156),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    if damage=='frame':goal['frame_id']='world'
    elif damage=='nan':goal['position']['x']=float('nan')
    elif damage=='quaternion':goal['orientation']['x']=0.
    elif damage=='direction':goal['position'].update(x=.37,y=-.24)
    elif damage=='projection':
        angle=math.atan2(-.06,.13)
        goal['orientation']=quaternion_from_euler(0.,math.pi/2,angle).as_dict()
    else:goal['orientation']=quaternion_from_euler(math.pi,0.,.1).as_dict()
    with pytest.raises(ValueError):wrist.guidance(goal,n.wrist_seed_model,n.wrist_seed_geometry)


@pytest.mark.parametrize('backend',['native','python'])
def test_wrist_observation_cannot_be_admitted_by_normal_task_reader(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(endpoint_survey_policy=survey.WRIST_POLICY)
    assert 'never manipulation qualification' in profiles.readback_errors(config,config,backend,profiles.FULL_RESET)[0]
