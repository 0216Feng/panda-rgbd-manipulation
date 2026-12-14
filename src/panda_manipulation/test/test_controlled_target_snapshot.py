"""Controlled target provenance tests; synthetic examples are not RGB-D captures."""
from copy import deepcopy
import ast
import json
from pathlib import Path
import re

import pytest
from geometry_msgs.msg import PoseStamped

from panda_manipulation.controlled_target_snapshot import (
    POLICY,canonical_id,validate_snapshot,target_pose,native_parameters,live_guard_record,validate_live_guard,
    python_readback_errors,native_readback_errors,
)
from panda_manipulation.shared_grasp_candidates import shared_payload,validate_shared_payload
from panda_manipulation.shared_nominal_geometry import POLICY as GEOMETRY
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion

ROOT=Path(__file__).resolve().parents[3]


def snapshot():
    samples=[]
    for i in range(10):
        stamp=10000000000+i*50000000
        pose=dict(frame_id='panda_link0',position=dict(x=.52,y=0.,z=.04),orientation=dict(x=1.,y=0.,z=0.,w=0.))
        lineage=dict(policy='rgbd_pose_input_lineage_v1',base_frame='panda_link0',rgb_stamp_ns=stamp-1000000,
          points_stamp_ns=stamp-500000,pose_publication_stamp_ns=stamp,pose_stamp_is_acquisition_stamp=False,
          maximum_rgb_age_ns=750000000,rgb_data_sha256='a'*64,points_data_sha256='b'*64,
          rgb_x_bias_m=-.00465,rgb_y_bias_m=-.00050,object_height_m=.08)
        samples.append(dict(pose=pose,publication_header=dict(frame_id='panda_link0',stamp_ns=stamp),
          received_monotonic_s=100.+i*.05,header_age_s=.01,
          detection=dict(state='DETECTED',source='rgbd_markerless',position=deepcopy(pose['position']),input_lineage=lineage)))
    body=dict(policy=POLICY,schema_version=1,source='captured_rgbd_markerless',source_commit='c'*40,world_sha256='d'*64,
              samples=samples,selected_pose=deepcopy(samples[-1]['pose']),fresh_detection_claimed=False,
              orientation_source='known_upright_box_prior',manipulation_action_commanded=False,
              publisher=[dict(node_name='rgbd_target_pose_estimator',topic_type='geometry_msgs/msg/PoseStamped',endpoint_gid='ab'*16)])
    return dict(snapshot_id=canonical_id(body),body=body)


def live():
    value=PoseStamped()
    value.header.frame_id='panda_link0'
    value.header.stamp.sec=20
    value.pose.position.x=.52
    value.pose.position.z=.04
    value.pose.orientation.w=1.
    return value


def test_snapshot_retains_original_publication_and_separate_acquisition_stamps():
    data=snapshot(); before=deepcopy(data)
    assert validate_snapshot(data)==before and data==before
    assert native_parameters(data)['controlled_target_xyz']==[.52,0.,.04]
    guard=live_guard_record(live(),20.01,.01,data)
    validate_live_guard(guard,data)
    assert guard['live_stamp_ns']==20000000000
    assert data['body']['samples'][-1]['publication_header']['stamp_ns']==10450000000
    assert guard['publication_rewritten'] is False and guard['input_is_fresh_detection'] is False


@pytest.mark.parametrize('damage',['id','missing_digest','fresh','publication','source','calibration','unstable',
    'header_age','order','selected','publisher','moved','rgb_age','schema'])
def test_bad_provenance_cannot_become_control_input(damage):
    value=snapshot(); body=value['body']; sample=body['samples'][-1]
    if damage=='id': value['snapshot_id']='0'*64
    elif damage=='missing_digest': sample['detection']['input_lineage']['rgb_data_sha256']=''
    elif damage=='fresh': body['fresh_detection_claimed']=True
    elif damage=='publication': sample['detection']['input_lineage']['pose_stamp_is_acquisition_stamp']=True
    elif damage=='source': sample['detection']['source']='world_truth'
    elif damage=='calibration': sample['detection']['input_lineage']['rgb_x_bias_m']=0.
    elif damage=='unstable': body['samples'][0]['pose']['position']['x']+=.01
    elif damage=='header_age': sample['header_age_s']=.6
    elif damage=='order': sample['received_monotonic_s']=99.
    elif damage=='selected': body['selected_pose']['position']['x']+=.01
    elif damage=='publisher': body['publisher'][0]['node_name']='synthetic_pose'
    elif damage=='moved': body['manipulation_action_commanded']=True
    elif damage=='rgb_age': sample['detection']['input_lineage']['rgb_stamp_ns']+=1000000000
    elif damage=='schema': body['schema_version']=True
    if damage!='id': value['snapshot_id']=canonical_id(body)
    with pytest.raises((ValueError,KeyError,TypeError)): validate_snapshot(value)


@pytest.mark.parametrize('damage',[None,'stale','future','drift','frame','rewritten'])
def test_live_guard_keeps_existing_time_and_drift_limits(damage):
    message=live()
    now=20.01
    if damage=='stale': now=20.6
    elif damage=='future': now=19.99
    elif damage=='drift': message.pose.position.x+=.006
    elif damage=='frame': message.header.frame_id='world'
    if damage in (None,'rewritten'):
        guard=live_guard_record(message,now,.01,snapshot())
        if damage=='rewritten':
            guard['publication_rewritten']=True
            with pytest.raises(ValueError): validate_live_guard(guard,snapshot())
        else: validate_live_guard(guard,snapshot())
    else:
        with pytest.raises(ValueError): live_guard_record(message,now,.01,snapshot())


def test_control_metadata_does_not_change_existing_candidate_validation():
    data=snapshot()
    place=PoseSpec('panda_link0',Vector3(.45,-.08,.041),Quaternion(0.,0.,0.,1.))
    payload=shared_payload(target_pose(data),place,GEOMETRY)
    expected=deepcopy(payload['candidates'])
    payload.update(controlled_target_snapshot=data,controlled_live_guard=live_guard_record(live(),20.01,.01,data))
    assert validate_shared_payload(payload)==expected
    payload['controlled_live_guard']['snapshot_id']='f'*64
    with pytest.raises(ValueError): validate_shared_payload(payload)


def test_runtime_adoption_is_never_called_fresh_detection():
    data=snapshot(); guard=live_guard_record(live(),20.01,.01,data)
    center=dict(frame_id='panda_link0',position=data['body']['selected_pose']['position'],orientation=dict(x=0.,y=0.,z=0.,w=1.))
    py=dict(controlled_target_snapshot=data,controlled_live_guard=guard,controlled_input_is_fresh_detection=False,controlled_execution_guarded=True,
            shared_grasp_contract=dict(target_center=center))
    assert not python_readback_errors(py,data)
    py['controlled_input_is_fresh_detection']=True
    assert python_readback_errors(py,data)
    native=dict(controlled_target_snapshot=data,controlled_live_guard_verified=True,detected_center_verified=False,
      target_effective_source='controlled_rgbd_control_snapshot',target_position_input=[.52,0.,.04],
      controlled_live_guard=dict(frame_id='panda_link0',stamp_ns=20000000000,position=dict(x=.52,y=0.,z=.04),
        header_age_s=.01,receipt_age_s=.01,drift_m=0.,publication_rewritten=False,input_is_fresh_detection=False))
    assert not native_readback_errors(native,data)
    native['detected_center_verified']=True
    assert native_readback_errors(native,data)


def test_cpp_consumer_requires_exact_snapshot_position_and_no_false_freshness():
    source=(ROOT/'src/panda_manipulation_cpp/include/panda_manipulation_cpp/controlled_target_snapshot.hpp').read_text()
    assert 'position[keys[i]].GetDouble()==xyz[i]' in source
    assert '!body["fresh_detection_claimed"].GetBool()' in source
    assert 'samples' in source
    pipeline=(ROOT/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    method = next(node for node in ast.walk(ast.parse(pipeline))
                  if isinstance(node, ast.FunctionDef) and node.name == 'handle_successful_trajectory')
    calls = [node for node in ast.walk(method) if isinstance(node, ast.Call)]
    guard, = [node for node in calls if isinstance(node.func, ast.Name) and node.func.id == 'live_guard_record']
    dispatch = {node.func.attr: node for node in calls if isinstance(node.func, ast.Attribute)
                and node.func.attr in ('execute_arm_with_deadline', 'send_goal_async')}
    assert set(dispatch) == {'execute_arm_with_deadline', 'send_goal_async'}
    assert all(guard.lineno < node.lineno for node in dispatch.values())


@pytest.mark.parametrize('snapshot_file,expected', [('', False), ('/tmp/frozen_snapshot.json', True)])
def test_generator_uses_simulation_clock_only_for_controlled_snapshot(snapshot_file, expected):
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration, PythonExpression
    from launch_ros.parameter_descriptions import ParameterValue

    tree = ast.parse((ROOT/'src/panda_manipulation/launch/gazebo_pick.launch.py').read_text())
    generators = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
                  and isinstance(node.func, ast.Name) and node.func.id == 'Node'
                  and any(kw.arg == 'executable' and isinstance(kw.value, ast.Constant)
                          and kw.value.value == 'grasp_pose_generator' for kw in node.keywords)]
    assert len(generators) == 1
    parameters = next(kw.value for kw in generators[0].keywords if kw.arg == 'parameters')
    clock = next(value for key, value in zip(parameters.elts[0].keys, parameters.elts[0].values)
                 if isinstance(key, ast.Constant) and key.value == 'use_sim_time')
    expression = ast.Expression(body=clock)
    context = LaunchContext()
    context.launch_configurations['controlled_target_snapshot_file'] = snapshot_file
    value = eval(compile(expression, '<generator-clock>', 'eval'), {
        'ParameterValue': ParameterValue, 'PythonExpression': PythonExpression,
        'LaunchConfiguration': LaunchConfiguration,
    }).evaluate(context)
    assert value is expected
