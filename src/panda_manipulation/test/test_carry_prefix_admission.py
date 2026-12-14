from copy import deepcopy

import pytest

from panda_manipulation import carry_prefix_admission as gate
from test_private_loaded_reverse import fixture as loaded_fixture


def inputs(monkeypatch):
    node,state,_,_=loaded_fixture(monkeypatch)
    source=deepcopy(node.payload_contact_session.expected)
    identity={key:'a'*64 for key in gate.IDENTITY_KEYS}
    positions=list(state.joint_state.position)
    fixture=dict(**identity,joint_positions=positions[:],source_scope=source,candidate_id='fixed')
    anchor=dict(feedback=dict(joint_names=gate.JOINTS,positions=positions[:],velocities=[0.]*9,
                             header_age_s=.01,receipt_age_s=.02),source_expected=deepcopy(source))
    return fixture,anchor,identity


@pytest.mark.parametrize('damage',[None,'arm','finger','payload','touch_links','stale','moving','world','candidate'])
def test_measured_start_does_not_substitute_frozen_feedback(monkeypatch,damage):
    fixture,anchor,identity=inputs(monkeypatch)
    candidate='fixed'
    if damage=='arm':anchor['feedback']['positions'][0]+=.002
    elif damage=='finger':anchor['feedback']['positions'][-1]+=.0002
    elif damage=='payload':anchor['source_expected']['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x']+=.003
    elif damage=='touch_links':anchor['source_expected']['robot_state']['attached_collision_objects'][0]['touch_links']=['panda_link8']
    elif damage=='stale':anchor['feedback']['receipt_age_s']=.16
    elif damage=='moving':anchor['feedback']['velocities'][0]=.03
    elif damage=='world':identity['world_sha256']='b'*64
    elif damage=='candidate':candidate='other'
    before=deepcopy((fixture,anchor,identity))
    result=gate.match(fixture,anchor,identity,candidate)
    assert result['passed'] is (damage is None) and bool(result['errors']) is (damage is not None)
    assert (fixture,anchor,identity)==before


def test_static_collision_fingerprint_ignores_stamps_not_padding_or_obstacles():
    scene=dict(is_diff=False,robot_state=dict(is_diff=False),robot_model_name='panda',
        world=dict(collision_objects=[dict(id='obstacle',operation='\x00',position=[0.,0.,0.],
                  header=dict(frame_id='world',stamp=dict(sec=0))),dict(id='target_cube')],
                  octomap=dict(header=dict(stamp=dict(sec=0)),data=[])),
        fixed_frame_transforms=[],link_padding=[dict(link_name='panda_hand',padding=0.)],link_scale=[])
    expected=gate.scene_geometry(scene)
    scene['world']['collision_objects'][0]['header']['stamp']['sec']=1
    scene['world']['collision_objects'].reverse()
    assert gate.scene_geometry(scene)==expected
    scene['link_padding'][0]['padding']=.001
    assert gate.scene_geometry(scene)!=expected
    scene['link_padding'][0]['padding']=0.
    scene['world']['collision_objects'][-1]['position'][0]=.002
    assert gate.scene_geometry(scene)!=expected
    scene['is_diff']=True
    with pytest.raises(ValueError):gate.scene_geometry(scene)


def test_readback_rejects_dispatch_and_forged_metrics(monkeypatch):
    fixture,anchor,identity=inputs(monkeypatch)
    fixture['source_commit']='c'*40
    anchor['feedback']['positions'][0]+=.002
    check=gate.match(fixture,anchor,identity,'fixed')
    sha='d'*64
    record=dict(policy=gate.POLICY,fixture_sha256=sha,source_commit=fixture['source_commit'],
        controller_requested=False,admitted=False,reason='measured arm differs',
        checks=[dict(anchor=anchor,identity=identity,candidate_id='fixed',metrics=check)])
    task=dict(carry_prefix_fixture_sha256=sha,final_state='FAILED',
              loaded_reverse_execution_audits=[dict(carry_prefix_admission=record)])
    assert not gate.readback_errors(task,fixture,sha)
    changed=deepcopy(task)
    changed['loaded_reverse_execution_audits'][0]['carry_prefix_admission']['checks'][0]['metrics']['passed']=True
    assert gate.readback_errors(changed,fixture,sha)
    task['arm_timing_events']=[dict(step='ompl_to_pre_place',controller_commanded=True)]
    assert gate.readback_errors(task,fixture,sha)
