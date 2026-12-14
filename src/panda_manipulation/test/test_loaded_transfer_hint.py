from copy import deepcopy
from hashlib import sha256
import json
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from panda_manipulation import loaded_transfer_hint as hint
from panda_manipulation.shared_arm_timing import trajectory_digest


def fixture():
    base=[0.,-.7,0.,-2.3,0.,1.6,.78]
    points=[[v+step*.01 if i==0 else v for i,v in enumerate(base)] for step in range(4)]
    return dict(policy=hint.POLICY,measured_seed=2,candidate_id='flat_grasp',joint_names=hint.ARM,
        joint_positions=points,original_hint_capture_sha256='a'*64,live_revalidation_required=True,
        controller_requested=False,**{key:'b'*64 for key in hint.IDENTITY})


def fresh_case():
    value=fixture();start=value['joint_positions'][0].copy();end=value['joint_positions'][-1].copy()
    start[1]+=.001;end[1]-=.001
    query=dict(mode=2,source_phase='ATTACHED_TRANSFER',phase='ATTACHED_TRANSFER',
        start_state=dict(joint_state=dict(name=hint.ARM+['panda_finger_joint1','panda_finger_joint2'],position=start+[.025,.025])),
        motion_plan_request=dict(goal_constraints=[dict(joint_constraints=[dict(joint_name=name,position=pos,
            tolerance_above=.002,tolerance_below=.002) for name,pos in zip(hint.ARM,end)])]))
    fresh=RobotTrajectory();fresh.joint_trajectory.joint_names=hint.ARM
    fresh.joint_trajectory.points=[JointTrajectoryPoint(positions=q,velocities=[.01]*7) for q in (start,end)]
    context=NS(transfer_geometric_hint=value,transfer_geometric_hint_sha256='c'*64,
        private_prediction_events=[dict(sequence=1,request=query,errors=[],executed=False)],
        start_scene_admission={key:value[key] for key in hint.IDENTITY},candidate=dict(candidate_id=value['candidate_id']))
    return context,fresh


@pytest.mark.parametrize('damage',[None,'hash','time','nan','edge','model'])
def test_fixture_accepts_only_bounded_hashed_position_data(tmp_path,damage):
    value=fixture()
    if damage=='time':value['duration_s']=30.
    elif damage=='nan':value['joint_positions'][0][0]=float('nan')
    elif damage=='edge':value['joint_positions'][-1][0]=.3
    elif damage=='model':value['robot_description_sha256']='not_hash'
    raw=json.dumps(value).encode();path=tmp_path/'hint.json';path.write_bytes(raw)
    expected=sha256(raw).hexdigest() if damage!='hash' else 'e'*64
    if damage:
        with pytest.raises(ValueError):hint.load(path,expected)
    else:
        assert hint.load(path,expected)==value


def test_adaptation_is_position_only_and_preserves_fresh_endpoints():
    node,fresh=fresh_case();report=dict(stage='transfer',private_prediction_sequence=1)
    result=hint.propose(node,dict(seed_index=2),fresh,report)
    value=report['geometric_hint'];assert value['applied']
    points=result.joint_trajectory.points
    start,end=hint.query_endpoints(node.private_prediction_events[0]['request'])
    assert list(points[0].positions)==start and list(points[-1].positions)==end
    assert all(not point.velocities and not point.accelerations and not point.effort and
               not point.time_from_start.sec and not point.time_from_start.nanosec for point in points)
    assert value['output_trajectory_sha256']==trajectory_digest(result)
    assert value['fresh_plan_sha256']==trajectory_digest(fresh)


@pytest.mark.parametrize('fault',['world','candidate','start_distance','seed'])
def test_hint_does_not_replace_incompatible_fresh_trajectory(fault):
    node,fresh=fresh_case();seed=2;report=dict(stage='transfer',private_prediction_sequence=1)
    if fault=='world':node.start_scene_admission['world_sha256']='d'*64
    elif fault=='candidate':node.candidate['candidate_id']='other'
    elif fault=='start_distance':
        node.private_prediction_events[0]['request']['start_state']['joint_state']['position'][0]+=.02
        fresh.joint_trajectory.points[0].positions[0]+=.02
    else:seed=1
    assert hint.propose(node,dict(seed_index=seed),fresh,report) is fresh
    if fault=='seed':assert 'geometric_hint' not in report
    else:assert report['geometric_hint']['applied'] is False


@pytest.mark.parametrize('fault',[None,'endpoint','input_hash','no_retime','scope'])
def test_hint_readback_binds_the_original_query_and_checked_motion(fault):
    node,fresh=fresh_case();report=dict(stage='transfer',private_prediction_sequence=1)
    path=hint.propose(node,dict(seed_index=2),fresh,report)
    branch=dict(seed_index=2,passed=True,checks=[report],duration_screen=dict(outcome='ACCEPTED',input_sha256=trajectory_digest(path)))
    task=dict(transfer_geometric_hint_sha256='c'*64,start_scene_admission=node.start_scene_admission,
        selected_grasp_candidate_id=node.candidate['candidate_id'],loaded_reverse_execution_audits=[dict(branches=[branch])],
        private_prediction_events=deepcopy(node.private_prediction_events))
    if fault=='endpoint':report['geometric_hint']['start_positions'][0]+=.001
    elif fault=='input_hash':branch['duration_screen']['input_sha256']='e'*64
    elif fault=='no_retime':del branch['duration_screen']
    elif fault=='scope':task['start_scene_admission']['world_sha256']='d'*64
    assert bool(hint.readback_errors(task,node.transfer_geometric_hint,'c'*64)) is (fault is not None)
