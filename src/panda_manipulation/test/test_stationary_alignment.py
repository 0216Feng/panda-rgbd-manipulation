from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from geometry_msgs.msg import Pose,PoseStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetCartesianPath
from panda_manipulation_cpp.srv import VerifyStationaryAlignment
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from panda_manipulation import stationary_alignment as alignment
from panda_manipulation.shared_hand_execution import ARM_JOINTS,JOINTS
from test_payload_prediction import fixture


def ready(monkeypatch):
    node,_,prediction=fixture()
    target=Pose();target.position.x=.35
    target.orientation.w=1.
    stamped=PoseStamped(pose=target);stamped.header.frame_id='panda_link0'
    node.candidate=dict(candidate_id='fixture',pre_grasp_pose=alignment._pose(stamped))
    pristine=deepcopy(target);node.to_pose=lambda _:deepcopy(pristine)
    node.execute_trajectories=True;node.visualize_only_execution=False
    node.arm_timing_policy='shared_arm_timing_v1';node.loaded_reverse_branch_policy='private_loaded_reverse_seed_v1'
    node.controlled_execution_guarded=True
    node.arm_timing_events=[dict(sequence=1,step='ompl_to_pre_grasp',executed=True,controller_commanded=True,errors=[])]
    node.stationary_alignment_events=[];node.steps=[];node.stationary_alignment_client=object()
    node.command_clearance_policy='phase_world_clearance_v1'
    node.computation_budget=NS(check=lambda:20.)
    state=JointState(name=ARM_JOINTS+JOINTS,position=[.1]*7+[.035]*2,velocity=[0.]*9)
    state.header.stamp.sec=5
    node.latest_joint_state=state;node.latest_joint_state_received_monotonic_s=9.99
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=5_010_000_000))
    monkeypatch.setattr(alignment.time,'monotonic',lambda:10.)
    node.measured_robot_state=lambda:RobotState(joint_state=deepcopy(state),is_diff=True)
    node.record_step=lambda step,success,reason:node.steps.append(dict(step=step,success=success,reason=reason))
    stopped=[];calls=[];node.finish_failed=stopped.append
    node.call_place_precheck_service=lambda client,request,success,failure,**kw:calls.append((request,success,failure))
    request=GetCartesianPath.Request(group_name='panda_arm',link_name='panda_hand',waypoints=[target],avoid_collisions=True)
    request.header.frame_id='panda_link0'
    response=GetCartesianPath.Response(fraction=1.);response.error_code.val=1
    response.solution.joint_trajectory.joint_names=ARM_JOINTS
    response.solution.joint_trajectory.points=[JointTrajectoryPoint(positions=[.1]*7)]
    verified=VerifyStationaryAlignment.Response(valid=True,reason=alignment.PROOF,measured_pose=deepcopy(stamped),
        source_scope=prediction.source_scope,source_acquisition_wall_s=.01,wall_time_s=.03,
        command_clearance_policy=node.command_clearance_policy,minimum_world_clearance_m=.01,
        clearance_robot_body='panda_hand',clearance_world_object='obstacle_block')
    return node,request,response,verified,calls,stopped


@pytest.mark.parametrize('fault',['none','stale','moving','wrong_singleton','no_request','pending_arm','unguarded',
    'different_target','drift','wrong_fk','bad_scene','phase_changed','clearance','failed_rpc'])
@pytest.mark.parametrize('route',['reverse','calibrated','outside'])
def test_no_motion_requires_measured_target_and_owned_scene(monkeypatch,fault,route):
    node,request,response,verified,calls,stopped=ready(monkeypatch);completed=[]
    if route!='reverse':
        node.loaded_reverse_branch_policy='none'
        node.enable_calibrated_suffix=route=='calibrated'
    if route=='outside':
        for k in alignment.OUTSIDE_GUARDS:setattr(node,k,True)
    if fault=='stale':node.latest_joint_state_received_monotonic_s=9.
    elif fault=='moving':node.latest_joint_state.velocity[0]=.03
    elif fault=='wrong_singleton':response.solution.joint_trajectory.points[0].positions[0]=.2
    elif fault=='no_request':request=None
    elif fault=='pending_arm':node.arm_action_operation=NS(finished=False)
    elif fault=='unguarded':node.controlled_execution_guarded=False
    elif fault=='different_target':request.waypoints[0].position.y=.01
    assert alignment.try_alignment(node,alignment.STEP,'pre_grasp_pose',request,response,lambda:completed.append(True))
    if calls:
        query,done,failed=calls[0]
        assert list(query.measured_state.joint_state.position)==list(node.latest_joint_state.position)
        if fault=='drift':node.latest_joint_state.position[0]+=.001
        elif fault=='wrong_fk':verified.measured_pose.pose.position.x+=.002
        elif fault=='bad_scene':verified.source_scope.world.collision_objects.clear()
        elif fault=='phase_changed':node.payload_contact_session.phase='ATTACHED_LIFT'
        elif fault=='clearance':verified.minimum_world_clearance_m=-.01
        if fault=='failed_rpc':failed('timeout')
        else:done(verified)
    assert bool(completed) is (fault=='none')
    assert bool(stopped) is (fault!='none')
    assert node.stationary_alignment_events[0]['controller_commanded'] is False
    if fault=='none':
        task=dict(stationary_alignment_events=node.stationary_alignment_events,arm_timing_events=node.arm_timing_events,
                  steps=node.steps,payload_contact_events=node.payload_contact_session.events,
                  command_clearance_policy=node.command_clearance_policy)
        if route=='outside':
            task.update({k:True for k in alignment.OUTSIDE_GUARDS},arm_action_deadline_events=[])
            assert task['stationary_alignment_events'][0]['route']=='guarded_online_outside'
            promoted=deepcopy(task)
            promoted['arm_action_deadline_events'].append(dict(stage=alignment.STEP,transport_attempted=True))
            assert alignment.readback_errors(promoted)
        assert not alignment.readback_errors(task)
        task['stationary_alignment_events'][0]['after']['feedback']['positions'][0]+=.001
        assert alignment.readback_errors(task)


def test_other_singleton_steps_are_not_admitted(monkeypatch):
    node,request,response,_,calls,_=ready(monkeypatch)
    assert not alignment.try_alignment(node,'cartesian_approach','grasp_pose',request,response,
                                       lambda:pytest.fail('foreign step continued'))
    assert not calls and not node.stationary_alignment_events


@pytest.mark.parametrize('key',[*alignment.OUTSIDE_GUARDS,'command_clearance_policy'])
def test_unguarded_outside_cannot_use_a_stationary_alignment(monkeypatch,key):
    node,request,response,_,calls,_=ready(monkeypatch)
    node.loaded_reverse_branch_policy='none'
    for k in alignment.OUTSIDE_GUARDS:setattr(node,k,True)
    setattr(node,key,False if key!='command_clearance_policy' else 'none')
    assert not alignment.try_alignment(node,alignment.STEP,'pre_grasp_pose',request,response,
                                       lambda:pytest.fail('unguarded continuation'))
    assert not calls and not node.stationary_alignment_events
