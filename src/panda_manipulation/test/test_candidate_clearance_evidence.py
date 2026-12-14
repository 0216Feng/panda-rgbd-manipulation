"""Actual ROS request/scene witnesses; a rejected path never becomes executable."""
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import RobotTrajectory, PlanningScene
from trajectory_msgs.msg import JointTrajectoryPoint
from panda_manipulation_cpp.srv import EvaluateTrajectoryClearance
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation import candidate_clearance_evidence as evidence
from panda_manipulation import open_reverse_branch as reverse
from panda_manipulation.payload_contact_session import ros_scene_fields
from test_preclose_approach import record


def fixture(distance=-.001, margin=.005):
    node, task = record()
    node.private_prediction_events = task['private_prediction_events']
    event = node.private_prediction_events[0]
    poses = event['request']['waypoints']
    candidate = dict(candidate_id='candidate', **{
        key: dict(frame_id=event['request']['header']['frame_id'], **deepcopy(pose))
        for key, pose in zip(('pre_grasp_pose', 'grasp_pose'), poses)})
    node.grasp_candidate_min_obstacle_clearance_m = margin
    node.grasp_candidate_clearance_excluded_world_objects = ['table']
    node.grasp_candidate_prevalidation_min_joint_limit_margin = .01
    row = task['grasp_candidate_prevalidation_results'][0]
    path = RobotTrajectory()
    path.joint_trajectory.joint_names = evidence.ARM
    path.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.]*7) for _ in range(2)]
    row.update(pre_grasp_trajectory=path, joint_limit_margin=.3, feasible=False,
               place_endpoint_valid=True, loaded_path_valid=True)
    request = EvaluateTrajectoryClearance.Request(group_name='panda_arm', excluded_world_objects=['table'])
    request.trajectory.joint_trajectory.joint_names = evidence.ARM+evidence.FINGERS
    request.trajectory.joint_trajectory.points = [
        JointTrajectoryPoint(positions=[0.]*7+[.035,.035]) for _ in range(4)]
    response = EvaluateTrajectoryClearance.Response(success=True, minimum_clearance_m=.02,
        unfiltered_minimum_clearance_m=distance, minimum_point_index=1, unfiltered_minimum_point_index=2,
        robot_link='panda_hand', world_object='barrier',
        unfiltered_robot_link='panda_leftfinger', unfiltered_world_object='barrier', message='ok')
    set_message_fields(response.source_scene, ros_scene_fields(node.payload_contact_session.expected))
    value = evidence.prepare(node, candidate, row, request, clock=lambda:10.)
    measured = evidence.finish(node, candidate, request, value, response, clock=lambda:10.1)
    row.update({k:v for k,v in measured.items() if k!='rejected'})
    row.update(clearance_rpc_evidence=value, clearance_margin_rejected=measured['rejected'])
    return node, candidate, row, request, response


@pytest.mark.parametrize('distance,margin,expected', [(-.001,.005,True),(.02,.005,False),(.02,.03,True)])
def test_only_valid_owned_collision_or_margin_refusal_can_consume_next_seed(distance,margin,expected):
    node, _, row, _, _ = fixture(distance, margin)
    assert evidence.rejected(node,row) is expected
    assert reverse.forward_geometric_rejection(node,row) is expected
    assert row['feasible'] is False
    assert row['clearance_rpc_evidence']['validated'] is True


@pytest.mark.parametrize('fault', ['hash','candidate','margin','exclusions','clock','slow','owner','ack',
    'scene','diff','failure','finger','prefix','endpoint','body','index','negative_index','nan','missing','label','event','pose'])
def test_missing_stale_or_malformed_evidence_cannot_be_a_geometric_continuation(fault):
    node, _, row, _, _ = fixture()
    value = row['clearance_rpc_evidence']
    if fault=='hash':value['request_sha256']='0'*64
    elif fault=='candidate':value['candidate_id']='other'
    elif fault=='margin':node.grasp_candidate_min_obstacle_clearance_m=.001
    elif fault=='exclusions':node.grasp_candidate_clearance_excluded_world_objects=[]
    elif fault=='clock':value['received_monotonic_s']=9.
    elif fault=='slow':value['received_monotonic_s']=20.2
    elif fault=='owner':value['owner']['phase']='ATTACHED_LIFT'
    elif fault=='ack':node.payload_contact_session.events[0]['apply_acknowledged']=False
    elif fault=='scene':value['response']['source_scene']['world']['collision_objects']=[]
    elif fault=='diff':value['response']['source_scene']['is_diff']=True
    elif fault=='failure':value['response']['success']=False
    elif fault=='finger':
        value['request']['trajectory']['joint_trajectory']['points'][0]['positions'][-1]=.04
        value['request_sha256']=evidence.digest(value['request'])
    elif fault=='prefix':value['prefix_positions'][0][0]=.01
    elif fault=='endpoint':value['preclose_check']['trajectory_end_positions'][0]=.01
    elif fault=='body':value['response']['unfiltered_world_object']=''
    elif fault=='index':value['response']['unfiltered_minimum_point_index']=10
    elif fault=='negative_index':value['response']['unfiltered_minimum_point_index']=-1
    elif fault=='nan':value['response']['minimum_clearance_m']=float('nan')
    elif fault=='missing':row.pop('clearance_rpc_evidence')
    elif fault=='label':row['minimum_scene_clearance_m']=.01
    elif fault=='event':node.private_prediction_events[0]['errors']=['service timeout']
    elif fault=='pose':value['candidate']['grasp_pose']['position']['x']+=.01
    assert not evidence.rejected(node,row)
    assert not reverse.forward_geometric_rejection(node,row)


@pytest.mark.parametrize('fault',['owner','request','candidate','busy'])
def test_inflight_changes_cannot_be_marked_validated(fault):
    node, candidate, row, request, response = fixture()
    value=evidence.prepare(node,candidate,row,request,clock=lambda:10.)
    if fault=='owner':node.payload_contact_session.phase='READY_WORLD'
    elif fault=='request':request.excluded_world_objects=[]
    elif fault=='candidate':candidate['candidate_id']='other'
    else:node.payload_contact_session.busy=True
    with pytest.raises(ValueError):evidence.finish(node,candidate,request,value,response,clock=lambda:10.1)
    assert value['validated'] is False


@pytest.mark.parametrize('late',[False,True])
def test_actual_pipeline_callback_records_ros_request_and_only_then_finalizes(late):
    from test_clearance_failure_contract import callback, observer
    node,candidate,row,_,clearance=fixture()
    observer_node,stopped,scored,_=observer()
    vars(node).update(vars(observer_node))
    node.open_reverse_branch_policy=reverse.POLICY
    node.grasp_candidate_min_obstacle_clearance_m=.005
    node.execute_trajectories=True
    node.grasp_candidate_prevalidation_min_fraction=.98
    node.enable_grasp_candidate_clearance_scoring=True
    node.group_name='panda_arm';node.trajectory_clearance_client='clearance'
    pending=[]
    node.call_place_precheck_service=lambda client,request,success,failure:pending.append((request,success,failure))
    node.on_grasp_candidate_clearance_result=lambda *args:callback('on_grasp_candidate_clearance_result')(node,*args)
    node.finalize_grasp_candidate_score=lambda *args:scored.append(args)
    row['feasible']=True
    endpoint=NS(joint_state=NS(name=evidence.ARM+evidence.FINGERS,position=[0.]*7+[.035,.035]))
    node.end_state_from_trajectory=lambda _:endpoint
    contact=deepcopy(row['pre_grasp_trajectory'])
    future=NS(result=lambda:NS(fraction=1.,error_code=NS(val=1),solution=contact))
    actual=callback('on_grasp_prevalidation_cartesian_result')
    actual.__globals__['EvaluateTrajectoryClearance']=EvaluateTrajectoryClearance
    actual(node,future,0.,candidate,row)
    assert not stopped and len(pending)==1 and not scored
    request,success,_=pending[0]
    assert request.include_source_scene
    assert not row['clearance_rpc_evidence']['validated']
    if late:node.active=False
    success(clearance)
    if late:
        assert not row['clearance_rpc_evidence']['validated'] and not scored
        return
    assert not stopped and len(scored)==1
    assert row['clearance_rpc_evidence']['validated']
    assert row['feasible'] is False and evidence.rejected(node,row)


def test_private_transport_failure_takes_precedence_over_clearance():
    node,_,row,_,_=fixture()
    row['loaded_path_checks']=[dict(stage='transfer',success=False)]
    assert not reverse.forward_geometric_rejection(node,row)


def add_search_witness(node,candidate,row):
    node.grasp_candidate_min_obstacle_clearance_m=.005
    node.grasp_candidate_clearance_excluded_world_objects=['table']
    request=EvaluateTrajectoryClearance.Request(group_name='panda_arm',excluded_world_objects=['table'])
    prefix=row['pre_grasp_trajectory'].joint_trajectory
    request.trajectory.joint_trajectory.joint_names=evidence.ARM+evidence.FINGERS
    request.trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=list(p.positions)+[.035,.035])
        for p in prefix.points]+[JointTrajectoryPoint(positions=row['preclose_approach_check']['trajectory_end_positions']+[.035,.035])]
    response=EvaluateTrajectoryClearance.Response(success=True,minimum_clearance_m=-.001,
        unfiltered_minimum_clearance_m=-.001,robot_link='panda_leftfinger',world_object='barrier',
        unfiltered_robot_link='panda_leftfinger',unfiltered_world_object='barrier')
    set_message_fields(response.source_scene,ros_scene_fields(node.payload_contact_session.expected))
    value=evidence.prepare(node,candidate,row,request,clock=lambda:10.)
    measured=evidence.finish(node,candidate,request,value,response,clock=lambda:10.1)
    row.update({k:v for k,v in measured.items() if k!='rejected'})
    row.update(feasible=False,clearance_margin_rejected=True,clearance_rpc_evidence=value)


def test_search_continues_only_original_next_seed_and_retains_failed_request(monkeypatch):
    from test_upright_seed_first import fixture as search_fixture,forward
    from panda_manipulation.pick_plan_pipeline import normalized_joint_limit_margin
    node,candidate,_,queries,_=search_fixture(monkeypatch)
    # The fixture's phase transition has not used the real contact updater.
    node.payload_contact_session.events[-1].update(phase=node.payload_contact_session.phase,
        expected=deepcopy(node.payload_contact_session.expected))
    reverse.try_start_initial(node,candidate,normalized_joint_limit_margin)
    search=node.open_reverse_branch_search;row=forward(node,candidate,True)
    add_search_witness(node,candidate,row)
    assert evidence.rejected(node,row)
    assert search.forward_complete()
    assert len(queries)==6 and search.index==1 and search.awaiting_forward
    assert not node.failures and not node.completed
    retained=search.audit['attempts'][0]['forward']
    assert retained['clearance_rpc_evidence']['validated'] and not retained['feasible']
    assert 'clearance_rpc_evidence' not in search.result  # Never inherit a previous seed's scalar refusal.
    assert node.open_reverse_branch_search_count==1


@pytest.mark.parametrize('fault',['none','prefix','candidate','owner','missing_request','missing_evidence'])
def test_independent_search_reader_replays_clearance_and_prefix_binding(monkeypatch,fault):
    from test_upright_seed_first import evidence as search_evidence
    task=search_evidence(monkeypatch)
    audit=task['open_reverse_branch_audits'][0];attempt=audit['attempts'][0]
    row=attempt['forward'];candidate=audit['candidate']
    node,_,_,_,_=fixture()
    node.private_prediction_events=task['private_prediction_events']
    row['pre_grasp_trajectory']=RobotTrajectory()
    prefix=row['pre_grasp_trajectory'].joint_trajectory
    prefix.joint_names=attempt['connection']['joint_names']
    prefix.points=[JointTrajectoryPoint(positions=p) for p in attempt['connection']['joint_positions']]
    add_search_witness(node,candidate,row)
    row.pop('pre_grasp_trajectory')
    audit.update(success=False,selected_seed_index=None)
    task.update(payload_contact_events=node.payload_contact_session.events,
        grasp_candidate_min_obstacle_clearance_m=.005,grasp_candidate_clearance_excluded_world_objects=['table'])
    if fault=='prefix':row['clearance_rpc_evidence']['prefix_positions'][0][0]+=.01
    elif fault=='candidate':row['clearance_rpc_evidence']['candidate']['grasp_pose']['position']['x']+=.01
    elif fault=='owner':task['payload_contact_events'][0]['apply_acknowledged']=False
    elif fault=='missing_request':row['clearance_rpc_evidence'].pop('request')
    elif fault=='missing_evidence':row.pop('clearance_rpc_evidence')
    assert bool(reverse.readback_errors(task)) is (fault!='none')


def test_source_witness_is_taken_inside_original_read_lock_and_is_opt_in():
    root=Path(__file__).resolve().parents[3]
    text=(root/'src/panda_manipulation_cpp/src/trajectory_clearance_server.cpp').read_text()
    legacy=text[text.index('"/evaluate_trajectory_clearance",'):text.index('source_group_ = create_callback_group')]
    lock=legacy.index('planning_scene_monitor::LockedPlanningSceneRO scene(')
    reference=legacy.index('PlanningSceneConstPtr& locked = scene;',lock)
    assert lock<reference<legacy.index('evaluate(*locked, request, response);',reference)
    distance_query=text[text.index('void evaluate('):]
    flag=distance_query.index('if (request->include_source_scene)')
    snapshot=distance_query.index('scene.getPlanningSceneMsg(response->source_scene);',flag)
    assert flag<snapshot<distance_query.index('moveit::core::RobotState state(',snapshot)
