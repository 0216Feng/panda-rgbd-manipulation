"""Private calibrated placement branches, immutable anchors and world release frames."""
from copy import deepcopy
from math import cos,sin
from types import SimpleNamespace as NS
import json

import pytest
from geometry_msgs.msg import Pose,PoseStamped
from moveit_msgs.msg import RobotState,RobotTrajectory
from moveit_msgs.srv import GetCartesianPath
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation import private_loaded_reverse as loaded
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.computation_budget import ComputationBudget
from panda_manipulation.geometry import compose_pose,pose_from_dict
from panda_manipulation.loaded_path_precheck import LoadedPathPrecheck
from test_payload_prediction import fixture as prediction_fixture
from test_loaded_path_precheck import Fixture,pose
from test_placement_precheck import method

HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]


def fixture(monkeypatch):
    node,_,response=prediction_fixture('ATTACHED_TRANSFER')
    state=deepcopy(response.solution);state.joint_state.position=HOME+[.025,.025]
    state.attached_collision_objects[0].object.pose.orientation.x=1.
    state.attached_collision_objects[0].object.pose.orientation.w=0.
    response.predicted_scope.robot_state.attached_collision_objects=deepcopy(state.attached_collision_objects)
    helper=Fixture();clock=[10.]
    node.loaded_reverse_branch_policy=loaded.POLICY;node.loaded_reverse_probe_audits=[];node.loaded_reverse_execution_audits=[]
    node.end_effector_link='panda_hand';node.payload_contact_policy='shared_payload_contacts_v1'
    node.computation_budget=ComputationBudget(lambda:clock[0]);node.computation_budget.start()
    node.fixed_home_state=lambda:deepcopy(state)
    node.grasp_candidate_prevalidation_min_joint_limit_margin=.01;node.cartesian_retry_max_step=.005
    node.to_pose=helper.to_pose;node.to_pose_stamped=helper.to_pose_stamped
    def cart(target,step,**kw):
        request=GetCartesianPath.Request(max_step=step,max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
        request.header.frame_id=target['frame_id'];request.waypoints=[node.to_pose(target)];return request
    node.make_cartesian_request=cart
    node.failures=[];node.finish_failed=lambda reason:(node.failures.append(reason),setattr(node,'active',False))
    expected=scene_snapshot(response.predicted_scope)
    node.payload_contact_session.phase='ATTACHED_TRANSFER';node.payload_contact_session.expected=expected
    calibration=dict(phase='ATTACHED_LIFT',calibration=dict(policy='python_owned_attachment_pose_calibration_v2'),apply_acknowledged=True,errors=[])
    owner=dict(sequence=2,phase='ATTACHED_TRANSFER',observed=deepcopy(expected))
    node.payload_contact_session.events=[calibration,owner]
    node.execute_trajectories=True;node.visualize_only_execution=False;node.measured_robot_state=lambda:deepcopy(state)
    node.latest_joint_state=JointState(name=loaded.ARM+loaded.FINGERS,position=HOME+[.025,.025],velocity=[0.]*9)
    node.latest_joint_state.header.stamp.sec=5;node.latest_joint_state_received_monotonic_s=9.99
    node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=5000000000))
    node.candidate=dict(candidate_id='shared_palm_v1_pitch-20_yaw00',place_pose=pose(.5,-.3,.15,downward=True),
        pre_place_pose=pose(.5,-.3,.27,downward=True),object_in_hand_pose=pose(0.,0.,0.,'panda_hand',True))
    node.payload_recovery_measurements=NS(samples=[dict(sequence=1,received_monotonic_s=9.99,pose=pose(.55,0.,.84,'world'))])
    node.place_transfer_max_joint_path_length=4.5;node.release_retreat_max_joint_path_length=1.5
    monkeypatch.setattr(loaded.time,'monotonic',lambda:clock[0])
    return node,state,response,clock


def client(node,response,mode_fail=None,bad_fraction=None,bad_margin=False):
    queries=[]
    def call(n,query,report,success,failure):
        queries.append(deepcopy(query));sequence=len(n.private_prediction_events)+1;report['private_prediction_sequence']=sequence
        event=dict(sequence=sequence,mode=int(query.mode),phase=query.phase,request=message_to_ordereddict(query),
            source_phase=query.source_phase,
            executed=False,errors=[],source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[],
            wall_time_s=.01,fraction=1.,source_acquisition_report=dict(valid=True,failure_stage=''))
        n.private_prediction_events.append(event)
        if mode_fail==query.mode:
            stage,reason={0:('ik','private collision-aware IK failed'),1:('cartesian','private Cartesian path incomplete')}[query.mode]
            event.update(errors=[reason],source_acquisition_report=dict(valid=False,failure_stage=stage))
            failure(reason);return
        value=deepcopy(response);value.solution=deepcopy(query.start_state);value.fraction=1.
        values=dict(zip(value.solution.joint_state.name,value.solution.joint_state.position));values.update(zip(loaded.ARM,HOME))
        if query.mode==1 and bad_margin:values['panda_joint4']=0.
        value.solution.joint_state.position=[values[name] for name in value.solution.joint_state.name]
        path=value.trajectory.joint_trajectory;path.joint_names=loaded.ARM[:]
        path.points=[JointTrajectoryPoint(positions=[values[name] for name in loaded.ARM]) for _ in range(2)]
        if query.mode==1 and bad_margin:path.points[0].positions=HOME[:]
        if query.mode==1 and bad_fraction is not None:value.fraction=bad_fraction
        success(value)
    return call,queries


def test_probe_uses_private_attached_owner_preserves_fingers_and_all_three_seeds(monkeypatch):
    n,state,response,_=fixture(monkeypatch);before=deepcopy(state);source=deepcopy(n.payload_contact_session.expected)
    call,queries=client(n,response);monkeypatch.setattr(loaded,'call_prediction',call);results=[]
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',results.append,
                 candidate_id=n.candidate['candidate_id']).start()
    assert not n.failures and len(results)==1 and len(results[0])==3
    assert all(r['reverse_valid'] for r in results[0]) and [q.mode for q in queries]==[0,1]*3
    assert all(q.phase=='ATTACHED_DESCENT' and q.payload.header.frame_id=='panda_hand' for q in queries)
    assert all(list(q.start_state.joint_state.position[-2:])==[.025,.025] for q in queries)
    assert state==before and n.payload_contact_session.expected==source
    assert sum(e['kind']=='start' for e in n.computation_budget.events)==1


def test_reverse_request_uses_exact_canonical_payload_returned_by_ik(monkeypatch):
    n,state,response,_=fixture(monkeypatch);queries=[];results=[]
    obj=state.attached_collision_objects[0].object
    primitive=deepcopy(obj.pose);primitive.position.z=.115
    obj.pose=Pose();obj.pose.orientation.w=1.;obj.primitive_poses=[primitive]
    n.payload_contact_session.expected['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['z']=.115
    call,_=client(n,response)
    def canonical(n,query,report,success,failure):
        queries.append(deepcopy(query))
        if query.mode==1:assert query.start_state.attached_collision_objects[0].object==query.payload
        def accepted(value):
            if query.mode==0:
                body=value.solution.attached_collision_objects[0].object
                body.pose=deepcopy(body.primitive_poses[0]);body.primitive_poses=[Pose()]
                body.primitive_poses[0].orientation.w=1.
            success(value)
        call(n,query,report,accepted,failure)
    monkeypatch.setattr(loaded,'call_prediction',canonical)
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',results.append).start()
    assert not n.failures and all(r['reverse_valid'] for r in results[0]) and len(queries)==6


@pytest.mark.parametrize('mode',(0,1))
def test_geometric_failure_never_exceeds_declared_seed_budget(monkeypatch,mode):
    n,state,response,_=fixture(monkeypatch);call,queries=client(n,response,mode_fail=mode)
    monkeypatch.setattr(loaded,'call_prediction',call);results=[]
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',results.append).start()
    assert len(queries)==3*(mode+1) and not n.failures and not any(r['reverse_valid'] for r in results[0])


def test_failed_reverse_margin_is_retained_before_rejection(monkeypatch):
    n,state,response,_=fixture(monkeypatch);call,_=client(n,response,bad_margin=True)
    monkeypatch.setattr(loaded,'call_prediction',call);results=[]
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',results.append).start()
    assert all(not r['reverse_valid'] and r['reverse']['joint_positions'] and r['reverse']['joint_limit_margin']==0.
               for r in results[0])


@pytest.mark.parametrize('fraction',(.99,float('nan')))
def test_partial_and_malformed_reverse_cannot_produce_a_branch(monkeypatch,fraction):
    n,state,response,_=fixture(monkeypatch);call,_=client(n,response,bad_fraction=fraction)
    monkeypatch.setattr(loaded,'call_prediction',call);results=[]
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',results.append).start()
    if fraction==.99:assert not any(r['reverse_valid'] for r in results[0])
    else:assert n.failures and not results


def test_budget_exhaustion_before_query_is_terminal(monkeypatch):
    n,state,_,clock=fixture(monkeypatch);clock[0]=51.
    monkeypatch.setattr(loaded,'call_prediction',lambda *args:pytest.fail('query after original ledger exhausted'))
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',lambda _:None).start()
    assert n.failures


@pytest.mark.parametrize('fault',('model','epoch','arm','finger','translation','rotation','stale'))
def test_runtime_anchor_never_uses_stale_nominal_or_changed_measured_ownership(monkeypatch,fault):
    n,_,_,_=fixture(monkeypatch);anchor=loaded.execution_anchor(n)
    if fault=='model':
        n.payload_contact_session.expected['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x']+=.001
    elif fault=='epoch':n.payload_contact_session.events[-1]['sequence']=3
    elif fault=='arm':n.latest_joint_state.position[0]+=.002
    elif fault=='finger':n.latest_joint_state.position[-1]+=.0002
    elif fault=='translation':n.payload_recovery_measurements.samples[-1]['pose']['position']['x']+=.003
    elif fault=='rotation':
        n.payload_recovery_measurements.samples[-1]['pose']['orientation']=dict(x=0.,y=sin(.02),z=0.,w=cos(.02))
    else:n.latest_joint_state_received_monotonic_s=9.
    with pytest.raises(ValueError):loaded.verify_anchor(n,anchor)


def test_runtime_requires_actual_owned_calibration_and_never_reuses_nominal_branches(monkeypatch):
    n,_,_,_=fixture(monkeypatch);n.payload_contact_session.events[0].pop('calibration')
    with pytest.raises(ValueError,match='calibration'):loaded.Execution(n)


def test_execution_rechecks_each_full_suffix_from_same_calibrated_lift(monkeypatch):
    n,state,_,_=fixture(monkeypatch);original=deepcopy(state);seen=[];admitted=[]
    n.accept_private_loaded_transfer=admitted.append
    def verified(node,field,complete):
        assert field=='pre_transfer_attachment_check'
        node.private_loaded_execution.audit[field]=dict(passed=True,unit_fixture=True)
        complete()
    monkeypatch.setattr(loaded,'verify_attachment',verified)
    class Probe:
        def __init__(self,node,start,place,pre,scope,complete,**kw):
            assert scope=='measured_execution' and start==original and start is not state
            self.complete=complete
        def start(self):self.complete([dict(seed_index=i,reverse_valid=True,joint_limit_margin=.2,
            pre_grasp_joint_names=loaded.ARM[:],pre_grasp_joint_positions=[q+.01*i for q in HOME]) for i in (0,1)])
    monkeypatch.setattr(loaded,'Probe',Probe)
    def plan(trial,stage,target,callback,limit,joint_target):
        assert trial.state==original and trial.released_object is None;seen.append(deepcopy(trial.state))
        if len(seen)==1:
            trial.state.joint_state.position[0]=2.;trial.released_object=object()
            n.private_prediction_events.append(dict(sequence=1,mode=1,phase='ATTACHED_DESCENT',request=dict(mode=1,phase='ATTACHED_DESCENT'),
                source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[],wall_time_s=.01,
                source_acquisition_report=dict(valid=False,failure_stage='cartesian'),errors=['private Cartesian path incomplete']))
            trial.complete(False,[dict(stage='descent_1',success=False,private_prediction_sequence=1)],'geometry rejected');return
        transfer=RobotTrajectory();transfer.joint_trajectory.joint_names=loaded.ARM[:]
        transfer.joint_trajectory.points=[JointTrajectoryPoint(positions=HOME) for _ in range(2)]
        trial.trajectories['transfer']=transfer;trial.trajectory_starts['transfer']=deepcopy(original)
        trial.complete(True,[dict(stage=s,success=True) for s in ('transfer','descent_1','release_state','retreat','home')],'complete')
    monkeypatch.setattr(LoadedPathPrecheck,'plan',plan)
    operation=loaded.Execution(n);n.private_loaded_execution=operation;operation.start()
    assert not n.failures and len(seen)==2 and admitted==[operation]
    assert operation.audit['whole_suffix_passed'] and operation.audit['selected_seed_index']==1
    assert [r['passed'] for r in operation.audit['branches']]==[False,True]
    assert state==original and operation.trial.trajectories['transfer']


def test_fresh_relative_attachment_failure_blocks_measured_search_before_any_prefix(monkeypatch):
    n,_,_,_=fixture(monkeypatch)
    operation=loaded.Execution(n);n.private_loaded_execution=operation
    def rejected(node,field,complete):
        assert field=='pre_transfer_attachment_check'
        node.private_loaded_execution.audit[field]=dict(passed=False,unit_fixture=True)
        node.finish_failed('fresh relative attachment rejected')
    monkeypatch.setattr(loaded,'verify_attachment',rejected)
    monkeypatch.setattr(loaded,'Probe',lambda *args,**kwargs:pytest.fail('planned from an invalid measured attachment'))
    operation.start()
    assert n.failures==['fresh relative attachment rejected'] and not operation.audit['transfer_admitted']


def test_robot_drift_during_fresh_observation_cannot_reset_the_loaded_start(monkeypatch):
    n,_,_,_=fixture(monkeypatch)
    operation=loaded.Execution(n);n.private_loaded_execution=operation
    def verified(node,field,complete):
        node.latest_joint_state.position[0]+=.002
        complete()
    monkeypatch.setattr(loaded,'verify_attachment',verified)
    monkeypatch.setattr(loaded,'Probe',lambda *args,**kwargs:pytest.fail('searched after measured start changed'))
    operation.start()
    assert len(n.failures)==1 and 'changed during private suffix planning' in n.failures[0]
    assert not operation.audit['transfer_admitted']


@pytest.mark.parametrize('field',('pre_transfer_attachment_check','post_transfer_attachment_check'))
@pytest.mark.parametrize('fault',('none','operation','epoch','phase','model','inactive'))
def test_attachment_observation_rechecks_owner_after_asynchronous_reply(monkeypatch,field,fault):
    from panda_manipulation import attachment_calibration
    n,_,_,_=fixture(monkeypatch);pending=[];completed=[]
    operation=loaded.Execution(n);n.private_loaded_execution=operation
    n.candidate['object_pose']=pose(.55,0.,.1);n.owned_attachment_calibration_reference={}
    monkeypatch.setattr(attachment_calibration,'observe',lambda node,frame,complete,failed:pending.append(complete))
    monkeypatch.setattr(loaded,'attachment_check',lambda *args:dict(passed=True))
    loaded.verify_attachment(n,field,lambda:completed.append(True))
    assert len(pending)==1 and not completed
    if fault=='operation':n.private_loaded_execution=object()
    elif fault=='epoch':n.payload_contact_session.events[-1]['sequence']+=1
    elif fault=='phase':n.payload_contact_session.phase='ATTACHED_DESCENT'
    elif fault=='model':n.payload_contact_session.expected['robot_state']['attached_collision_objects'][0]['object']['pose']['position']['x']+=.003
    elif fault=='inactive':n.active=False
    pending[0]({})
    assert completed==([True] if fault=='none' else [])
    assert bool(n.failures) is (fault not in ('none','inactive'))
    assert (field in operation.audit) is (fault=='none')


def test_calibrated_payload_release_does_not_compose_local_offset_twice(monkeypatch):
    n,state,_,_=fixture(monkeypatch)
    local=pose(.02,.01,.11,'panda_hand');n.candidate['object_in_hand_pose']=local
    payload=state.attached_collision_objects[0].object
    payload.pose=n.to_pose(local);payload.primitive_poses=[Pose()];payload.primitive_poses[0].orientation.w=1.
    check=LoadedPathPrecheck(n,n.candidate,state,lambda *args:None);check.state=deepcopy(state)
    check.place=deepcopy(n.candidate['place_pose']);check.pre_place=deepcopy(n.candidate['pre_place_pose'])
    n.gripper_open_position=.035;n.release_clearance_height=.12
    monkeypatch.setattr(LoadedPathPrecheck,'plan',lambda *args:None)
    hand=pose(.5,-.3,.15,downward=True);expected=compose_pose(pose_from_dict(hand),pose_from_dict(local),'panda_link0')
    check.apply_release(hand)
    released=check.released_object
    assert released.pose.position.x==released.pose.position.y==released.pose.position.z==0. and released.pose.orientation.w==1.
    assert released.primitive_poses[0]==n.to_pose(expected.as_dict())
    assert not check.state.attached_collision_objects and list(check.state.joint_state.position[-2:])==[.035,.035]


def test_actual_runtime_transfer_uses_cached_measured_prefix_not_a_new_plan():
    seen=[];trajectory=RobotTrajectory();trajectory.joint_trajectory.joint_names=loaded.ARM[:]
    trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=HOME)]
    operation=NS(trial=NS(trajectories=dict(transfer=trajectory),trajectory_starts=dict(transfer=RobotState()),
        checks=[dict(stage=s,success=True,private_prediction_sequence=1) for s in ('transfer','descent_1','release_state','retreat','home')]),
        audit=dict(selected_seed_index=0,whole_suffix_passed=True,confirmed_anchor=dict(unit_fixture=True)))
    n=NS(pre_place_goal_requests=[],ompl_metrics=[],private_prediction_events=[dict(wall_time_s=.01,
        request=dict(motion_plan_request=dict(planner_id='RRTConnectkConfigDefault')))],
        record_step=lambda *args:None,end_state_from_trajectory=lambda _:RobotState(),after_pre_place=lambda:None,
        handle_successful_trajectory=lambda *args:seen.append(args),finish_failed=lambda _:pytest.fail('valid cached transfer rejected'))
    from panda_manipulation.pick_plan_pipeline import ordered_joint_positions,joint_path_length
    n.private_loaded_execution=operation
    method('accept_private_loaded_transfer',ordered_joint_positions=ordered_joint_positions,joint_path_length=joint_path_length,deepcopy=deepcopy)(n,operation)
    assert len(seen)==1 and seen[0][2] is trajectory and operation.audit['transfer_admitted'] is True
    assert seen[0][0]=='ompl_to_pre_place'


@pytest.mark.parametrize('fault',('other_operation','not_passed','no_anchor','no_trial','missing_home','rejected_stage'))
def test_actual_transfer_handoff_rejects_every_unvalidated_cached_operation(fault):
    operation=NS(trial=NS(checks=[dict(stage='transfer',success=True),dict(stage='home',success=True)]),
        audit=dict(whole_suffix_passed=True,confirmed_anchor=dict(unit_fixture=True)))
    failures=[];node=NS(private_loaded_execution=operation,finish_failed=failures.append)
    if fault=='other_operation':node.private_loaded_execution=object()
    elif fault=='not_passed':operation.audit['whole_suffix_passed']=False
    elif fault=='no_anchor':operation.audit['confirmed_anchor']=None
    elif fault=='no_trial':operation.trial=None
    elif fault=='missing_home':operation.trial.checks.pop()
    else:operation.trial.checks[0]['success']=False
    method('accept_private_loaded_transfer')(node,operation)
    assert len(failures)==1 and 'verified whole' in failures[0]


def probe_evidence(monkeypatch):
    n,state,response,clock=fixture(monkeypatch);call,_=client(n,response)
    monkeypatch.setattr(loaded,'call_prediction',call)
    loaded.Probe(n,state,n.candidate['place_pose'],n.candidate['pre_place_pose'],'measured_execution',lambda _:None).start()
    clock[0]=11.;n.computation_budget.finish(False)
    return dict(loaded_reverse_branch_policy=loaded.POLICY,use_ompl_for_place=True,use_cartesian_pre_place_transfer=False,
        loaded_reverse_probe_audits=n.loaded_reverse_probe_audits,loaded_reverse_execution_audits=[],
        private_prediction_events=n.private_prediction_events,computation_budget=n.computation_budget.snapshot(),
        shared_grasp_contract=dict(place_center=pose(.5,-.3,.15)),pre_place_height_offset=.12,
        grasp_candidate_prevalidation_min_joint_limit_margin=.01,final_state='FAILED')


def test_probe_readback_never_promotes_a_probe_to_task_success(monkeypatch):
    data=probe_evidence(monkeypatch)
    assert loaded.readback_errors(data)==[]
    data['final_state']='SUCCESS'
    assert loaded.readback_errors(data)


@pytest.mark.parametrize('fault',('phase','fingers','goal','scope','budget','fraction','margin','count','endpoint'))
def test_independent_probe_readback_rejects_changed_private_geometry_or_budget(monkeypatch,fault):
    data=probe_evidence(monkeypatch);audit=data['loaded_reverse_probe_audits'][0];row=audit['reports'][0]
    if fault=='phase':data['private_prediction_events'][0]['request']['phase']='ATTACHED_TRANSFER'
    elif fault=='fingers':data['private_prediction_events'][0]['request']['start_state']['joint_state']['position'][-1]=.024
    elif fault=='goal':audit['place']['position']['x']+=.001
    elif fault=='scope':audit['scope']='nominal_precheck'
    elif fault=='budget':row['remaining_original_budget_s']-=1.
    elif fault=='fraction':row['reverse']['fraction']=.99
    elif fault=='margin':row['reverse']['joint_limit_margin']=.99
    elif fault=='count':audit['reports'].append(deepcopy(row))
    else:row['pre_grasp_joint_positions'][0]+=.01
    assert loaded.readback_errors(data)


@pytest.mark.parametrize('fault',('none','position','rotation','stale'))
def test_post_transfer_check_uses_full_measured_pose_without_recalibrating_model(fault):
    from test_measured_fk_sampling import full_pose_evidence
    from panda_manipulation.geometry import quaternion_multiply,quaternion_from_euler,Quaternion
    value,observation=full_pose_evidence();model=deepcopy(value['measured_object_in_hand_pose'])
    if fault=='position':model['position']['x']+=.003
    elif fault=='rotation':
        q=Quaternion(**model['orientation']);model['orientation']=quaternion_multiply(quaternion_from_euler(0.,.04,0.),q).as_dict()
    elif fault=='stale':observation['observed_monotonic_s']+=1.
    before=deepcopy(model)
    if fault=='stale':
        with pytest.raises(ValueError):loaded.attachment_check(observation,value['nominal_object_pose'],value['reference'],model)
    else:
        result=loaded.attachment_check(observation,value['nominal_object_pose'],value['reference'],model)
        assert result['passed'] is (fault=='none') and result['model_written'] is False
    assert model==before


def test_conditioned_descent_retains_original_object_goal_not_measured_offset():
    from panda_manipulation.pick_plan_pipeline import anchored_place_descent_poses,interpolated_place_descent_poses
    calls=[];goal=pose(.5,-.3,.15,downward=True);pre=pose(.5,-.3,.27,downward=True)
    node=NS(candidate=dict(place_pose=deepcopy(goal),pre_place_pose=pre),loaded_reverse_branch_policy=loaded.POLICY,
        verify_payload_after_transfer=lambda _:True,capture_place_descent_payload_anchor=lambda:True,
        capture_place_descent_reference=lambda:None,execute_trajectories=True,visualize_only_execution=False,
        current_end_effector_position=lambda _:(.505,-.3,.272),place_descent_stage_count=3,place_descent_backend='cartesian',
        record_step=lambda *args:None,plan_next_place_descent_stage=lambda:calls.append(True))
    method('begin_staged_place_descent',anchored_place_descent_poses=anchored_place_descent_poses,
           interpolated_place_descent_poses=interpolated_place_descent_poses)(node)
    assert calls==[True] and node.candidate['place_descent_stage_3_pose']==goal


def test_new_source_purpose_is_one_center_scene_and_not_an_old_qualification():
    from panda_manipulation import private_loaded_probe as protocol
    import capture_controlled_rgbd_snapshot as capture
    frozen=protocol.plan('a'*40,'1'*32)
    assert len(frozen['body']['sources'])==len(frozen['body']['tasks'])==1
    scene=frozen['body']['sources'][0]['scene_id']
    binding=capture.planned_source_binding(frozen,scene,'a'*40)
    assert binding['placement_policy']==loaded.POLICY and binding['qualification_input_allowed'] is False
    assert frozen['body']['use_cartesian_pre_place_transfer'] is False


def test_old_reader_refuses_private_loaded_route_even_if_approach_diagnostic_is_admitted(tmp_path):
    from panda_manipulation import resumable_experiment as flow
    import run_fixed_regression as reader
    config=dict(loaded_reverse_branch_policy=loaded.POLICY)
    for filename,value in (('result.json',{}),('experiment_config.json',config),('source_manifest.json',{}),('cleanup.json',{})):
        flow.atomic(tmp_path/filename,value)
    result=reader.grade_capture(tmp_path,'python','a'*40,{},allow_open_reverse=True)
    assert not result['passed'] and any('private loaded reverse diagnostic' in e for e in result['errors'])
