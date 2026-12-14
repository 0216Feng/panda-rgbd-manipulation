"""One additional seed search; complete forward admission remains mandatory."""
import ast
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import RobotState, MotionPlanRequest, Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath
from trajectory_msgs.msg import JointTrajectoryPoint
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation import open_reverse_branch as recovery
from panda_manipulation.computation_budget import ComputationBudget
from panda_manipulation.prediction_diagnostics import POLICY as DIAGNOSTIC, SCOPE
from panda_manipulation.preclose_approach import SPEC as PRECLOSE, ARM, FINGERS
from test_preclose_approach import setup
from test_placement_precheck import method

HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]


@pytest.mark.parametrize('fault',(None,'disabled','wrong_phase','source_error','wrong_mode','partial','sent',
                                  'missing_digest','changed_points','changed_limit','wrong_length','within_limit'))
def test_transfer_length_retry_recomputes_unsent_response(fault):
    from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY
    positions=[[0.]*7,[1.,0.,0.,0.,0.,0.,0.],[5.,0.,0.,0.,0.,0.,0.]]
    event=dict(sequence=2,mode=1,phase='ATTACHED_TRANSFER',source_phase='APPROACH_WORLD',
        executed=False,fraction=1.,request=dict(mode=1,phase='ATTACHED_TRANSFER',source_phase='APPROACH_WORLD'),
        source_acquisition_report=dict(valid=True),errors=[],source_validation_errors=[],
        diagnostic_validation_errors=[],goal_clearance_validation_errors=[])
    node=NS(pregrasp_probe_policy=PREGRASP_PROBE_POLICY,place_transfer_max_joint_path_length=4.5,
        private_prediction_events=[{},event],open_reverse_branch_search=NS(awaiting_forward=True))
    trajectory=NS(joint_trajectory=NS(joint_names=list(ARM),points=[NS(positions=row) for row in positions]))
    recovery.record_forward_transfer_response(node,event,trajectory)
    report=dict(stage='transfer',private_prediction_sequence=2,success=False,executed=False,
        nominal_payload_attached=True,moveit_error_code=1,joint_path_length_rad=5.,
        quality_rejection=dict(kind='joint_path_length',value=5.,limit=4.5),
        quality_path_witness=dict(joint_names=list(ARM),positions=positions),
        reason='path length 5.000rad exceeds limit 4.5')
    result=dict(loaded_path_checks=[report],feasible=False,loaded_path_valid=False,place_endpoint_valid=True,
        preclose_approach_valid=True,preclose_approach_check=dict(private_prediction_sequence=1),
        reason='transfer: '+report['reason'])
    if fault=='disabled':node.pregrasp_probe_policy='none'
    elif fault=='wrong_phase':event['phase']='ATTACHED_DESCENT'
    elif fault=='source_error':event['source_validation_errors']=['bad source']
    elif fault=='wrong_mode':event['request']['mode']=2
    elif fault=='partial':event['fraction']=.99
    elif fault=='sent':event['executed']=True
    elif fault=='missing_digest':event.pop(recovery.TRANSFER_WITNESS)
    elif fault=='changed_points':positions[-1][0]=6.
    elif fault=='changed_limit':report['quality_rejection']['limit']=4.8
    elif fault=='wrong_length':report['joint_path_length_rad']=6.
    elif fault=='within_limit':node.place_transfer_max_joint_path_length=6.
    assert recovery.forward_transfer_length_rejection(node,result) == (fault is None)
    if fault is None:
        retries=[]
        search=NS(awaiting_forward=True,result=result,node=node,audit={'attempts':[{}]},next=retries.append)
        assert recovery.Search.forward_complete(search)
        assert retries==[result['reason']] and result['feasible'] is False
        assert search.audit['attempts'][0]['forward_retry']=='verified_transfer_length'


@pytest.mark.parametrize('fault',(None,'disabled','wrong_phase','source_error','missing_knots',
                                  'unordered','within_limit','changed_limit','sent','wrong_duration'))
def test_descent_duration_refusal_only_admits_bounded_seed_retry(fault):
    from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY
    report=dict(stage='descent_6',private_prediction_sequence=1,success=False,executed=False,
        nominal_payload_attached=True,fraction=1.,moveit_error_code=1,
        trajectory_quality=dict(duration_s=31.),
        quality_rejection=dict(kind=recovery.DURATION_REFUSAL,value=31.,limit=15.),
        reason='duration=31.000s exceeds contact-zone limit 15.000s')
    result=dict(loaded_path_checks=[report],feasible=False,loaded_path_valid=False,place_endpoint_valid=True,
                preclose_approach_valid=True,reason='descent_6: '+report['reason'])
    event=dict(sequence=1,mode=1,phase='ATTACHED_DESCENT',executed=False,fraction=1.,
        request=dict(mode=1,phase='ATTACHED_DESCENT'),source_acquisition_report=dict(valid=True),
        errors=[],source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[])
    event[recovery.DURATION_REFUSAL]=[0,10**9,31*10**9]
    node=NS(pregrasp_probe_policy=PREGRASP_PROBE_POLICY,private_prediction_events=[event],
            place_descent_max_trajectory_duration_s=15.)
    if fault=='disabled':node.pregrasp_probe_policy='none'
    elif fault=='wrong_phase':event['phase']='READY_WORLD'
    elif fault=='source_error':event['source_validation_errors']=['bad source']
    elif fault=='missing_knots':event.pop(recovery.DURATION_REFUSAL)
    elif fault=='unordered':event[recovery.DURATION_REFUSAL].insert(1,31*10**9)
    elif fault=='within_limit':node.place_descent_max_trajectory_duration_s=40.
    elif fault=='changed_limit':report['quality_rejection']['limit']=20.
    elif fault=='sent':event['executed']=True
    elif fault=='wrong_duration':event[recovery.DURATION_REFUSAL][-1]+=1000
    assert recovery.forward_duration_rejection(node,result) == (fault is None)
    if fault is None:
        retries=[]
        search=NS(awaiting_forward=True,result=result,node=node,audit={'attempts':[{}]},next=retries.append)
        assert recovery.Search.forward_complete(search)
        assert retries==[result['reason']] and result['feasible'] is False


def fixture():
    node,request,response=setup(); clock=[10.]
    budget=ComputationBudget(lambda:clock[0]);budget.start()
    state=RobotState(is_diff=True);state.joint_state.name=list(ARM+FINGERS)
    state.joint_state.position=HOME+[.04,.04]
    diagnostic=dict(policy=DIAGNOSTIC,scope=SCOPE,available=True,validity_checks=1,
        bound_rejections=0,collision_rejections=0,first_collision_body_a='',first_collision_body_b='',
        collision_details_error='',first_collision_joint_names=[],first_collision_joint_positions=[])
    event=dict(sequence=1,mode=1,phase='READY_WORLD',executed=False,fraction=.2,
        errors=['private Cartesian path incomplete'],source_validation_errors=[],diagnostic_validation_errors=[],
        goal_clearance_validation_errors=[],cartesian_diagnostics=diagnostic,
        source_acquisition_report=dict(valid=False,failure_stage='cartesian'),request=message_to_ordereddict(request))
    check=dict(PRECLOSE,success=False,executed=False,reason='private Cartesian path incomplete',private_prediction_sequence=1)
    result=dict(candidate_id='fixture_pitch-20',preclose_approach_check=check,preclose_approach_attempts=[check],
        preclose_approach_valid=False,feasible=False,yaw_offset_deg=0.)
    target=dict(frame_id='panda_link0',position=dict(x=.55,y=0.,z=.18),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    candidate=dict(candidate_id='fixture_pitch-20',grasp_pitch_offset_deg=-20.,grasp_pose=deepcopy(target),pre_grasp_pose=deepcopy(target))
    candidate['pre_grasp_pose']['position']['z']+=.12
    node.open_reverse_branch_policy=recovery.POLICY;node.open_reverse_branch_search_count=0
    node.open_reverse_branch_audits=[];node.open_reverse_branch_search=None
    node.private_prediction_events=[event];node.computation_budget=budget
    node.grasp_candidate_prevalidation_start_state=state;node.fixed_home_state=lambda:deepcopy(state)
    node.grasp_candidate_prevalidation_min_joint_limit_margin=.01;node.cartesian_retry_max_step=.005
    node.grasp_prevalidation_planner_id=lambda:'RRTConnectkConfigDefault'
    def pose(value):
        p=Pose()
        for k in 'xyz':setattr(p.position,k,value['position'][k])
        for k in 'xyzw':setattr(p.orientation,k,value['orientation'][k])
        return p
    node.to_pose=pose
    def cart(value,step,**kw):
        q=GetCartesianPath.Request(max_step=step,max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
        q.header.frame_id='panda_link0';q.waypoints=[pose(value)];return q
    node.make_cartesian_request=cart
    def motion(values,start,planner,tolerance):
        q=MotionPlanRequest(group_name='panda_arm',num_planning_attempts=1,allowed_planning_time=5.,
            max_velocity_scaling_factor=.15,max_acceleration_scaling_factor=.15)
        q.start_state=deepcopy(start)
        q.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=name,position=v,
            tolerance_above=tolerance,tolerance_below=tolerance,weight=1.) for name,v in zip(ARM,values)])]
        return q
    node.make_joint_motion_plan_request=motion
    node.completed=[];node.failures=[];node.connections=[]
    node.complete_grasp_cartesian_candidate=node.completed.append
    node.finish_failed=lambda reason:(node.failures.append(reason),setattr(node,'active',False))
    node.accept_open_reverse_connection=lambda *args:node.connections.append(args)
    return node,candidate,result,response,clock


@pytest.mark.parametrize('fault',('none','default','second','upright','source','rpc','diagnostic','fraction','stage'))
def test_only_first_tilted_typed_cartesian_failure_may_start(fault):
    node,candidate,result,_,_=fixture();event=node.private_prediction_events[0]
    if fault=='default':node.open_reverse_branch_policy='none'
    elif fault=='second':node.open_reverse_branch_search_count=1
    elif fault=='upright':candidate['grasp_pitch_offset_deg']=0.
    elif fault=='source':event['source_validation_errors']=['source changed']
    elif fault=='rpc':event['errors']=['service timed out']
    elif fault=='diagnostic':event['diagnostic_validation_errors']=['bad evidence']
    elif fault=='fraction':event['fraction']=float('nan')
    elif fault=='stage':event['source_acquisition_report']['failure_stage']='source'
    assert recovery.eligible(node,candidate,result) is (fault=='none')


def fake_client(node,response,mode_fail=None):
    calls=[]
    def call(actual,query,report,success,failure):
        assert actual is node
        calls.append(deepcopy(query));sequence=len(node.private_prediction_events)+1
        report['private_prediction_sequence']=sequence
        event=dict(sequence=sequence,mode=int(query.mode),phase=query.phase,source_phase=query.source_phase,executed=False,
            request=message_to_ordereddict(query),source_validation_errors=[],errors=[],fraction=1.,wall_time_s=.01,
            diagnostic_validation_errors=[],goal_clearance_validation_errors=[],source_acquisition_report=dict(valid=True,failure_stage=''))
        node.private_prediction_events.append(event)
        if query.mode==mode_fail:
            stage,message={0:('ik','private collision-aware IK failed'),1:('cartesian','private Cartesian path incomplete'),
                           2:('planning','private OMPL planning failed')}[query.mode]
            event.update(errors=[message],fraction=0.,source_acquisition_report=dict(valid=False,failure_stage=stage))
            failure('geometric rejection');return
        value=deepcopy(response);value.solution=deepcopy(query.start_state)
        value.solution.joint_state.position=HOME+list(query.start_state.joint_state.position[-2:])
        value.trajectory.joint_trajectory.joint_names=list(ARM)
        value.trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=HOME),JointTrajectoryPoint(positions=HOME)]
        success(value)
    return call,calls


def test_actual_private_search_never_executes_reverse_and_waits_for_forward_gates(monkeypatch):
    node,candidate,result,response,_=fixture();before=deepcopy(node.payload_contact_session.expected)
    call,calls=fake_client(node,response);monkeypatch.setattr(recovery,'call_prediction',call)
    assert recovery.try_start(node,candidate,result,lambda *args:.2)
    assert not node.failures,node.failures
    assert [q.mode for q in calls]==[0,1,2]
    assert all(q.phase=='READY_WORLD' and not q.start_state.attached_collision_objects for q in calls)
    assert list(calls[0].start_state.joint_state.position[-2:])==[.035,.035]
    assert list(calls[-1].start_state.joint_state.position)==HOME+[.04,.04]
    assert calls[-1].motion_plan_request.num_planning_attempts==1
    assert not node.completed and len(node.connections)==1
    assert node.open_reverse_branch_search.awaiting_forward
    assert node.payload_contact_session.expected==before
    assert node.open_reverse_branch_search_count==1
    assert sum(e['kind']=='start' for e in node.computation_budget.events)==1
    original=deepcopy(node.open_reverse_branch_audits[0]['original_rejection_check'])
    result.update(feasible=True,preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True)
    assert node.open_reverse_branch_search.forward_complete()
    assert node.completed==[result] and node.open_reverse_branch_search is None
    assert node.open_reverse_branch_audits[0]['selected_seed_index']==0
    assert node.open_reverse_branch_audits[0]['original_rejection_check']==original


@pytest.mark.parametrize('mode',(0,1,2))
def test_private_geometric_rejections_are_bounded_to_three_fixed_seeds(monkeypatch,mode):
    node,candidate,result,response,_=fixture();call,calls=fake_client(node,response,mode)
    monkeypatch.setattr(recovery,'call_prediction',call)
    assert recovery.try_start(node,candidate,result,lambda *args:.2)
    assert len(calls)==3*(mode+1) and len(node.open_reverse_branch_audits[0]['attempts'])==3
    assert node.completed==[result] and not result['feasible']
    assert node.open_reverse_branch_search is None
    assert not recovery.try_start(node,candidate,result,lambda *args:.2)


def test_budget_exhaustion_is_terminal_and_does_not_issue_a_query(monkeypatch):
    node,candidate,result,_,clock=fixture();clock[0]=51.
    monkeypatch.setattr(recovery,'call_prediction',lambda *args:pytest.fail('query after budget exhausted'))
    assert recovery.try_start(node,candidate,result,lambda *args:.2)
    assert len(node.failures)==1 and 'budget' in node.failures[0]
    assert not node.connections and not node.completed


@pytest.mark.parametrize('flag',('feasible','preclose_approach_valid','place_endpoint_valid','loaded_path_valid'))
def test_failed_forward_or_loaded_gate_cannot_be_promoted(monkeypatch,flag):
    node,candidate,result,response,_=fixture();call,_=fake_client(node,response)
    monkeypatch.setattr(recovery,'call_prediction',call)
    recovery.try_start(node,candidate,result,lambda *args:.2)
    result.update(feasible=True,preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True)
    result[flag]=False
    current=node.open_reverse_branch_search
    current.forward_complete()
    assert current.audit.get('success') is not True and not node.completed
    assert node.failures and len(current.audit['attempts'])==1


@pytest.mark.parametrize('fault',('none','wall','budget','source','diagnostics','extra_error','malformed_endpoint','phase','successful_reply'))
def test_only_exact_typed_private_geometry_can_retry(monkeypatch,fault):
    node,candidate,result,response,_=fixture();call,_=fake_client(node,response,mode_fail=0)
    def wrapped(n,q,report,success,failure):
        def reject(reason):
            event=n.private_prediction_events[-1]
            if fault=='wall':event['wall_time_s']=7.
            elif fault=='budget':event['source_acquisition_report']['failure_stage']='budget'
            elif fault=='source':event['source_validation_errors']=['changed']
            elif fault=='diagnostics':event['diagnostic_validation_errors']=['malformed']
            elif fault=='extra_error':event['errors'].append('bad endpoint')
            elif fault=='malformed_endpoint':event['errors']=['private prediction endpoint joint state is invalid']
            elif fault=='phase':event['request']['phase']='APPROACH_WORLD'
            elif fault=='successful_reply':event['source_acquisition_report']['valid']=True
            failure(reason)
        call(n,q,report,success,reject)
    monkeypatch.setattr(recovery,'call_prediction',wrapped)
    recovery.try_start(node,candidate,result,lambda *args:.2)
    if fault=='none':assert len(node.open_reverse_branch_audits[0]['attempts'])==3 and not node.failures
    else:assert len(node.open_reverse_branch_audits[0]['attempts'])==1 and len(node.failures)==1 and not node.completed


def test_actual_pipeline_complete_hook_does_not_append_a_pending_forward_attempt():
    result={};seen=[]
    active=NS(result=result,forward_complete=lambda:True)
    node=NS(open_reverse_branch_search=active,grasp_candidate_prevalidation_results=seen)
    method('complete_grasp_cartesian_candidate')(node,result)
    assert not seen


def test_disabled_readback_and_formal_capture_refusal(tmp_path):
    from panda_manipulation import resumable_experiment as flow
    import run_fixed_regression as reader
    assert recovery.readback_errors({})==[]
    assert recovery.readback_errors(dict(open_reverse_branch_policy='none',open_reverse_branch_search_count=1))
    for filename,value in (('result.json',{}),('experiment_config.json',dict(open_reverse_branch_policy=recovery.POLICY)),
                           ('source_manifest.json',{}),('cleanup.json',{})):
        flow.atomic(tmp_path/filename,value)
    grade=reader.grade_capture(tmp_path,'python','a'*40,{})
    assert not grade['passed'] and any('reverse seed diagnostic' in error for error in grade['errors'])


def test_helper_uses_private_predictor_only_and_pipeline_does_not_enable_it_by_default():
    tree=ast.parse(Path(recovery.__file__).read_text())
    methods={n.attr for n in ast.walk(tree) if isinstance(n,ast.Attribute)}
    assert not methods.intersection({'publish','send_goal_async','execute','create_client'})
    from panda_manipulation import pick_plan_pipeline
    assert "declare_parameter('open_reverse_branch_policy', 'none')" in Path(pick_plan_pipeline.__file__).read_text()


def completed_evidence(monkeypatch):
    node,candidate,result,response,clock=fixture();call,_=fake_client(node,response)
    monkeypatch.setattr(recovery,'call_prediction',call)
    recovery.try_start(node,candidate,result,lambda *args:.2)
    query=deepcopy(node.private_prediction_events[0]['request'])
    query['start_state']['joint_state']['position']=HOME+[.035,.035]
    query['waypoints']=[dict(position=candidate[k]['position'],orientation=candidate[k]['orientation'])
                        for k in ('pre_grasp_pose','grasp_pose')]
    sequence=len(node.private_prediction_events)+1
    node.private_prediction_events.append(dict(sequence=sequence,mode=1,phase='READY_WORLD',executed=False,
        fraction=1.,request=query,errors=[],source_validation_errors=[],source_acquisition_report=dict(valid=True)))
    check=dict(PRECLOSE,success=True,executed=False,fraction=1.,reason='unmasked complete approach',
        private_prediction_sequence=sequence,endpoint_joint_names=list(ARM+FINGERS),endpoint_joint_positions=HOME+[.035,.035],
        trajectory_end_names=list(ARM),trajectory_end_positions=HOME)
    result['preclose_approach_check']=check;result['preclose_approach_attempts'].append(check)
    result.update(feasible=True,preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True)
    node.open_reverse_branch_search.forward_complete()
    clock[0]=11.;node.computation_budget.finish(True)
    return dict(open_reverse_branch_policy=recovery.POLICY,open_reverse_branch_search_count=1,
        open_reverse_branch_audits=node.open_reverse_branch_audits,private_prediction_events=node.private_prediction_events,
        grasp_candidate_prevalidation_results=node.completed,computation_budget=node.computation_budget.snapshot(),
        grasp_candidate_prevalidation_min_joint_limit_margin=.01)


def test_successful_readback_preserves_original_rejection_and_new_forward_check(monkeypatch):
    task=completed_evidence(monkeypatch)
    task['open_reverse_branch_audits'][0]['attempts'][0]['forward']['loaded_path_checks']=[
        dict(stage='transfer',success=True),dict(stage='home',success=True)]
    assert recovery.readback_errors(task)==[]
    row=task['grasp_candidate_prevalidation_results'][0]
    assert [c['success'] for c in row['preclose_approach_attempts']]==[False,True]


@pytest.mark.parametrize('enabled',[False,True])
def test_nested_loaded_rejection_replay_receives_pre_place_first_flag(monkeypatch,enabled):
    from panda_manipulation import private_loaded_reverse
    task=completed_evidence(monkeypatch)
    task['use_pre_place_first_ik_seed']=enabled
    audit=task['open_reverse_branch_audits'][0];audit['success']=False
    forward=audit['attempts'][0]['forward']
    forward.update(feasible=False,loaded_path_valid=False,
                   loaded_path_checks=[dict(stage='private_reverse_place_branch',success=False)])
    observed=[]
    def check(node,report,candidate):
        observed.append(node.use_pre_place_first_ik_seed)
        return node.use_pre_place_first_ik_seed is enabled
    monkeypatch.setattr(private_loaded_reverse,'nominal_branch_geometric_rejection',check)
    assert recovery.readback_errors(task)==[]
    assert observed==[enabled]


@pytest.mark.parametrize('fault',('scope','budget','count','reverse_fraction','executed','opening','candidate','forward','history','margin'))
def test_independent_reverse_readback_rejects_unbound_or_promoted_paths(monkeypatch,fault):
    task=completed_evidence(monkeypatch);audit=task['open_reverse_branch_audits'][0]
    attempt=audit['attempts'][0];events=task['private_prediction_events']
    if fault=='scope':events[2]['request']['phase']='APPROACH_WORLD'
    elif fault=='budget':attempt['remaining_original_budget_s']=39.
    elif fault=='count':task['open_reverse_branch_search_count']=2
    elif fault=='reverse_fraction':events[2]['fraction']=.99
    elif fault=='executed':events[3]['executed']=True
    elif fault=='opening':events[1]['request']['start_state']['joint_state']['position'][-1]=.04
    elif fault=='candidate':audit['candidate']['pre_grasp_pose']['position']['z']+=.01
    elif fault=='forward':attempt['forward']['loaded_path_valid']=False
    elif fault=='history':task['grasp_candidate_prevalidation_results'][0]['preclose_approach_attempts'].pop(0)
    else:attempt['reverse']['joint_positions'][0][3]=0.
    assert recovery.readback_errors(task)


def test_actual_failed_preclose_callback_reaches_opt_in_search_without_completing_candidate(monkeypatch):
    from panda_manipulation import payload_prediction,pick_plan_pipeline
    node,request,_=setup();node.open_reverse_branch_policy=recovery.POLICY
    candidate=dict(candidate_id='fixture',grasp_pose=Pose(),pre_grasp_pose=Pose())
    provisional={};completed=[];started=[]
    node.grasp_candidate_cartesian_prevalidation_index=0
    node.grasp_candidate_cartesian_prevalidation=[(0.,candidate,provisional,request.start_state)]
    node.cartesian_retry_max_step=.005;node.to_pose=lambda p:p
    node.make_cartesian_request=lambda *args,**kwargs:GetCartesianPath.Request()
    node.complete_grasp_cartesian_candidate=completed.append
    def private(n,q,report,success,failure):
        report['private_prediction_sequence']=1;failure('private Cartesian path incomplete')
    monkeypatch.setattr(payload_prediction,'call_prediction',private)
    monkeypatch.setattr(recovery,'try_start',lambda *args:(started.append(args),True)[1])
    method('prevalidate_next_grasp_cartesian_candidate',normalized_joint_limit_margin=pick_plan_pipeline.normalized_joint_limit_margin)(node)
    assert len(started)==1 and not completed
    assert provisional['preclose_approach_attempts'][0]['success'] is False
    assert provisional['preclose_approach_check']['reason']=='private Cartesian path incomplete'


def test_new_source_probe_keeps_exact_one_center_barrier_python_task():
    from panda_manipulation import open_reverse_probe as protocol
    import capture_controlled_rgbd_snapshot as source
    frozen=protocol.plan('a'*40,'1'*32)
    assert len(frozen['body']['sources'])==len(frozen['body']['tasks'])==1
    assert frozen['body']['sources'][0]['scenario']=='center_tall_barrier'
    assert frozen['body']['tasks'][0]['backend']=='python'
    scene=frozen['body']['sources'][0]['scene_id']
    binding=source.planned_source_binding(frozen,scene,'a'*40)
    assert binding['planning_policy']==recovery.POLICY and binding['qualification_input_allowed'] is False
    corrupt=deepcopy(frozen);corrupt['body']['planning_policy']='none'
    with pytest.raises(ValueError):protocol.source_capture_binding(corrupt,scene)
