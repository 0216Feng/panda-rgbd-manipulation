from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from moveit_msgs.msg import MotionPlanRequest
from panda_manipulation.shared_numeric_limits import POLICY,SPEC,recovery_limit,record_python_call,readback_errors
from panda_manipulation.computation_budget import ComputationBudget

ROOT=Path(__file__).resolve().parents[3]


def fixture(native=False):
    now=[8.];budget=ComputationBudget(lambda:now[0]);budget.start()
    now[0]=10.;budget.admit('/move_action')
    node=NS(numeric_limits_policy=POLICY,numeric_planning_calls=[])
    request=MotionPlanRequest();request.group_name='panda_arm';request.planner_id='RRTConnectkConfigDefault'
    request.num_planning_attempts=1;request.allowed_planning_time=5.;request.max_velocity_scaling_factor=.15;request.max_acceleration_scaling_factor=.15
    record_python_call(node,request,budget,context='nominal' if native else 'arm_move_group')
    now[0]=20.;budget.finish(True)
    result=dict(numeric_limits_policy=POLICY,numeric_limits_contract=deepcopy(SPEC),grasp_probe_max_retries=1,
        payload_recovery_attempts=[],native_recovery_attempt=0,native_recovery_maximum_attempts=1,
        computation_budget=budget.snapshot(),planner_id=request.planner_id,
        numeric_planning_calls=node.numeric_planning_calls,planning_attempts=1,allowed_planning_time=5.,
        move_action_name='/move_action',private_prediction_events=[])
    return node,request,result,dict(numeric_limits_policy=POLICY,timeout_s=240.)


@pytest.mark.parametrize('native',[False,True])
def test_effective_limits_are_bound_to_recorded_calls_and_outer_coordinator(native):
    _,_,result,config=fixture(native)
    assert not readback_errors(result,config,native)


@pytest.mark.parametrize('damage',['attempts','timeout','scale','retry','outer','record','remaining','nan','contract','dispatch'])
def test_configuration_only_or_out_of_contract_calls_fail(damage):
    _,_,result,config=fixture();call=result['numeric_planning_calls'][0]
    if damage=='attempts':call['planning_attempts']=20
    elif damage=='timeout':call['effective_timeout_s']=8.
    elif damage=='scale':call['velocity_scaling']=.1
    elif damage=='retry':result['grasp_probe_max_retries']=2
    elif damage=='outer':config['timeout_s']=300.
    elif damage=='record':result['numeric_planning_calls']=[]
    elif damage=='remaining':call['remaining_before_s']=4.
    elif damage=='nan':call['monotonic_s']=float('nan')
    elif damage=='contract':result['numeric_limits_contract']['planning_attempts']=True
    else:result['computation_budget']['events']=[]
    assert readback_errors(result,config)


def test_private_plan_request_has_its_own_actual_evidence_and_sequence():
    node,request,result,config=fixture()
    request.allowed_planning_time=4.
    record_python_call(node,request,NS(consumed=3.,last=11.),'private_prediction',7)
    result['private_prediction_events']=[dict(mode=2,sequence=7,request=dict(motion_plan_request=dict(
        num_planning_attempts=1,allowed_planning_time=4.)))]
    assert not readback_errors(result,config)
    result['private_prediction_events'][0]['request']['motion_plan_request']['allowed_planning_time']=5.
    assert readback_errors(result,config)


def test_probe_evidence_requires_ordered_complete_inventory_on_success():
    from panda_manipulation.shared_numeric_limits import PREGRASP_PROBE_POLICY,pregrasp_readback_errors
    from panda_manipulation.shared_grasp_candidates import object_frame_candidates
    from panda_manipulation.execution_profiles import readback_errors as cohort_errors
    calls=[dict(context='arm_move_group',effective_timeout_s=1.,
                pregrasp_probe=dict(round=1,candidate_id=row[0])) for row in object_frame_candidates()]
    result=dict(pregrasp_probe_policy=PREGRASP_PROBE_POLICY,numeric_planning_calls=calls,final_state='SUCCESS')
    assert not pregrasp_readback_errors(result,PREGRASP_PROBE_POLICY)
    assert pregrasp_readback_errors(result,'none')
    assert cohort_errors({},result,'python')
    calls.pop()
    assert pregrasp_readback_errors(result,PREGRASP_PROBE_POLICY)
    result['final_state']='FAILED'
    assert not pregrasp_readback_errors(result,PREGRASP_PROBE_POLICY)
    calls[0]['effective_timeout_s']=1.1
    assert pregrasp_readback_errors(result,PREGRASP_PROBE_POLICY)


@pytest.mark.parametrize('damage',['balance','before','after','controller','planner','context'])
def test_call_evidence_replays_original_budget_lifetime(damage):
    _,_,result,config=fixture(native=True);call=result['numeric_planning_calls'][0]
    if damage=='balance':call['remaining_before_s']=37.
    elif damage=='before':call['monotonic_s']=7.
    elif damage=='after':call['monotonic_s']=20.
    elif damage=='planner':call['planner_id']='other'
    elif damage=='context':call['context']='unknown'
    else:
        now=[8.];budget=ComputationBudget(lambda:now[0]);budget.start()
        now[0]=9.;budget.pause_controller('/controller')
        now[0]=11.;budget.resume_controller('/controller',True)
        now[0]=20.;budget.finish(True);result['computation_budget']=budget.snapshot()
    assert readback_errors(result,config,native=True)


@pytest.mark.parametrize('field,value',[('group_name','hand'),('num_planning_attempts',2),
    ('allowed_planning_time',8.),('max_velocity_scaling_factor',.1),('max_acceleration_scaling_factor',.2)])
def test_recording_rejects_actual_request_drift(field,value):
    node,request,_,_=fixture();setattr(request,field,value)
    with pytest.raises(ValueError):record_python_call(node,request,NS(consumed=0.,last=1.))


def test_legacy_recovery_envelope_remains_two_but_explicit_profile_caps_one():
    assert recovery_limit('none',2)==2 and recovery_limit(POLICY,2)==1
    with pytest.raises(ValueError):recovery_limit('other',2)
    source=(ROOT/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    assert 'len(self.payload_recovery_attempts) >= self.effective_recovery_attempt_limit' in source
    from panda_manipulation.shared_recovery import SPEC as legacy
    assert legacy['maximum_attempts']==2


def test_all_native_sampling_instances_and_connections_are_explicitly_bounded():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert 'make_sampling_planner("calibrated_suffix")' in source
    assert 'make_sampling_planner(native_recovery_attempt_' in source
    for name in ('connect_pick','transfer','return_home'):
        assert f'{name}->setTimeout(numeric_limits_policy_=="none" ? 10. : 5.)' in source
    reset=source.split('void reset_recovery_attempt(',1)[1].split('void execute_native_recovery',1)[0]
    assert 'numeric_planning_calls_' not in reset


def test_default_launch_and_python_runner_keep_old_limits_outside_profile():
    for name in ('gazebo_pick','mtc_plan_smoke','mtc_gazebo_execution'):
        text=(ROOT/f'src/panda_manipulation/launch/{name}.launch.py').read_text()
        assert "DeclareLaunchArgument('numeric_limits_policy',default_value='none'" in text
    text=(ROOT/'scripts/run_shared_hand_python_smoke.py').read_text()
    assert "parser.add_argument('--timeout-s',type=float,default=300.)" in text
    assert 'physics.run_trial(1, args.timeout_s' in text


@pytest.mark.parametrize('policy',['none',POLICY])
@pytest.mark.parametrize('route',['pose','reverse_joint','joint_replay','direct'])
@pytest.mark.parametrize('contacts',['legacy','shared_payload_contacts_v1'])
@pytest.mark.parametrize('orientation',[.02,.35])
def test_actual_placement_fallback_preserves_shared_planning_limits_and_legacy_transfer_speed(policy,route,contacts,orientation):
    from typing import List,Optional
    from types import MethodType
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import RobotState,Constraints,JointConstraint,PlanningOptions
    from rclpy.task import Future
    from test_placement_precheck import method
    from test_computation_budget import Node,budget_fixture
    from panda_manipulation.computation_budget import ClientProxy
    budget,_=budget_fixture();node=Node(budget)
    node.numeric_limits_policy=policy;node.numeric_planning_calls=[]
    node.payload_contact_policy=contacts;node.pre_grasp_orientation_tolerance=orientation
    node.planner_ids=['RRTConnectkConfigDefault'];node.group_name='panda_arm';node.planning_pipeline_id='ompl'
    node.planning_attempts=1;node.allowed_planning_time=5.;node.ompl_velocity_scaling_factor=.15
    node.payload_transfer_velocity_scaling_factor=.03
    node.current_start_state=RobotState();node.measured_robot_state=lambda:node.current_start_state
    node.pre_place_joint_replay_positions=[.1]*7 if route=='joint_replay' else []
    node.pre_place_joint_replay_tolerance_rad=.002
    node.pre_place_candidate_attempt_count=1;node.pre_place_candidate_attempts=4
    node.pre_place_goal_requests=[]
    node.direct_place_goal_requests=[]
    node.direct_place_candidate_attempt_count=0;node.direct_place_candidate_attempts=1
    node.candidate=dict(place_pose={},pre_place_pose={})
    node.to_pose_stamped=lambda pose:PoseStamped()
    pose_tolerances=[]
    node.make_pose_constraint=lambda target,constrain,tolerance:(pose_tolerances.append(tolerance) or Constraints())
    symbols=dict(MotionPlanRequest=MotionPlanRequest,PoseStamped=PoseStamped,Optional=Optional,List=List,
        deepcopy=deepcopy,
        RobotState=RobotState,Constraints=Constraints,JointConstraint=JointConstraint,
        PANDA_ARM_JOINTS=[f'panda_joint{i}' for i in range(1,8)],MoveGroup=MoveGroup)
    for name in ('make_motion_plan_request','make_joint_motion_plan_request'):
        setattr(node,name,MethodType(method(name,**symbols),node))
    node.make_planning_options=lambda:PlanningOptions(plan_only=True)
    node.get_logger=lambda:NS(info=lambda *args:None,warn=lambda *args:None)
    callbacks=[];sent=[];raw=Future()
    node.on_pre_place_candidate_goal=callbacks.append;node.on_direct_place_candidate_goal=callbacks.append
    node.move_client=ClientProxy(NS(send_goal_async=lambda goal:sent.append(goal) or raw),node,'/move_action','planning')
    if route=='direct':method('plan_direct_place_candidate',**symbols)(node)
    else:method('submit_pre_place_candidate',**symbols)(node,{},[.2]*7 if route=='reverse_joint' else None)
    assert not node.failures and len(sent)==1 and sent[0].planning_options.plan_only
    request=sent[0].request
    assert request.max_velocity_scaling_factor==request.max_acceleration_scaling_factor==(.03 if policy=='none' else .15)
    assert request.allowed_planning_time==5. and request.num_planning_attempts==1
    assert node.payload_transfer_velocity_scaling_factor==.03
    assert len(node.numeric_planning_calls)==(0 if policy=='none' else 1)
    if route=='pose':assert pose_tolerances==[min(.04,orientation) if contacts!='legacy' else None]
    elif route=='direct':assert pose_tolerances==[None]
    else:assert not pose_tolerances
    if route!='direct':
        assert len(node.pre_place_goal_requests)==1 and node.pre_place_goal_requests[0]['executed'] is False
        recorded=node.pre_place_goal_requests[0]['request']
        assert recorded['max_velocity_scaling_factor']==request.max_velocity_scaling_factor
        assert recorded['allowed_planning_time']==5. and recorded['num_planning_attempts']==1
