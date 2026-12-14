from copy import deepcopy
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from panda_manipulation.arm_stop_feedback import ArmStopFeedback,PROBE_SPEC,REASON,measured_arm_motion,probe_errors,stop_errors
from panda_manipulation.arm_action_deadlines import POLICY,SPEC
from panda_manipulation.computation_budget import POLICY as BUDGET_POLICY,ComputationBudget
from panda_manipulation.shared_numeric_limits import POLICY as NUMERIC_POLICY,SPEC as NUMERIC_SPEC,record_python_call
from panda_manipulation.shared_arm_timing import POLICY as TIMING_POLICY,response_timing_report,python_command_errors,python_readback_errors
from panda_manipulation.payload_contact_session import scene_snapshot
from test_shared_arm_timing import fixture as timing_fixture
from test_payload_prediction import fixture as prediction_fixture
from test_arm_action_deadlines import fixture as action_fixture,complete
from test_hand_cancellation import acknowledge
from test_shared_numeric_limits import fixture as numeric_fixture
from test_home_feedback import HOME
from panda_manipulation.home_feedback import JOINT_NAMES
from test_shared_hand_execution import evidence as hand_evidence


def message(delta=.02,stamp_ns=1500000000):
    positions=HOME+[.035,.035];positions[0]+=delta
    return NS(name=JOINT_NAMES[:],position=positions,velocity=[0.]*9,
        header=NS(stamp=NS(sec=stamp_ns//1000000000,nanosec=stamp_ns%1000000000)))


def pipeline():
    now=[90.];budget=ComputationBudget(lambda:now[0]);budget.start();now[0]=95.;budget.admit('/move_action')
    node,request,base,config=numeric_fixture();node.numeric_planning_calls=[];record_python_call(node,request,budget)
    f=action_fixture();f.watch.record['stage']='ompl_to_pre_grasp'
    start=dict(joint_names=JOINT_NAMES[:],positions=HOME+[.035,.035],velocities=[0.]*9,stamp_ns=1000000000,
        header_age_s=.01,receipt_age_s=.01)
    f.watch.record['probe_start']=start
    now[0]=96.;budget.pause_controller('/hand');now[0]=99.8;budget.resume_controller('/hand',True)
    now[0]=100.001;budget.pause_controller('/execute_trajectory')
    f.now[0]=100.01;f.accepted.resolve(f.handle)
    f.watch.motion_probe=lambda:measured_arm_motion(message(),1.51,.01,start['positions'])
    f.now[0]=100.5;f.watch.tick();acknowledge(f.ack,f.handle.goal_id)
    now[0]=100.6;budget.resume_controller('/execute_trajectory',True)
    f.now[0]=100.61;complete(f.result,5,-7);now[0]=101.;budget.finish(False)
    _,response=timing_fixture('READY_WORLD');_,_,prediction=prediction_fixture('READY_WORLD');scene=scene_snapshot(prediction.predicted_scope)
    timing=dict(sequence=1,step='ompl_to_pre_grasp',phase='READY_WORLD',errors=[],executed=False,controller_commanded=True,
        wall_time_s=.01,validated_samples=30,timing=response_timing_report(response),source_expected=scene,source_observed=deepcopy(scene),
        input_trajectory_sha256='a'*64,retimed_trajectory_sha256='b'*64,execution_trajectory_sha256='b'*64)
    base.update(final_state='FAILED',arm_action_deadline_policy=POLICY,arm_action_deadline_contract=SPEC,
        arm_motion_cancel_probe=True,arm_motion_cancel_probe_contract=PROBE_SPEC,
        failure_reason='ompl_to_pre_grasp: '+REASON,execute_trajectories=True,visualize_only_execution=False,
        execute_trajectory_action_name='/execute_trajectory',arm_action_deadline_events=[f.watch.record],
        arm_timing_policy=TIMING_POLICY,arm_timing_events=[timing],
        numeric_planning_calls=node.numeric_planning_calls,computation_budget=budget.snapshot(),
        computation_budget_policy=BUDGET_POLICY,
        steps=[dict(step='ompl_to_pre_grasp',success=False,reason=REASON)])
    hand=hand_evidence();base.update(gripper_execution_policy=hand['gripper_execution_policy'],shared_hand_execution_contract=hand['shared_hand_execution_contract'],
        gripper_action_name='/hand',gripper_command_history=hand['gripper_command_history'][:1],gripper_execution_results=hand['gripper_execution_results'][:1])
    base['gripper_execution_results'][0]['completed_monotonic_s']=99.9
    return base


def observed():
    audit=ArmStopFeedback();audit.on_result(pipeline(),10.)
    for i in range(6):
        stamp=2000000000+i*150000000;audit.on_joint(message(.025,stamp),10.+.15*i,stamp*1e-9+.01)
    return audit


def test_actual_arm_motion_and_independent_stop_do_not_promote_task_failure():
    data=pipeline();assert not probe_errors(data)
    report=observed().result(11.);assert not stop_errors(report) and report['final_state']=='SUCCESS'
    assert report['pipeline_state']=='FAILED' and report['execution_modified'] is False
    json.dumps(report,allow_nan=False)


@pytest.mark.parametrize('fault',[None,'future_inside','stale_inside','early','late','forge_entry','forge_clock'])
def test_clock_entry_waits_for_a_new_sample_and_a_full_bounded_observation(fault):
    observer=ArmStopFeedback(require_clock_entry=True)
    observer.on_result(pipeline(),10.)
    observer.on_joint_clock(message(.025,2_000_000_000),10.04,1_950_000_000)
    observer.on_joint_clock(message(.025,2_000_000_000),10.06,2_010_000_000)
    assert not observer.samples and len(observer.clock_entry)==1
    for i in range(7):
        stamp=2_020_000_000+i*140_000_000
        delta=-1 if i==3 and fault=='future_inside' else 500_000_001 if i==3 and fault=='stale_inside' else 0
        observer.on_joint_clock(message(.025,stamp),10.10+i*.14,stamp+delta)
    assert not observer.ready(11.0)
    assert observer.ready(11.12)
    report=observer.result(11.0 if fault=='early' else 12.01 if fault=='late' else 11.12)
    if fault=='forge_entry':report['clock_entry']['discarded'][0]['stamp_ns']=2_020_000_000
    if fault=='forge_clock':report['samples'][1]['ros_now_ns']-=1
    assert bool(stop_errors(report))==bool(fault)


@pytest.mark.parametrize('damage',['unmoved','stale','receipt','missing','duplicate','nan','velocity','boolean'])
def test_trigger_rejects_unmoved_stale_or_malformed_feedback(damage):
    m=message();now=1.51;age=.01
    if damage=='unmoved':m.position[0]=HOME[0]+.009
    elif damage=='stale':now=2.01
    elif damage=='receipt':age=.51
    elif damage=='missing':m.name.pop()
    elif damage=='duplicate':m.name[-1]=m.name[0]
    elif damage=='nan':m.position[0]=float('nan')
    elif damage=='velocity':m.velocity[0]=float('inf')
    else:m.position[0]=True
    with pytest.raises(ValueError):measured_arm_motion(m,now,age,HOME+[.04,.04])


@pytest.mark.parametrize('damage',['policy','reason','success','uuid','unconfirmed','continued','hand','trigger','start',
    'unaudited','trajectory','budget_reset','controller_pair','timeline','budget_success','old_stamp','budget_policy'])
def test_probe_fails_closed_on_unowned_motion_or_incomplete_source_and_stop_proof(damage):
    data=pipeline();event=data['arm_action_deadline_events'][0]
    if damage=='policy':data['arm_action_deadline_policy']='none'
    elif damage=='reason':data['failure_reason']='different failure'
    elif damage=='success':data['final_state']='SUCCESS'
    elif damage=='uuid':event['cancellation']['ack_goal_uuids']=[[0]*16]
    elif damage=='unconfirmed':event['stop_unconfirmed']=True
    elif damage=='continued':data['steps'].append(dict(step='cartesian_lift',success=True))
    elif damage=='hand':data['gripper_command_history'].append({})
    elif damage=='trigger':event['motion_probe']['displacement_rad']=[.001]*7
    elif damage=='start':event['probe_start']['velocities'][0]=.1
    elif damage=='unaudited':data['arm_timing_events'][0]['validated_samples']=0
    elif damage=='trajectory':data['arm_timing_events'][0]['execution_trajectory_sha256']='c'*64
    elif damage=='budget_reset':data['computation_budget']['events'][1]['kind']='start'
    elif damage=='controller_pair':data['computation_budget']['events'][3]['label']='different'
    elif damage=='timeline':event['cancel_requested_monotonic_s']=102.
    elif damage=='budget_success':data['computation_budget']['events'][-1]['kind']='finish_success'
    elif damage=='budget_policy':data['computation_budget_policy']='none'
    else:event['motion_probe']['stamp_ns']=event['probe_start']['stamp_ns']
    assert probe_errors(data)


@pytest.mark.parametrize('damage',['window','stale','header','arm_speed','finger_speed','arm_drift','finger_drift','no_motion',
    'stamp','order','gap','missing','threshold','nan'])
def test_stationarity_thresholds_and_actual_arm_displacement_are_independent(damage):
    report=observed().result(11.)
    if damage=='window':report['elapsed_s']=2.01
    elif damage=='stale':report['latest_receipt_age_s']=.51
    elif damage=='header':report['samples'][-1]['header_age_s']=.51
    elif damage=='arm_speed':report['samples'][-1]['velocities'][0]=.0201
    elif damage=='finger_speed':report['samples'][-1]['velocities'][-1]=.00201
    elif damage=='arm_drift':report['samples'][-1]['positions'][0]+=.0011
    elif damage=='finger_drift':report['samples'][-1]['positions'][-1]+=.00011
    elif damage=='no_motion':report['command_start_positions']=report['samples'][-1]['positions'][:]
    elif damage=='stamp':report['samples'][-1]['stamp_ns']=report['samples'][-2]['stamp_ns']
    elif damage=='order':report['samples'].reverse()
    elif damage=='gap':report['samples']=[report['samples'][0],report['samples'][1],report['samples'][-1]]
    elif damage=='missing':report['samples']=[]
    elif damage=='threshold':report['window_s']=True
    else:report['samples'][-1]['positions'][0]=float('nan')
    assert stop_errors(report)


def test_canceled_command_audit_does_not_invent_successful_execution():
    data=pipeline();assert not python_command_errors(data['arm_timing_events'][0])
    assert python_readback_errors(data)


def test_probe_callback_is_measured_motion_not_elapsed_delay():
    f=action_fixture();f.accepted.resolve(f.handle)
    def unmoved():raise ValueError('arm unmoved')
    f.watch.motion_probe=unmoved;f.now[0]=100.5;f.watch.tick();assert not f.canceled
    f.now[0]=102.;f.watch.tick();assert len(f.canceled)==1
    acknowledge(f.ack,f.handle.goal_id);complete(f.result,5,-7)
    assert f.failures==['arm cancellation motion trigger not observed: arm unmoved'] and not f.success


def test_probe_cannot_pass_when_action_completes_before_motion_trigger():
    f=action_fixture();f.accepted.resolve(f.handle)
    def unmoved():raise ValueError('arm unmoved')
    f.watch.motion_probe=unmoved;complete(f.result)
    assert f.failures==['arm probe goal completed before measured trigger'] and not f.success


def test_observer_has_no_motion_or_planning_scene_write_api():
    source=(Path(__file__).resolve().parents[1]/'panda_manipulation/arm_stop_feedback.py').read_text()
    assert 'ActionClient' not in source and 'create_client' not in source and 'ApplyPlanningScene' not in source


def runner():
    path=Path(__file__).resolve().parents[3]/'scripts/run_arm_motion_cancel_smoke.py'
    spec=importlib.util.spec_from_file_location('arm_cancel_runner_test',path);module=importlib.util.module_from_spec(spec)
    import sys
    sys.path.insert(0,str(path.parent));spec.loader.exec_module(module);return module


def test_capture_binds_failed_task_physics_and_independent_goal_uuid():
    module=runner();data=pipeline();report=observed().result(11.)
    row=dict(final_state='FAILED',pipeline_state='FAILED',reason='pick pipeline failed: ompl_to_pre_grasp: '+REASON,
             lifecycle=dict(strict_shutdown_verified=True))
    config=dict(numeric_limits_policy=NUMERIC_POLICY,timeout_s=240.)
    assert not module.verify_capture(data,report,row,config)
    report['cancellation_goal_uuid']=[0]*16
    assert module.verify_capture(data,report,row,config)


def test_initial_hand_prefix_is_checked_without_pretending_full_hand_task_completed():
    from panda_manipulation.shared_hand_execution import readback_errors
    data=pipeline()
    assert not readback_errors(data,scope='initial_open') and readback_errors(data)
    data['gripper_execution_results'][0]['action_status']=6
    assert probe_errors(data)


def test_verified_initial_hand_must_finish_before_arm_send():
    data=pipeline();data['gripper_execution_results'][0]['completed_monotonic_s']=101.
    assert probe_errors(data)


def test_initial_open_scope_cannot_skip_waveform_verification_via_legacy_policy():
    data=pipeline();data['gripper_execution_policy']='legacy'
    assert probe_errors(data)


def test_actual_pipeline_probe_records_measured_start_then_cancels_without_continuing():
    from test_virtual_gripper_state import method
    from panda_manipulation.shared_hand_execution import measured_feedback
    f=action_fixture();outcomes=[]
    node=NS(arm_motion_cancel_probe=True,arm_motion_cancel_probe_used=False,
        arm_action_deadline_events=[],arm_action_deferred_result=None,
        latest_joint_state=message(0.,1000000000),latest_joint_state_received_monotonic_s=99.99,
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=1010000000)),
        execute_client=NS(send_goal_async=lambda goal:f.accepted),execute_trajectory_action_name='/execute_trajectory',
        create_timer=lambda *args,**kwargs:NS(cancel=lambda:None),destroy_timer=lambda timer:None,
        on_execute_result=lambda *args:outcomes.append('continued'),record_step=lambda *args:None,
        publish_result=lambda *args:outcomes.append(args),finish_failed=outcomes.append)
    function=method('execute_arm_with_deadline');function.__globals__.update(shared_hand_feedback=measured_feedback,
        time=NS(monotonic=lambda:100.),Clock=lambda **kwargs:NS(),ClockType=NS(STEADY_TIME=1))
    function(node,NS(),'ompl_to_pre_grasp','pre_grasp_pose','planned',lambda:None,None,NS())
    f.accepted.resolve(f.handle)
    node.latest_joint_state=message();node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=1510000000))
    node.arm_action_operation.tick();acknowledge(f.ack,f.handle.goal_id);complete(f.result,5,-7)
    assert outcomes==['ompl_to_pre_grasp: '+REASON]
    assert node.arm_action_deadline_events[0]['probe_start']['positions']==HOME+[.035,.035]
    assert node.arm_action_operation.finished and node.arm_action_operation.record['cancellation']['verified']
