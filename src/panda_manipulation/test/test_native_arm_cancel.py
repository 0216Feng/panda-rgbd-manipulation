"""Synthetic native raw-prefix fixtures; not physical trial evidence."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from panda_manipulation.native_arm_cancel import NativeArmStopObserver,REASON,probe_errors,capture_errors
from panda_manipulation.arm_stop_feedback import PROBE_SPEC
from panda_manipulation.arm_action_deadlines import CANCEL_POLICY
from panda_manipulation.computation_budget import POLICY,ComputationBudget
from panda_manipulation.shared_arm_timing import POLICY as TIMING_POLICY
from test_native_hand_cancel import native as hand_fixture
from test_home_feedback import HOME
from panda_manipulation.home_feedback import JOINT_NAMES
from test_controlled_target_snapshot import snapshot


def native():
    data=hand_fixture();audit,command,hand_result=data['execution_events'][2:]
    hand_result.update(action_status=4,error_code=0,success=True)
    positions=HOME+[.035,.035]
    endpoint=dict(event='measured_endpoint',stage='open gripper',positions=positions[:],velocities=[0.]*9,header_age_s=.01,receipt_age_s=.01)
    timing=dict(event='shared_arm_timing',stage='move to pick',phase='READY_WORLD',velocity=.1,acceleration=.1,
        path_tolerance=.00001,resample_dt=.02,min_angle=.000001,timed_waypoints=2,duration_s=2.,raw_start_velocities=[0.]*7,raw_end_velocities=[0.]*7)
    arm=dict(event='controller_command',stage='move to pick',joint_names=JOINT_NAMES[:7],measured_positions=positions[:],
        points=[dict(positions=HOME[:],velocities=[0.]*7,time_from_start_s=0.),dict(positions=HOME[:],velocities=[0.]*7,time_from_start_s=2.)])
    terminal=dict(event='arm_controller_result',stage='move to pick',action_status=5,error_code=-7,success=False,action_failure_promoted=False)
    record=data['controller_cancellations'][0];record.update(policy=CANCEL_POLICY,stage='move to pick',action_name='/execute_trajectory',
        original_reason=REASON,terminal_status=5,terminal_error_code=-7)
    now=[90.];budget=ComputationBudget(lambda:now[0]);budget.start()
    now[0]=95.;budget.pause_controller('/panda_hand_controller/follow_joint_trajectory');now[0]=97.;budget.resume_controller('/panda_hand_controller/follow_joint_trajectory',True)
    now[0]=100.;budget.pause_controller('/execute_trajectory');now[0]=100.6;budget.resume_controller('/execute_trajectory',False)
    now[0]=101.;budget.finish(False)
    moved=positions[:];moved[0]+=.02
    data.update(native_arm_cancel_probe=True,native_hand_cancel_probe=False,native_arm_cancel_probe_contract=PROBE_SPEC,
        detected_center_verified=False,controlled_live_guard_verified=True,target_effective_source='controlled_rgbd_control_snapshot',
        controlled_target_snapshot=snapshot(),target_position_input=[.52,0.,.04],
        controlled_live_guard=dict(frame_id='panda_link0',stamp_ns=20000000000,position=dict(x=.52,y=0.,z=.04),
            header_age_s=.01,receipt_age_s=.01,drift_m=0.,publication_rewritten=False,input_is_fresh_detection=False),
        execution_stage='move to pick',executed_stage_names=['open gripper'],execution_validated_arm_stages=1,execution_validated_samples=30,
        current_task_audit_passed=True,trajectory_validation_passed=False,payload_contact_phase='READY_WORLD',native_recovery_attempt=0,
        reason=REASON,failure_reason=REASON,arm_timing_policy=TIMING_POLICY,execution_retiming=TIMING_POLICY,
        native_arm_probe_start=dict(positions=positions,velocities=[0.]*9,stamp_ns=1000000000,header_age_s=.01,receipt_age_s=.01),
        native_arm_probe_trigger=dict(positions=moved,velocities=[0.]*9,stamp_ns=1500000000,header_age_s=.01,receipt_age_s=.01,
            displacement_rad=[abs(moved[i]-positions[i]) for i in range(7)],elapsed_s=.5),
        native_arm_probe_times=dict(sent_s=100.001,accepted_s=100.01,cancel_s=100.5,completed_s=100.55),
        computation_budget_policy=POLICY,computation_budget=budget.snapshot(),
        execution_events=[dict(event='controllers_active_verified'),audit,command,hand_result,endpoint,
            dict(event='motion_completed',stage='open gripper'),timing,arm,terminal])
    return data


def observed(data=None):
    observer=NativeArmStopObserver();observer.on_result(native() if data is None else data,10.)
    for i in range(6):
        stamp=2000000000+i*150000000;p=HOME+[.035,.035];p[0]+=.025
        message=NS(name=JOINT_NAMES[:],position=p,velocity=[0.]*9,header=NS(stamp=NS(sec=stamp//1000000000,nanosec=stamp%1000000000)))
        observer.on_joint(message,10.+.15*i,stamp*1e-9+.01)
    return observer


def physical():return dict(final_state='FAILED',pipeline_state='FAILED',reason='pick pipeline failed: '+REASON)


def test_raw_native_prefix_stop_keeps_task_failure_and_does_not_invent_python_events():
    data=native();report=observed(data).tick(11.)
    assert not probe_errors(data) and not capture_errors(data,report,physical())
    assert report['final_state']=='SUCCESS' and data['final_state']=='FAILED'
    assert data['trajectory_validation_passed'] is False and 'gripper_command_history' not in data
    json.dumps(report,allow_nan=False)


@pytest.mark.parametrize('damage',['uuid','ack','terminal','promotion','continued','missing_trigger','start','stamp',
    'movement','clock','policy','wait','completion','audit','hand','trajectory','controller_count',
    'fresh_claim','guard','snapshot','drift'])
def test_native_arm_stop_rejects_unowned_unobserved_or_continued_motion(damage):
    data=native();record=data['controller_cancellations'][0]
    if damage=='uuid':record['terminal_goal_uuid']=[99]*16
    elif damage=='ack':record['acknowledged']=False
    elif damage=='terminal':record['terminal_status']=4
    elif damage=='promotion':data['final_state']='SUCCESS'
    elif damage=='continued':data['executed_stage_names'].append('approach object')
    elif damage=='missing_trigger':data['native_arm_probe_trigger']=None
    elif damage=='start':data['native_arm_probe_start']['velocities'][0]=.1
    elif damage=='stamp':data['native_arm_probe_trigger']['stamp_ns']=1000000000
    elif damage=='movement':data['native_arm_probe_trigger']['displacement_rad']=[.001]*7
    elif damage=='clock':data['native_arm_probe_times']['cancel_s']=102.
    elif damage=='policy':data['computation_budget_policy']='none'
    elif damage=='wait':data['computation_budget']['events'][4]['label']='wrong'
    elif damage=='completion':data['computation_budget']['events'][-1]['kind']='finish_success'
    elif damage=='audit':data['execution_validated_samples']=0
    elif damage=='hand':data['execution_events'][2]['goal_time_tolerance_s']=99.
    elif damage=='trajectory':data['execution_events'][7]['points'][-1]['velocities'][0]=.1
    elif damage=='fresh_claim':data['detected_center_verified']=True
    elif damage=='guard':data['controlled_live_guard_verified']=False
    elif damage=='snapshot':data['controlled_target_snapshot']['snapshot_id']='0'*64
    elif damage=='drift':data['controlled_live_guard']['position']['x']+=.006;data['controlled_live_guard']['drift_m']=.006
    else:data['execution_events'].append(deepcopy(data['execution_events'][7]))
    assert probe_errors(data)


@pytest.mark.parametrize('damage',['uuid','start','speed','drift','missing','promoted','reason'])
def test_independent_native_stop_binding_and_physics_failure_are_required(damage):
    data=native();report=observed(data).tick(11.);row=physical()
    if damage=='uuid':report['cancellation_goal_uuid']=[99]*16
    elif damage=='start':report['command_start_positions'][0]+=.1
    elif damage=='speed':report['samples'][-1]['velocities'][0]=.03
    elif damage=='drift':report['samples'][-1]['positions'][0]+=.002
    elif damage=='missing':report['samples']=[]
    elif damage=='promoted':row['final_state']='SUCCESS'
    else:row['reason']='different failure'
    assert capture_errors(data,report,row)


def test_native_observer_freezes_first_terminal_and_does_not_command():
    observer=observed();observer.on_result(dict(final_state='SUCCESS'),10.8);report=observer.tick(11.)
    assert report['pipeline_state']=='FAILED' and observer.tick(12.) is report
    source=(Path(__file__).resolve().parents[1]/'panda_manipulation/native_arm_cancel.py').read_text()
    assert 'ActionClient' not in source and 'create_client' not in source and 'ApplyPlanningScene' not in source


def test_native_runner_forwards_explicit_owned_probe_and_separates_full_task_gates():
    root=Path(__file__).resolve().parents[3];text=(root/'scripts/run_mtc_gazebo_smoke.py').read_text()
    assert "command.append('native_arm_cancel_probe:=true')" in text and "command.append('owned_execute_trajectory:=true')" in text
    assert 'NativeArmStopObserver(clock_aligned=True) if args.probe_arm_cancellation' in text
    for name in ('mtc_plan_smoke','mtc_gazebo_execution'):
        assert "DeclareLaunchArgument('native_arm_cancel_probe',default_value='false'" in (root/f'src/panda_manipulation/launch/{name}.launch.py').read_text()
