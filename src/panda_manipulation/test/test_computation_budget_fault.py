from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
from panda_manipulation.computation_budget import ComputationBudget,readback_errors
from panda_manipulation.computation_budget_fault import (
    PROFILE,AUDIT,SPEC,RefusalObserver,report_errors)
from panda_manipulation.home_feedback import HOME

ROOT=Path(__file__).resolve().parents[3]


def report_fixture():
    clock=[1.];budget=ComputationBudget(lambda:clock[0]);budget.start()
    checkpoint=dict(profile=PROFILE,stage='admitted_before_first_work',budget=budget.snapshot())
    clock[0]=41.01
    with pytest.raises(RuntimeError):budget.check()
    budget.finish(False)
    terminal=dict(final_state='FAILED',computation_budget_fault_profile=PROFILE,computation_budget=budget.snapshot(),
        controller_client_history=[],arm_timing_events=[],gripper_command_history=[])
    samples=[]
    for i in range(415):
        at=1.02+i*.1;now_ns=int(at*1000000000)
        samples.append(dict(observed_monotonic_s=at,ros_now_ns=now_ns,joint_received_monotonic_s=at-.01,
            feedback=dict(joint_names=[f'panda_joint{j}' for j in range(1,8)]+['panda_finger_joint1','panda_finger_joint2'],
                positions=HOME+[.04,.04],velocities=[0.]*9,header_age_s=.01,receipt_age_s=.01,stamp_ns=now_ns-10000000),
            object_pose=dict(frame_id='world',position=dict(x=.52,y=0.,z=.76),orientation=dict(x=0.,y=0.,z=0.,w=1.)),
            object_received_monotonic_s=at-.01,object_sequence=i+1))
    return dict(audit=AUDIT,spec=deepcopy(SPEC),checkpoint=checkpoint,task_terminal=terminal,
        checkpoint_received_monotonic_s=1.,terminal_received_monotonic_s=41.02,observed_monotonic_s=42.43,
        samples=samples,invalid_inputs=0)


def test_complete_real_budget_refusal_scope_does_not_promote_original_task():
    value=report_fixture();assert not report_errors(value)
    assert value['task_terminal']['final_state']=='FAILED'
    assert not readback_errors(value['task_terminal']['computation_budget'],False)


@pytest.mark.parametrize('damage',['profile','task_success','budget_limit','not_exhausted','controller','arm','hand','moving',
    'finger','object','rotation','header','receipt','gap','reused','short','missing_post','nan','spec_type','invalid','delivery','lineage'])
def test_independent_refusal_cannot_be_reclassified_from_missing_or_changed_evidence(damage):
    value=report_fixture();sample=value['samples'][200]
    if damage=='profile':value['checkpoint']['profile']='other'
    elif damage=='task_success':value['task_terminal']['final_state']='SUCCESS'
    elif damage=='budget_limit':value['task_terminal']['computation_budget']['limit_s']=1.
    elif damage=='not_exhausted':value['task_terminal']['computation_budget']['exhausted']=False
    elif damage=='controller':value['task_terminal']['controller_client_history']=[dict(action_name='/arm')]
    elif damage=='arm':sample['feedback']['positions'][0]+=.0011
    elif damage=='hand':value['task_terminal']['gripper_command_history']=[{}]
    elif damage=='moving':sample['feedback']['velocities'][0]=.021
    elif damage=='finger':sample['feedback']['positions'][7]+=.00011
    elif damage=='object':sample['object_pose']['position']['x']+=.0021
    elif damage=='rotation':sample['object_pose']['orientation']=dict(x=0.,y=0.,z=.01,w=(1-.0001)**.5)
    elif damage=='header':sample['feedback']['stamp_ns']-=1000000
    elif damage=='receipt':sample['joint_received_monotonic_s']-=.6
    elif damage=='gap':del value['samples'][100:108]
    elif damage=='reused':sample['object_sequence']=1
    elif damage=='short':value['terminal_received_monotonic_s']=20.
    elif damage=='missing_post':value['samples']=value['samples'][:400]
    elif damage=='nan':sample['feedback']['receipt_age_s']=float('nan')
    elif damage=='spec_type':value['spec']['execution_modified']=0
    elif damage=='delivery':value['terminal_received_monotonic_s']+=1.
    elif damage=='lineage':value['checkpoint']['budget']['events'][0]['monotonic_s']+=.01
    else:value['invalid_inputs']=1
    assert report_errors(value)


@pytest.mark.parametrize('target',['aggregate','event'])
def test_budget_replay_rejects_nonfinite_balances(target):
    value=report_fixture()['task_terminal']['computation_budget']
    if target=='aggregate':value['consumed_s']=float('nan')
    else:value['events'][1]['consumed_s']=float('nan')
    assert readback_errors(value,False)


def test_observer_freezes_original_future_stamped_feedback_until_real_clock_alignment():
    observer=RefusalObserver();observer.on_checkpoint(report_fixture()['checkpoint'],1.)
    message=JointState();message.header.stamp.sec=2
    message.name=[f'panda_joint{i}' for i in range(1,8)]+['panda_finger_joint1','panda_finger_joint2']
    message.position=HOME+[.04,.04];message.velocity=[0.]*9
    pose=Pose();pose.position.x=.52;pose.position.z=.76;pose.orientation.w=1.
    observer.on_joint(message,1.01);observer.on_pose(pose,1.01)
    assert not observer.tick(1.02,1990000000) and not observer.samples
    message.header.stamp.sec=3;observer.on_joint(message,1.03)
    assert not observer.tick(1.04,2010000000)
    assert observer.samples[0]['feedback']['stamp_ns']==2000000000
    assert observer.samples[0]['joint_received_monotonic_s']==1.01


def test_observer_is_readonly_and_profile_delays_before_any_pipeline_work():
    source=(ROOT/'src/panda_manipulation/panda_manipulation/computation_budget_fault.py').read_text()
    assert '.create_client(' not in source and 'send_goal_async(' not in source
    native=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert native.index('std::chrono::seconds(41)')<native.index('configure_task(task)')
    assert 'controller_client_history_.empty()' in native and 'return computation_budget_fault_handled_' in native
    python=(ROOT/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    assert 'self.create_timer(41.' in python


def test_fault_observer_line_is_not_a_pipeline_success():
    import sys,json
    sys.path.insert(0,str(ROOT/'scripts'))
    try:
        from run_gazebo_physics_benchmark import parse_budget_fault_stop,parse_pipeline_status
        line='[computation_budget_fault_observer] Budget refusal feedback: '+json.dumps(dict(audit=AUDIT,final_state='SUCCESS'))
        assert parse_budget_fault_stop(line)['final_state']=='SUCCESS'
        assert parse_pipeline_status(line) is None
    finally:sys.path.pop(0)


@pytest.mark.parametrize('home,profile,budget,expected',[(True,'none','none',True),
    (False,'none','shared_task_computation_budget_v1',False),
    (False,PROFILE,'none',False),(False,PROFILE,'shared_task_computation_budget_v1',True)])
def test_scene_guard_keeps_normal_home_gate_and_accepts_only_declared_refusal_audit(home,profile,budget,expected):
    import sys
    sys.path.insert(0,str(ROOT/'scripts'))
    try:
        from run_mtc_gazebo_smoke import scene_guard_observation_supported
        assert scene_guard_observation_supported(NS(observe_home_feedback=home,computation_budget_fault_profile=profile,
            computation_budget_policy=budget)) is expected
    finally:sys.path.pop(0)


@pytest.mark.parametrize('result,observer,report,expected',[({},object(),None,True),
    (dict(final_state='SUCCESS',native_recovery_attempt=0),object(),None,False),
    (dict(final_state='FAILED',native_recovery_attempt=0),object(),None,False),
    (dict(final_state='SUCCESS',native_recovery_attempt=1),object(),None,True),
    (dict(final_state='SUCCESS',native_recovery_attempt=False),object(),None,True),
    ({},object(),dict(final_state='FAILED'),False)])
def test_terminal_without_recovery_does_not_wait_for_an_impossible_checkpoint(result,observer,report,expected):
    import sys
    sys.path.insert(0,str(ROOT/'scripts'))
    try:
        from run_mtc_gazebo_smoke import recovery_wait_required
        assert recovery_wait_required(result,observer,report) is expected
    finally:sys.path.pop(0)
