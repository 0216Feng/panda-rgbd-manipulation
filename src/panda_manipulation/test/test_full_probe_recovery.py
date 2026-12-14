from copy import deepcopy
from types import SimpleNamespace as NS
from pathlib import Path
import pytest
from panda_manipulation.shared_recovery import disturbance_spec,disturbance_probe_window_errors
from panda_manipulation.recovery_budget_audit import continuity_errors
from panda_manipulation.computation_budget import ComputationBudget,POLICY

ROOT=Path(__file__).resolve().parents[3]
PROFILE='probe_down_8n_full_probe_v1'


def events(profile=PROFILE):
    spec=disturbance_spec(profile)
    return [dict(spec,state=state,profile=profile,stamp_ns=sim,monotonic_ns=wall) for state,sim,wall in (
        ('ARMED',1000000000,1000000000),('APPLIED',1150000000,1150000000),
        ('CLEARED',int((1.15+spec['duration_s'])*1e9),int((1.15+spec['duration_s'])*1e9)))]


def test_new_profile_extends_only_duration_and_old_profiles_are_unchanged():
    old=disturbance_spec('probe_down_8n_v1');new=disturbance_spec(PROFILE)
    assert old['duration_s']==.8 and new['duration_s']==3.
    assert {k:v for k,v in old.items() if k!='duration_s'}=={k:v for k,v in new.items() if k!='duration_s'}


@pytest.mark.parametrize('damage',[None,'early','late_open','reversed','stamp','force'])
def test_full_window_must_cover_evaluation_and_clear_before_verified_open(damage):
    values=events();probe=dict(started_monotonic_s=.9,evaluated_monotonic_s=3.7);opened=5.
    if damage=='early':probe['evaluated_monotonic_s']=4.3
    elif damage=='late_open':opened=4.
    elif damage=='reversed':values[0]['monotonic_ns']=1200000000
    elif damage=='stamp':values[2]['stamp_ns']=2000000000
    elif damage=='force':values[1]['force_n']=[0.,0.,-16.]
    assert bool(disturbance_probe_window_errors(values,probe,PROFILE,opened))==(damage is not None)


def test_legacy_short_pulse_cannot_silently_use_the_new_post_probe_clearance_rule():
    values=events('probe_down_8n_v1')
    assert disturbance_probe_window_errors(values,dict(started_monotonic_s=.9,evaluated_monotonic_s=1.5),'probe_down_8n_v1',5.)
    assert not disturbance_probe_window_errors(values,dict(started_monotonic_s=.9,evaluated_monotonic_s=2.5),'probe_down_8n_v1',5.)


def native_budget_fixture():
    clock=[1.];budget=ComputationBudget(lambda:clock[0]);budget.start();budget.admit('initial_task_search')
    clock[0]=3.;budget.pause_controller('/arm');clock[0]=5.;budget.resume_controller('/arm',True)
    original=budget.snapshot();budget.admit('recovery_retreat_search')
    clock[0]=6.;budget.pause_controller('/arm');clock[0]=8.;budget.resume_controller('/arm',True)
    retreat=budget.snapshot();budget.admit('recovery_retry_search');clock[0]=9.
    allowance=budget.admit('calibrated_suffix_search');budget.finish(True)
    return dict(final_state='SUCCESS',computation_budget_policy=POLICY,computation_budget=budget.snapshot(),
        controller_client_history=[dict(action_name='/arm'),dict(action_name='/arm')],native_recovery_attempt=1,
        native_runtime_recovery_completed=True,native_recovery_original=dict(computation_budget=original),
        native_recovery_retreat=dict(computation_budget=retreat),native_suffix_planning_budget_s=allowance)


@pytest.mark.parametrize('damage',[None,'no_recovery','reset','prefix','fresh_allowance','missing_search','dispatch'])
def test_native_continuity_requires_real_attempt_original_prefixes_and_remaining_suffix_budget(damage):
    result=native_budget_fixture()
    if damage=='no_recovery':result['native_recovery_attempt']=0
    elif damage=='reset':result['computation_budget']['events'][5]['kind']='start'
    elif damage=='prefix':result['native_recovery_original']['computation_budget']['events'][0]['monotonic_s']=2.
    elif damage=='fresh_allowance':result['native_suffix_planning_budget_s']=40.
    elif damage=='missing_search':
        next(e for e in result['computation_budget']['events'] if e['label']=='recovery_retry_search')['label']='other'
    elif damage=='dispatch':result['controller_client_history']=[]
    assert bool(continuity_errors(result,True))==(damage is not None)


def test_python_needs_completed_recovery_and_post_failure_work_in_original_timeline():
    result=native_budget_fixture();result.update(execute_trajectory_action_name='/arm',gripper_action_name='/hand',
        arm_timing_events=[{},{}],gripper_command_history=[],payload_recovery_attempts=[dict(state='RECOVERED',
        failed_probe=dict(evaluated_monotonic_s=4.))])
    assert not continuity_errors(result)
    result['payload_recovery_attempts']=[]
    assert continuity_errors(result)


def test_failed_task_cannot_qualify_continuity_gate_from_partial_recovered_flags():
    result=native_budget_fixture();result['final_state']='FAILED'
    assert continuity_errors(result,True)


def test_native_cli_and_launch_admit_the_same_explicit_profile():
    for path in ('scripts/run_mtc_gazebo_smoke.py','src/panda_manipulation/launch/mtc_gazebo_execution.launch.py'):
        assert PROFILE in (ROOT/path).read_text()


@pytest.mark.parametrize('scope,audited,expected',[('released_world_retreat',True,False),
    ('released_world_retreat',False,True),('nominal_task',True,True)])
def test_scoped_released_retreat_audit_does_not_require_future_calibrated_suffix(scope,audited,expected,monkeypatch):
    from test_native_recovery import ledger
    from panda_manipulation.native_recovery import readback_errors
    result=ledger(monkeypatch);checkpoint=deepcopy(result['native_recovery_original']);stationary={}
    retreat=result['native_recovery_retreat']
    retreat.update(trajectory_validation_passed=False,trajectory_validation_scope=scope,current_task_audit_passed=audited)
    assert bool(readback_errors(result,checkpoint,stationary,True)) is expected


def controlled_recovery_fixture():
    from test_controlled_target_snapshot import snapshot
    data=snapshot();guard=dict(frame_id='panda_link0',stamp_ns=20000000000,position=dict(x=.52,y=0.,z=.04),
        header_age_s=.01,receipt_age_s=.01,drift_m=0.,publication_rewritten=False,input_is_fresh_detection=False)
    original=dict(controlled_target_snapshot=data,controlled_live_guard_verified=True,detected_center_verified=False,
        target_effective_source='controlled_rgbd_control_snapshot',target_position_input=[.52,0.,.04],controlled_live_guard=guard,
        native_recovery_attempt=0,native_recovery_original=None)
    def pose(frame,x,z):return dict(frame_id=frame,position=dict(x=x,y=0.,z=z),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    world=pose('world',.522,.76)
    result=deepcopy(original);result.update(native_recovery_attempt=1,native_recovery_original=original,
        target_effective_source='supported_world_recovery_admission',target_position_input=[.522,0.,.04],
        native_recovery_refresh=dict(canonical_pose=world),native_recovery_target_projection=dict(
            policy='supported_recovery_target_projection_v1',world_from_base=pose('world',0.,.72),
            target_world=world,target_base=pose('panda_link0',.522,.04)))
    return result,data


@pytest.mark.parametrize('damage',[None,'original','fresh','source','projection','base','target','vector','frame','guard'])
def test_recovery_target_is_measured_projection_without_erasing_original_visual_input(damage):
    from panda_manipulation.controlled_target_snapshot import native_readback_errors
    result,data=controlled_recovery_fixture()
    if damage=='original':result['native_recovery_original']['target_position_input'][0]+=.001
    elif damage=='fresh':result['detected_center_verified']=True
    elif damage=='source':result['target_effective_source']='controlled_rgbd_control_snapshot'
    elif damage=='projection':result['native_recovery_target_projection']=None
    elif damage=='base':result['native_recovery_target_projection']['world_from_base']['position']['z']+=.01
    elif damage=='target':result['native_recovery_target_projection']['target_base']['position']['x']+=.001
    elif damage=='vector':result['target_position_input']=[.52,0.,.04]
    elif damage=='frame':result['native_recovery_target_projection']['target_base']['frame_id']='world'
    elif damage=='guard':result['controlled_live_guard_verified']=False
    assert bool(native_readback_errors(result,data))==(damage is not None)


def test_cpp_reports_suffix_allowance_with_exact_precision_and_scope_is_explicit():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert 'std::setprecision(17) << native_suffix_planning_s_' in source
    assert 'native_recovery_retreat_ = result_json(false, "admitted collision-checked recovery retreat completed", false, true)' in source
    assert 'native_payload_calibration_policy_ == "none" || native_suffix_audit_passed_' in source
