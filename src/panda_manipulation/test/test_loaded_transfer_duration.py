from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import Constraints
from rosidl_runtime_py.convert import message_to_ordereddict

from panda_manipulation import loaded_transfer_duration as duration
from panda_manipulation import private_loaded_reverse
from panda_manipulation.carry_time_law import set_time
from test_carry_time_law import fixture as example_path


def proof_fields():
    constraints=message_to_ordereddict(Constraints(name='test_attitude'))
    check=dict(stage='transfer',private_prediction_sequence=1,loaded_transfer_orientation=dict(constraints=constraints))
    query=dict(sequence=1,mode=2,executed=False,errors=[],request=dict(phase='ATTACHED_TRANSFER',
        source_phase='ATTACHED_TRANSFER',motion_plan_request=dict(path_constraints=constraints)))
    return constraints,check,query


def test_preferred_measured_seed_is_first_without_reordering_other_seeds():
    branches=[dict(seed_index=i) for i in (1,0,2)]
    assert [row['seed_index'] for row in duration.prioritize(branches)]==[2,1,0]
    assert duration.prioritize(branches[:2])==branches[:2]


@pytest.mark.parametrize('active',[True,False])
def test_quality_retry_yields_once_before_the_normal_anchor_recheck(active):
    events=[];callbacks=[];failures=[]
    def timer(period,callback,**kwargs):
        assert period==.05
        callbacks.append(callback)
        return NS(cancel=lambda:events.append('cancel'))
    node=NS(active=active,computation_budget=NS(admit=lambda label:events.append(label)),create_timer=timer,
        destroy_timer=lambda _:events.append('destroy'),finish_failed=failures.append)
    report=dict(duration_screen=dict(outcome='REJECTED'))
    duration.defer_retry(NS(node=node),report,lambda:events.append('normal_next'))
    assert events==['private_transfer_duration_retry_yield'] and len(callbacks)==1
    callbacks[0]();callbacks[0]()
    assert events[1:]==['cancel','destroy']+(['normal_next'] if active else [])
    assert (report['duration_screen']['retry_yield']['resumed_monotonic_s'] is not None) is active
    assert not failures


@pytest.mark.parametrize('fault',[None,'duration','clearance','invalid','endpoint','owner','stretched_duration'])
def test_screen_routes_only_evidenced_quality_rejections_to_next_branch(monkeypatch,fault):
    trajectory=example_path();timed=deepcopy(trajectory)
    ns=41_000_000_000 if fault=='duration' else 39_000_000_000 if fault=='stretched_duration' else 37_000_000_000
    set_time(timed.joint_trajectory.points[-1],ns)
    if fault=='endpoint':timed.joint_trajectory.points[-1].positions[0]+=.001
    clearance=duration.MINIMUM_CLEARANCE_M-.001 if fault=='clearance' else duration.MINIMUM_CLEARANCE_M
    _,check,query=proof_fields();reasons=[];events=[]
    node=NS(active=True,arm_retime_client=None,computation_budget=NS(admit=lambda label:events.append(label),check=lambda:None),
        private_prediction_events=[query],payload_contact_session=NS(phase='READY_WORLD' if fault=='owner' else 'ATTACHED_TRANSFER'),
        finish_failed=reasons.append,enable_flat_transfer_time_stretch=fault=='stretched_duration')
    response=NS(trajectory=timed,source_scope=None,path_constraints_checked=True,validated_samples=20)
    node.call_place_precheck_service=lambda _,request,reply,fail,**kw:reply(response)
    monkeypatch.setattr(private_loaded_reverse,'verify_anchor',lambda *_:dict(source_event_sequence=7,source_expected={}))
    monkeypatch.setattr('panda_manipulation.payload_contact_session.scene_snapshot',lambda _:{})
    monkeypatch.setattr(duration,'response_timing_errors',lambda *_:['invalid'] if fault=='invalid' else [])
    monkeypatch.setattr(duration,'snapshot_errors',lambda *_:[])
    monkeypatch.setattr(duration,'response_report',lambda _:dict(minimum_world_clearance_m=clearance))
    monkeypatch.setattr(duration,'metric_errors',lambda *_:[])
    branch={};trial=NS(trajectories=dict(transfer=trajectory),checks=[check])
    duration.screen(NS(node=node,anchor={}),trial,branch,lambda:events.append('suffix'),lambda:events.append('next'))
    assert events[0]=='private_transfer_duration_screen'
    result=branch['duration_screen']
    if fault in ('duration','clearance','stretched_duration'):
        assert result['outcome']=='REJECTED' and events[-1]=='next' and not reasons
    elif fault:
        assert result['outcome']=='FAILED' and len(events)==1 and reasons
    else:
        assert result['outcome']=='ACCEPTED' and events[-1]=='suffix' and not reasons


@pytest.mark.parametrize('fault',[None,'ratio','digest','duration','clock_rounding'])
def test_time_stretch_certificate_binds_actual_command_and_original_clock(fault):
    from panda_manipulation.shared_arm_timing import trajectory_digest
    trajectory=example_path();command,proof=duration.command_schedule(trajectory,True)
    actual_hash=trajectory_digest(command)
    actual_time=proof['command_duration_ns']
    if fault=='ratio':proof['ratio']=[6,5]
    elif fault=='digest':proof['command_sha256']='c'*64
    elif fault=='duration':actual_time+=1
    elif fault=='clock_rounding':proof['maximum_time_adjustment_ns']=11
    if fault:
        with pytest.raises(ValueError,match='time stretch'):
            duration.validate_schedule(proof,actual_hash,actual_time)
    else:
        duration.validate_schedule(proof,actual_hash,actual_time)
        assert proof['source_sha256']==trajectory_digest(trajectory)


@pytest.mark.parametrize('fault',[None,'phase','hash','duration','samples','clearance','source','constraint'])
def test_calibrated_stretch_requires_a_fresh_spline_attestation(fault):
    from panda_manipulation.transfer_spline_guard import POLICY as GUARD
    _,proof=duration.command_schedule(example_path(),True)
    event=dict(step=duration.STEP,phase='ATTACHED_TRANSFER',path_constraints_checked=True,time_stretch=proof,
        unstretched_trajectory_sha256=proof['source_sha256'],retimed_trajectory_sha256=proof['command_sha256'],
        retimed_duration_ns=proof['command_duration_ns'])
    clearance=dict(policy='phase_world_clearance_v1',scope='active_arm_world_effective_phase_acm',
        sampling_rule='transfer_spline_knots_and_midpoints_v1',minimum_world_clearance_m=.007,wall_time_s=.2,
        samples=9,sample_index=1,robot_body='target_cube',world_object='wall')
    guard=event['calibrated_time_stretch_guard']=dict(policy=GUARD,phase=event['phase'],
        command_sha256=proof['command_sha256'],duration_ns=proof['command_duration_ns'],
        retimed=False,sampled_scene_only=True,wall_time_s=.5,validated_samples=9,clearance=clearance)
    if fault=='phase':guard['phase']='ATTACHED_LIFT'
    elif fault=='hash':guard['command_sha256']='c'*64
    elif fault=='duration':guard['duration_ns']+=1
    elif fault=='samples':guard['validated_samples']-=1
    elif fault=='clearance':clearance['minimum_world_clearance_m']=.003
    elif fault=='source':event['unstretched_trajectory_sha256']='c'*64
    elif fault=='constraint':event['path_constraints_checked']=False
    if fault:
        with pytest.raises(ValueError):duration.validate_calibrated_stretch(event)
    else:
        duration.validate_calibrated_stretch(event)


def test_calibrated_stretch_is_not_available_for_a_receipt_clock_or_fixed_prefix():
    task=dict(enable_flat_transfer_time_stretch=True,enable_calibrated_suffix=True,enable_low_attitude_transfer=True,
        loaded_transfer_watch_policy='owned_loaded_transfer_watch_v1',loaded_transfer_pose_clock='acquisition',
        command_clearance_policy='phase_world_clearance_v1')
    assert not duration.readback_errors(task)
    assert duration.readback_errors(dict(task,loaded_transfer_pose_clock='receipt'))
    assert duration.readback_errors(dict(task,grip_compare_prefix={}))
    assert duration.readback_errors(dict(task,enable_flat_transfer_duration_screen=True))
    projection=dict(task,enable_flat_transfer_time_stretch=False,enable_flat_transfer_spline_projection=True)
    assert not duration.readback_errors(projection)
    assert duration.readback_errors(dict(projection,enable_flat_transfer_time_stretch=True))
    assert duration.readback_errors(dict(projection,loaded_transfer_pose_clock='receipt'))


def terminal():
    constraints,check,query=proof_fields()
    clearance=dict(policy='phase_world_clearance_v1',scope='active_arm_world_effective_phase_acm',
        sampling_rule='python_joint_distance_0.02',minimum_world_clearance_m=.007,wall_time_s=1.,
        samples=20,sample_index=1,robot_body='target_cube',world_object='wall')
    proof=dict(policy=duration.POLICY,outcome='ACCEPTED',query_sequence=1,source_event_sequence=7,
        input_sha256='a'*64,retimed_sha256='b'*64,constraints=constraints,clearance=clearance,
        duration_ns=37_000_000_000,validated_samples=20,errors=[])
    event=dict(step=duration.STEP,controller_commanded=True,input_trajectory_sha256='a'*64,
        retimed_trajectory_sha256='b'*64,retimed_duration_ns=37_000_000_000,
        clearance=clearance.copy(),loaded_transfer_orientation=dict(constraints=constraints))
    audit=dict(anchor=dict(source_event_sequence=7),duration_seed_order=[2,1,0],selected_seed_index=2,
        duration_screen_spec=deepcopy(duration.SPEC),whole_suffix_passed=True,
        branches=[dict(seed_index=2,passed=True,checks=[check,dict(stage='home')],duration_screen=proof)])
    return dict(enable_flat_transfer_duration_screen=True,finger_contact_profile='flat_pad_v1',
        loaded_reverse_execution_audits=[audit],arm_timing_events=[event],private_prediction_events=[query])


@pytest.mark.parametrize('tamper',[None,'hash','clock','clearance','order','missing','whole_suffix','unrequested'])
def test_readback_binds_screen_to_final_command_and_keeps_original_deadline(tamper):
    task=terminal();audit=task['loaded_reverse_execution_audits'][0];event=task['arm_timing_events'][0]
    if tamper=='hash':event['retimed_trajectory_sha256']='c'*64
    elif tamper=='clock':event['retimed_duration_ns']+=1
    elif tamper=='clearance':event['clearance']['minimum_world_clearance_m']=.003
    elif tamper=='order':audit['duration_seed_order']=[1,2,0]
    elif tamper=='missing':del audit['branches'][0]['duration_screen']
    elif tamper=='whole_suffix':audit['whole_suffix_passed']=False
    elif tamper=='unrequested':task['enable_flat_transfer_duration_screen']=False
    assert bool(duration.readback_errors(task)) is (tamper is not None)
    assert duration.SPEC['original_wall_deadline_s']==60.
