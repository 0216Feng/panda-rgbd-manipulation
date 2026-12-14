"""Synthetic model transactions; not a physical carrying or qualification claim."""
from copy import deepcopy
from math import radians,sin
from types import SimpleNamespace as NS
import pytest

from panda_manipulation import post_lift_refresh as refresh
from panda_manipulation.attachment_calibration import proposal,calibrated_scene,scene_with_pose
from panda_manipulation.geometry import quaternion_from_euler
from panda_manipulation.computation_budget import ComputationBudget
from test_measured_fk_sampling import full_pose_evidence
from test_attachment_calibration import owned_scene


def values(shift=.0005,angle=1.58):
    prior,observation=full_pose_evidence(0.)
    observation=deepcopy(observation)
    for key in ('observed_monotonic_s','joint_received_monotonic_s'):observation[key]+=9.1
    observation['sample']['received_monotonic_s']+=9.1
    observation['sample']['sequence']+=1
    observation['sample']['pose']['position']['z']+=.09
    observation['sample']['pose']['position']['x']+=shift
    observation['sample']['pose']['orientation']=quaternion_from_euler(radians(angle),0.,0.).as_dict()
    observation['hand_pose']['position']['z']+=.09
    observation['feedback']['stamp_ns']+=9100000000
    observation['ros_now_ns']+=9100000000
    proof=observation['fk_sampling']
    for key in ('started_monotonic_s','completed_monotonic_s','joint_received_monotonic_s'):proof[key]+=9.1
    for key in ('request_stamp_ns','ros_now_ns'):proof[key]+=9100000000
    proof['response_poses'][0]['position']['z']+=.09
    proof['response_pose']=deepcopy(observation['hand_pose'])
    initial=prior['reference']['sample']['pose']['position']['z']
    current=observation['sample']['pose']['position']['z']
    probe=dict(initial_z=initial,current_z=current,delta_m=current-initial,minimum_lift_m=.05)
    value=proposal(prior['nominal_object_pose'],prior['measured_object_in_hand_pose'],prior['reference'],
        observation,probe,policy=prior['policy'])
    return prior,value,observation


def test_corner_bound_is_derived_from_original_combined_pose_envelope():
    assert refresh.SPEC['maximum_corner_displacement_m']==pytest.approx(.002+2*refresh.RADIUS*sin(radians(.5)))
    prior,value,_=values();result=refresh.correction(prior,value)
    assert result['rotation_rad']>radians(1.)
    assert result['corner_displacement_bound_m']<result['maximum_corner_displacement_m']
    assert prior['reference']==value['reference']


@pytest.mark.parametrize('shift,angle',((.0021,0.),(.0004,3.4),(0.,4.),(.0019,2.)))
def test_large_corrections_cannot_be_hidden_by_an_updated_model(shift,angle):
    prior,value,_=values(shift,angle)
    measured=refresh.correction_measurement(prior,value)
    assert measured['admitted'] is False and measured['corner_displacement_bound_m']>0.
    with pytest.raises(ValueError,match='envelope'):refresh.correction(prior,value)


@pytest.mark.parametrize('fault',('reference','nominal','chain','older','sequence','probe','reported'))
def test_proposal_reference_time_and_model_chain_are_replayed(fault):
    prior,value,_=values()
    if fault=='reference':value['reference']['captured_monotonic_s']+=.001
    elif fault=='nominal':value['nominal_object_pose']['position']['x']+=.001
    elif fault=='chain':value['nominal_object_in_hand_pose']['position']['x']+=.001
    elif fault=='older':value['observation']['observed_monotonic_s']=prior['observation']['observed_monotonic_s']
    elif fault=='sequence':value['observation']['sample']['sequence']=prior['observation']['sample']['sequence']
    elif fault=='probe':value['probe']['minimum_lift_m']=.015
    else:value['measured_object_in_hand_pose']['position']['x']+=.001
    with pytest.raises(ValueError):refresh.correction(prior,value)


def selected():
    prior,value,_=values()
    events=[dict(sequence=1,phase='ATTACHED_LIFT',apply_acknowledged=True,errors=[],calibration=prior),
        dict(sequence=2,phase='ATTACHED_LIFT',apply_acknowledged=True,errors=[],calibration=value)]
    audit=dict(policy=refresh.POLICY,spec=deepcopy(refresh.SPEC),completed=True,model_written=True,model_write_requested=True,errors=[],
        initial_calibration_sequence=1,update_calibration_sequence=2,proposal=deepcopy(value),
        correction=refresh.correction(prior,value))
    return events,[audit]


def test_default_calibration_selection_keeps_one_model_and_refuses_extra_activity():
    events,audits=selected()
    assert refresh.selected_calibration(events[:1])==events[0]['calibration']
    with pytest.raises(ValueError):refresh.selected_calibration(events)
    with pytest.raises(ValueError):refresh.selected_calibration(events[:1],audits=audits)
    assert refresh.selected_calibration(events,refresh.POLICY,audits)==events[-1]['calibration']


@pytest.mark.parametrize('fault',('count','pending','unapplied','sequence','proposal','correction','ack','phase','error'))
def test_effective_model_requires_the_unique_acknowledged_registered_refresh(fault):
    events,audits=selected();audit=audits[0]
    if fault=='count':events.append(deepcopy(events[-1]))
    elif fault=='pending':audit['completed']=False
    elif fault=='unapplied':audit['model_written']=False
    elif fault=='sequence':audit['update_calibration_sequence']=3
    elif fault=='proposal':audit['proposal']['probe']['delta_m']+=.01
    elif fault=='correction':audit['correction']['translation_m']=0.
    elif fault=='ack':events[-1]['apply_acknowledged']=False
    elif fault=='phase':events[-1]['phase']='ATTACHED_TRANSFER'
    else:events[-1]['errors']=['rejected']
    with pytest.raises(ValueError):refresh.selected_calibration(events,refresh.POLICY,audits)


def node_fixture(monkeypatch):
    from panda_manipulation import attachment_calibration,payload_settling
    prior,value,observation=values();clock=[10.];calls=[];completed=[]
    scene=calibrated_scene(owned_scene(),prior)
    initial=dict(sequence=1,phase='ATTACHED_LIFT',calibration=prior,apply_acknowledged=True,errors=[])
    session=NS(phase='ATTACHED_LIFT',busy=False,expected=deepcopy(scene),events=[initial])
    node=NS(post_lift_refresh_policy=refresh.POLICY,post_lift_refresh_events=[],owned_attachment_calibration_policy=prior['policy'],
        calibration_sampling_policy='shared_measured_fk_sampling_v2',payload_settling_policy='shared_payload_settling_reset_v2',
        loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',execute_trajectories=True,visualize_only_execution=False,
        payload_place_compensation_applied=False,loaded_reverse_execution_audits=[],payload_contact_session=session,
        owned_attachment_calibration_reference=deepcopy(prior['reference']),active=True,payload_settling_events=[],
        candidate=dict(object_pose=deepcopy(prior['nominal_object_pose']),object_in_hand_pose=deepcopy(prior['measured_object_in_hand_pose']),
            place_pose=deepcopy(prior['nominal_object_pose'])),
        arm_timing_events=[dict(step='cartesian_lift',phase='ATTACHED_LIFT',executed=True,controller_commanded=True,
            error_code=1,errors=[],source_observed=deepcopy(scene))],
        steps=[dict(step='cartesian_lift',success=True)],computation_budget=ComputationBudget(lambda:clock[0]),
        publish_active_candidate=lambda:None,record_step=lambda *args:None)
    node.computation_budget.start();node.failures=[]
    node.finish_failed=lambda reason:(node.failures.append(reason),setattr(node,'active',False))
    def settled(n,success,failure):
        event=dict(unit_fixture=True);n.payload_settling_events.append(event);success(event)
    monkeypatch.setattr(payload_settling,'observe',settled)
    monkeypatch.setattr(payload_settling,'measurement_bridge',lambda *args:None)
    def observe(n,frame,success,failure):
        clock[0]=observation['observed_monotonic_s'];success(deepcopy(observation))
    monkeypatch.setattr(attachment_calibration,'observe',observe)
    def calibrate(data,success,observe_again):
        calls.append(deepcopy(data));session.expected=scene_with_pose(scene,data['measured_object_in_hand_pose'])
        session.events.append(dict(sequence=2,phase='ATTACHED_LIFT',calibration=deepcopy(data),apply_acknowledged=True,errors=[]))
        success()
    session.calibrate_attachment=calibrate
    return node,clock,calls,completed


@pytest.mark.parametrize('calibrated',[False,True])
def test_runtime_uses_existing_owner_transaction_once_and_does_not_command_motion(monkeypatch,calibrated):
    node,clock,calls,completed=node_fixture(monkeypatch)
    if calibrated:
        node.loaded_reverse_branch_policy='none'
        node.enable_calibrated_suffix=True
    refresh.start(node,lambda:completed.append(True))
    assert not node.failures and len(calls)==1 and completed==[True]
    audit=node.post_lift_refresh_events[0]
    assert audit['completed'] and audit['model_written']
    assert node.candidate['object_in_hand_pose']==calls[0]['measured_object_in_hand_pose']
    assert len([e for e in node.computation_budget.events if e['kind']=='start'])==1
    refresh.start(node,lambda:pytest.fail('second refresh admitted'))
    assert len(calls)==1 and 'cannot restart' in node.failures[-1]


@pytest.mark.parametrize('fault',('none_policy','phase','busy','compensated','searched','reference','candidate','box','no_lift','failed_lift','budget'))
def test_runtime_admission_rejects_unverified_owner_or_lift_before_any_write(monkeypatch,fault):
    node,clock,calls,completed=node_fixture(monkeypatch)
    if fault=='none_policy':node.post_lift_refresh_policy='none'
    elif fault=='phase':node.payload_contact_session.phase='ATTACHED_TRANSFER'
    elif fault=='busy':node.payload_contact_session.busy=True
    elif fault=='compensated':node.payload_place_compensation_applied=True
    elif fault=='searched':node.loaded_reverse_execution_audits=[{}]
    elif fault=='reference':node.owned_attachment_calibration_reference={}
    elif fault=='candidate':node.candidate['object_in_hand_pose']['position']['x']+=.001
    elif fault=='box':node.payload_contact_session.expected['robot_state']['attached_collision_objects'][0]['object']['primitives'][0]['dimensions'][0]=.06
    elif fault=='no_lift':node.steps=[]
    elif fault=='failed_lift':node.arm_timing_events[-1]['executed']=False
    else:clock[0]=51.
    refresh.start(node,lambda:completed.append(True))
    assert node.failures and not calls and not completed


def test_unrequested_refresh_audit_is_rejected_by_independent_reader():
    assert refresh.readback_errors({})==[]
    assert refresh.readback_errors(dict(post_lift_refresh_events=[{}]))
    assert refresh.readback_errors(dict(post_lift_refresh_policy=refresh.POLICY,post_lift_refresh_spec=refresh.SPEC,
        post_lift_refresh_events=[],final_state='SUCCESS'))


def test_new_source_purpose_is_separate_and_cannot_grant_an_old_qualification():
    from panda_manipulation import post_lift_probe as protocol
    import capture_controlled_rgbd_snapshot as capture
    frozen=protocol.plan('a'*40,'1'*32)
    assert len(frozen['body']['sources'])==len(frozen['body']['tasks'])==1
    binding=capture.planned_source_binding(frozen,frozen['body']['sources'][0]['scene_id'],'a'*40)
    assert binding['post_lift_refresh_policy']==refresh.POLICY
    assert binding['qualification_input_allowed'] is False
    changed=deepcopy(frozen);changed['body']['post_lift_refresh_spec']['maximum_refreshes']=2
    with pytest.raises(ValueError):protocol.source_capture_binding(changed,binding['scene_id'])


@pytest.mark.parametrize('backend',('python','native'))
def test_normal_profile_reader_refuses_extra_refresh_without_explicit_admission(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(post_lift_refresh_policy=refresh.POLICY)
    assert 'separate diagnostic' in profiles.readback_errors(config,dict(config),backend,profiles.FULL_RESET)[0]


def test_old_private_loaded_reader_admission_does_not_implicitly_admit_refresh(tmp_path):
    import run_fixed_regression as reader
    from panda_manipulation import resumable_experiment as flow
    for name,value in (('result.json',{}),('source_manifest.json',{}),('cleanup.json',{}),
            ('experiment_config.json',dict(post_lift_refresh_policy=refresh.POLICY))):
        flow.atomic(tmp_path/name,value)
    result=reader.grade_capture(tmp_path,'python','a'*40,{},allow_private_loaded=True,allow_open_reverse=True)
    assert not result['passed'] and any('post-lift refresh cannot qualify' in error for error in result['errors'])


def test_phase_hook_refreshes_before_transfer_and_never_resets_place_compensation(monkeypatch):
    from test_placement_precheck import method
    calls=[]
    def start(node,complete):calls.append('refresh');complete()
    monkeypatch.setattr(refresh,'start',start)
    node=NS(post_lift_refresh_policy=refresh.POLICY,
        after_lift_contact=lambda:None,with_payload_contacts=lambda phase,complete:calls.append(phase))
    method('after_lift')(node)
    assert calls==['refresh','ATTACHED_TRANSFER']


def test_boolean_scalar_cannot_relabel_the_frozen_geometric_contract():
    value=deepcopy(refresh.SPEC);value['maximum_refreshes']=True
    assert not refresh.spec_matches(value)


@pytest.mark.parametrize('fault',('goal','reference','compensated','searched'))
def test_changes_during_settling_cannot_reach_any_model_write(monkeypatch,fault):
    from panda_manipulation import payload_settling
    node,clock,calls,completed=node_fixture(monkeypatch)
    def changed(n,success,failure):
        if fault=='goal':n.candidate['place_pose']['position']['x']+=.01
        elif fault=='reference':n.owned_attachment_calibration_reference={}
        elif fault=='compensated':n.payload_place_compensation_applied=True
        else:n.loaded_reverse_execution_audits=[{}]
        success({})
    monkeypatch.setattr(payload_settling,'observe',changed)
    refresh.start(node,lambda:completed.append(True))
    assert node.failures and not calls and not completed


def test_inactive_task_does_not_start_or_append_refresh(monkeypatch):
    node,_,calls,_=node_fixture(monkeypatch);node.active=False
    refresh.start(node,lambda:pytest.fail('inactive continuation'))
    assert not node.post_lift_refresh_events and not calls


def readback_fixture():
    from panda_manipulation.payload_settling_reset import ResetSettlingWindow
    prior,value,_=values();value['observation']['sample']['sequence']=121
    before=calibrated_scene(owned_scene(),prior);after=scene_with_pose(before,value['measured_object_in_hand_pose'])
    clock=[0.];budget=ComputationBudget(lambda:clock[0]);budget.start();clock[0]=10.
    remaining=budget.admit('post_lift_owned_refresh')
    window=ResetSettlingWindow(10.)
    for i in range(21):
        at=10.+i*.05;sample=deepcopy(value['observation']['sample'])
        sample.update(sequence=100+i,received_monotonic_s=at)
        feedback=deepcopy(value['observation']['feedback']);feedback['stamp_ns']=round((at-.05)*1e9)
        window.add(sample,feedback,at)
    settling=window.event();at=value['observation']['observed_monotonic_s']
    updated=dict(sequence=2,phase='ATTACHED_LIFT',calibration=value,apply_acknowledged=True,errors=[],
        before=before,expected=after,observed=deepcopy(after),calibration_before=deepcopy(value['observation']),
        calibration_after=deepcopy(value['observation']),started_monotonic_s=at,completed_monotonic_s=at,elapsed_s=0.)
    initial=dict(sequence=1,phase='ATTACHED_LIFT',calibration=prior,apply_acknowledged=True,errors=[])
    audit=dict(policy=refresh.POLICY,spec=deepcopy(refresh.SPEC),completed=True,model_written=True,model_write_requested=True,errors=[],
        initial_calibration_sequence=1,update_calibration_sequence=2,source_event_sequence=1,
        source_expected=before,old_model=deepcopy(prior['measured_object_in_hand_pose']),original_reference=deepcopy(prior['reference']),
        proposal=deepcopy(value),correction=refresh.correction(prior,value),settling=settling,settling_event_index=0,
        lift_timing_index=0,lift_step_index=0,budget_admitted_at=10.,remaining_original_budget_s=remaining)
    clock[0]=12.;budget.finish(False)
    return dict(post_lift_refresh_policy=refresh.POLICY,post_lift_refresh_spec=deepcopy(refresh.SPEC),
        post_lift_refresh_events=[audit],payload_contact_events=[initial,updated],payload_settling_events=[settling],
        loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',owned_attachment_calibration_policy=prior['policy'],
        calibration_sampling_policy='shared_measured_fk_sampling_v2',payload_settling_policy='shared_payload_settling_reset_v2',
        execute_trajectories=True,visualize_only_execution=False,use_ompl_for_place=True,use_cartesian_pre_place_transfer=False,
        arm_timing_events=[dict(step='cartesian_lift',executed=True,controller_commanded=True,error_code=1,errors=[],source_observed=before)],
        steps=[dict(step='cartesian_lift',success=True)],computation_budget=budget.snapshot(),final_state='FAILED')


@pytest.mark.parametrize('calibrated',[False,True])
def test_completed_model_update_can_be_replayed_without_promoting_failed_task(calibrated):
    task=readback_fixture()
    if calibrated:
        task.update(enable_calibrated_suffix=True,enable_lazy_pregrasp=True,enable_continuous_loaded_descent=True,
                    loaded_reverse_branch_policy='none',use_cartesian_pre_place_transfer=True)
    before=deepcopy(task)
    assert refresh.readback_errors(task)==[]
    assert task==before and task['final_state']=='FAILED'


@pytest.mark.parametrize('fault',('reference','source','goal_route','model','budget','timing_index','settling_index',
    'step','executed','ack','errors','proposal','settling','time','count'))
def test_independent_refresh_readback_rejects_changed_evidence(fault):
    task=readback_fixture();audit=task['post_lift_refresh_events'][0]
    if fault=='reference':audit['original_reference']['captured_monotonic_s']+=.01
    elif fault=='source':audit['source_event_sequence']=3
    elif fault=='goal_route':task['use_cartesian_pre_place_transfer']=True
    elif fault=='model':audit['old_model']['position']['x']+=.001
    elif fault=='budget':audit['remaining_original_budget_s']=40.
    elif fault=='timing_index':audit['lift_timing_index']=-1
    elif fault=='settling_index':audit['settling_event_index']=True
    elif fault=='step':task['steps'][0]['success']=False
    elif fault=='executed':task['arm_timing_events'][0]['executed']=False
    elif fault=='ack':task['payload_contact_events'][1]['apply_acknowledged']=False
    elif fault=='errors':audit['errors']=['refused']
    elif fault=='proposal':audit['proposal']['probe']['delta_m']+=.01
    elif fault=='settling':audit['settling']['accepted']=False
    elif fault=='time':task['payload_contact_events'][1]['started_monotonic_s']=9.
    else:task['post_lift_refresh_events'].append(deepcopy(audit))
    assert refresh.readback_errors(task)


def test_observation_and_update_time_cannot_be_hidden_in_controller_exclusion():
    task=readback_fixture();clock=[0.];budget=ComputationBudget(lambda:clock[0]);budget.start()
    clock[0]=10.;budget.admit('post_lift_owned_refresh')
    clock[0]=10.1;budget.pause_controller('invalid_refresh_exclusion')
    clock[0]=11.2;budget.resume_controller('invalid_refresh_exclusion',True)
    clock[0]=12.;budget.finish(False);task['computation_budget']=budget.snapshot()
    assert refresh.readback_errors(task)
