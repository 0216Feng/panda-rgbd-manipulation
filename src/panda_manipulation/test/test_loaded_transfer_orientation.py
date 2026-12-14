from copy import deepcopy
from types import SimpleNamespace as NS
from math import pi

import pytest
from moveit_msgs.msg import MotionPlanRequest
from panda_manipulation_cpp.srv import RetimeArmTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from panda_manipulation import loaded_transfer_orientation as policy


def goal():return dict(frame_id='panda_link0',position=dict(x=.25,y=-.4,z=.27),orientation=dict(x=1.,y=0.,z=0.,w=0.))


def node():return NS(constrain_loaded_transfer_orientation=True,loaded_reverse_branch_policy='private_loaded_reverse_seed_v1')


def test_constraint_uses_base_rotation_vector_bounded_xy_and_free_yaw():
    value=policy.constraint(goal());item=value.orientation_constraints[0]
    assert value.name==policy.POLICY and item.header.frame_id=='panda_link0' and item.link_name=='panda_hand'
    assert item.parameterization==item.ROTATION_VECTOR and item.weight==1.
    assert item.absolute_x_axis_tolerance==item.absolute_y_axis_tolerance==.05
    assert item.absolute_z_axis_tolerance==pi


@pytest.mark.parametrize('key', ['enabled', 'watch_policy', 'selection_policy'])
@pytest.mark.parametrize('profile',[policy.TIGHT_Y_PROFILE,policy.TIGHT_Y_YAW_PROFILE])
def test_tight_attitude_diagnostic_rejects_incompatible_profiles(key,profile):
    values=dict(enabled=True,watch_policy='owned_loaded_transfer_watch_v1',
                selection_policy='diagnostic_fixed_upright_yaw0_v1')
    assert policy.validate_profile(profile,**values)==profile
    values[key]=False if key=='enabled' else 'none'
    with pytest.raises(ValueError):policy.validate_profile(profile,**values)


@pytest.mark.parametrize('profile,baseline_profile,axis,new,old',[
    (policy.TIGHT_Y_PROFILE,policy.NOMINAL_PROFILE,'y',.03,.05),
    (policy.TIGHT_Y_YAW_PROFILE,policy.TIGHT_Y_PROFILE,'z',.10,pi),
])
def test_tight_attitude_diagnostic_changes_one_axis_for_plan_and_retiming(profile,baseline_profile,axis,new,old):
    actual=node();actual.loaded_transfer_tilt_profile=profile
    request=MotionPlanRequest();metadata=policy.apply(actual,'transfer',request,goal())
    tightened=request.path_constraints.orientation_constraints[0]
    field=f'absolute_{axis}_axis_tolerance'
    assert metadata['tilt_profile']==profile and getattr(tightened,field)==new
    baseline=policy.constraint(goal(),baseline_profile)
    assert getattr(baseline.orientation_constraints[0],field)==old
    setattr(baseline.orientation_constraints[0],field,new)
    assert request.path_constraints==baseline
    actual.private_loaded_execution=NS(anchor=dict(pre_place=goal()),audit=dict(whole_suffix_passed=True))
    timed=RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER')
    assert policy.retime_request(actual,'ompl_to_pre_place',timed)==metadata
    assert request.path_constraints==timed.path_constraints
    task=dict(constrain_loaded_transfer_orientation=True,loaded_transfer_tilt_profile=profile,
        loaded_transfer_watch_policy='owned_loaded_transfer_watch_v1',grasp_selection_policy='diagnostic_fixed_upright_yaw0_v1',
        loaded_reverse_branch_policy=actual.loaded_reverse_branch_policy,private_prediction_events=[],
        loaded_reverse_execution_audits=[dict(anchor=dict(pre_place=goal()),branches=[])],
        arm_timing_events=[dict(step='ompl_to_pre_place',loaded_transfer_orientation=metadata,path_constraints_checked=True)],
        final_state='FAILED')
    assert policy.readback_errors(task)==[]
    task['arm_timing_events'][0]['loaded_transfer_orientation']['constraints']['orientation_constraints'][0][field]=old
    assert policy.readback_errors(task)


@pytest.mark.parametrize('fault',['frame','zero','nan','nonunit'])
def test_invalid_goals_fail_closed(fault):
    target=goal()
    if fault=='frame':target['frame_id']='camera'
    elif fault=='zero':target['orientation']['x']=0.
    elif fault=='nan':target['orientation']['x']=float('nan')
    else:target['orientation']['x']=2.
    with pytest.raises(ValueError):policy.constraint(target)


@pytest.mark.parametrize('enabled,stage',[(False,'transfer'),(True,'home'),(True,'retreat')])
def test_defaults_and_other_stages_untouched(enabled,stage):
    actual=node();actual.constrain_loaded_transfer_orientation=enabled
    request=MotionPlanRequest();before=deepcopy(request)
    assert policy.apply(actual,stage,request,goal()) is None and request==before


def evidence():
    actual=node();request=MotionPlanRequest();metadata=policy.apply(actual,'transfer',request,goal())
    report=dict(stage='transfer',success=True,loaded_transfer_orientation=metadata,private_prediction_sequence=1)
    event=dict(sequence=1,mode=2,phase='ATTACHED_TRANSFER',request=dict(mode=2,
        motion_plan_request=message_to_ordereddict(request)))
    task=dict(constrain_loaded_transfer_orientation=True,loaded_reverse_branch_policy=actual.loaded_reverse_branch_policy,
        private_prediction_events=[event],loaded_reverse_execution_audits=[dict(anchor=dict(pre_place=goal()),
        branches=[dict(checks=[report])])],arm_timing_events=[],final_state='FAILED')
    return actual,request,metadata,task


def test_plan_provenance_and_final_retiming_request_keep_same_constraint():
    actual,request,metadata,task=evidence()
    assert policy.readback_errors(task)==[]
    actual.private_loaded_execution=NS(anchor=dict(pre_place=goal()),audit=dict(whole_suffix_passed=True))
    timed=RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER')
    assert policy.retime_request(actual,'ompl_to_pre_place',timed)==metadata
    assert timed.path_constraints==request.path_constraints
    task['arm_timing_events']=[dict(step='ompl_to_pre_place',loaded_transfer_orientation=metadata,path_constraints_checked=True)]
    assert policy.readback_errors(task)==[]
    task['arm_timing_events'][0]['path_constraints_checked']=False
    assert policy.readback_errors(task)


@pytest.mark.parametrize('fault',['flag','tolerance','request','sequence','coverage','target'])
def test_reader_refuses_unrequested_or_unbound_constraints(fault):
    _,_,_,task=evidence();report=task['loaded_reverse_execution_audits'][0]['branches'][0]['checks'][0]
    if fault=='flag':task['constrain_loaded_transfer_orientation']=False
    elif fault=='tolerance':report['loaded_transfer_orientation']['constraints']['orientation_constraints'][0]['absolute_x_axis_tolerance']=.2
    elif fault=='request':task['private_prediction_events'][0]['request']['motion_plan_request']['path_constraints']['orientation_constraints']=[]
    elif fault=='sequence':report['private_prediction_sequence']=5
    elif fault=='coverage':task['loaded_reverse_execution_audits']=[]
    else:task['loaded_reverse_execution_audits'][0]['anchor']['pre_place']['orientation']['x']=.99
    assert policy.readback_errors(task)


def test_retiming_without_complete_measured_suffix_is_refused():
    actual=node();actual.private_loaded_execution=NS(audit=dict(whole_suffix_passed=False))
    with pytest.raises(ValueError):policy.retime_request(actual,'ompl_to_pre_place',RetimeArmTrajectory.Request(phase='ATTACHED_TRANSFER'))


def test_existing_path_constraints_cannot_be_overwritten():
    actual=node();request=MotionPlanRequest();request.path_constraints=policy.constraint(goal())
    with pytest.raises(ValueError):policy.apply(actual,'transfer',request,goal())


def test_actual_loaded_plan_dispatch_carries_constraints(monkeypatch):
    from panda_manipulation.loaded_path_precheck import LoadedPathPrecheck
    from panda_manipulation import payload_prediction
    from test_private_loaded_reverse import fixture
    from test_loaded_transfer_length_bound import joint_request
    actual,state,_,_=fixture(monkeypatch)
    actual.constrain_loaded_transfer_orientation=True
    actual.make_joint_motion_plan_request=joint_request
    actual.grasp_prevalidation_planner_id=lambda:'RRTConnectkConfigDefault'
    pending=[];monkeypatch.setattr(payload_prediction,'call_prediction',lambda *args:pending.append(args))
    trial=LoadedPathPrecheck(actual,{},state,lambda *args:None);trial.state=state
    trial.plan('transfer',goal(),lambda:None,4.5,joint_target=[0.]*7)
    assert len(pending)==1 and not actual.failures
    query=pending[0][1]
    assert query.motion_plan_request.path_constraints==policy.constraint(goal())
    assert trial.checks[0]['loaded_transfer_orientation']['policy']==policy.POLICY


@pytest.mark.parametrize('acknowledged',[False,True])
def test_actual_final_retiming_callback_blocks_unchecked_constraint(acknowledged):
    from test_virtual_gripper_state import method
    from test_shared_arm_timing import fixture as timing_fixture
    from test_payload_prediction import fixture as scene_fixture
    request,response=timing_fixture();scene_node,_,scene_response=scene_fixture('ATTACHED_TRANSFER')
    actual=node();actual.active=True
    actual.payload_contact_session=scene_node.payload_contact_session
    actual.payload_contact_session.phase='ATTACHED_TRANSFER'
    from panda_manipulation.payload_contact_session import scene_snapshot
    actual.payload_contact_session.expected=scene_snapshot(scene_response.predicted_scope)
    response.source_scope=scene_response.predicted_scope
    response.path_constraints_checked=acknowledged
    actual.arm_timing_events=[];actual.arm_timing_approved={};actual.arm_retime_client='retime'
    actual.private_loaded_execution=NS(anchor=dict(pre_place=goal()),audit=dict(whole_suffix_passed=True))
    pending=[];failed=[];executed=[]
    actual.finish_failed=failed.append
    actual.call_place_precheck_service=lambda *args,**kw:pending.append(args)
    actual.handle_successful_trajectory=lambda *args,**kw:executed.append(args)
    method('retime_arm_command')(actual,'ompl_to_pre_place','pre_place_pose',request.trajectory,'',lambda:None,None,None)
    assert len(pending)==1 and pending[0][1].path_constraints==policy.constraint(goal())
    pending[0][2](response)
    assert bool(executed) is acknowledged and bool(failed) is (not acknowledged)


def test_cli_refuses_unprotected_loaded_orientation(monkeypatch,tmp_path,capsys):
    import sys
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
        '--constrain-loaded-transfer-orientation'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unprotected orientation launched'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'loaded orientation constraint requires' in capsys.readouterr().err


@pytest.mark.parametrize('sparse,corridor,bounded',[(False,False,False),(True,False,False),(True,True,False),(True,False,True)])
def test_orientation_option_reaches_launch(monkeypatch,tmp_path,sparse,corridor,bounded):
    import run_gazebo_physics_benchmark as runner
    from test_benchmark_telemetry import capture_launch
    from hashlib import sha256
    import panda_manipulation.controlled_target_snapshot as snapshot
    monkeypatch.setattr(runner,'stop_gazebo_world',lambda _:None)
    monkeypatch.setattr(snapshot,'load_snapshot',lambda _:dict(body=dict(world_sha256=sha256(runner.DEFAULT_WORLD_PATH.read_bytes()).hexdigest())))
    command=capture_launch(runner,monkeypatch,tmp_path,False,constrain_loaded_transfer_orientation=True,
        private_sparse_transfer_response=sparse,
        private_corridor_sampling=corridor,
        private_bounded_joint_search=bounded,
        loaded_reverse_branch_policy='private_loaded_reverse_seed_v1',arm_timing_policy='shared_arm_timing_v1',
        controlled_target_snapshot_file=str(tmp_path/'snapshot.json'),task_geometry_policy='shared_nominal_geometry_v1',
        start_scene_admission_policy='shared_start_scene_admission_v1',grasp_candidate_policy='shared_palm_v1',
        payload_contact_policy='shared_payload_contacts_v1',loaded_path_precheck=True,
        gripper_command_policy='shared_hand_goals_v1',gripper_execution_policy='shared_hand_execution_v1',
        require_clean_shutdown=True,observe_home_feedback=True)
    assert command.count('constrain_loaded_transfer_orientation:=true')==1
    assert command.count('private_sparse_transfer_response:=true')==int(sparse)
    assert command.count('private_corridor_sampling:=true')==int(corridor)
    assert command.count('private_bounded_joint_search:=true')==int(bounded)


@pytest.mark.parametrize('damage',[None,'false','text_true','projected','wrong_actor','missing_named','fake_factory','no_query'])
def test_actual_state_space_record_is_bound_to_request_planners(damage):
    import json
    record=dict(policy='private_orientation_joint_space_v1',configuration='panda_arm',manager_joint_value='1',
        joint_model_enforced=True,internal_factory_directly_observed=False)
    if damage=='false':record['joint_model_enforced']=False
    elif damage=='text_true':record['manager_joint_value']='true'
    elif damage=='projected':record['configuration']='wrong_group'
    elif damage=='fake_factory':record['internal_factory_directly_observed']=True
    actor='other_node' if damage=='wrong_actor' else 'payload_prediction_server'
    text='['+actor+'-11] [INFO] PANDA_PRIVATE_STATE_SPACE '+json.dumps(record)+'\n'
    if damage!='missing_named':
        item=dict(record,configuration='panda_arm[RRTConnectkConfigDefault]')
        text+='['+actor+'-11] [INFO] PANDA_PRIVATE_STATE_SPACE '+json.dumps(item)+'\n'
    request=dict(mode=2,request=dict(motion_plan_request=dict(planner_id='RRTConnectkConfigDefault',
        path_constraints=dict(orientation_constraints=[{}]))))
    task=dict(private_prediction_events=[] if damage=='no_query' else [request])
    report=policy.state_space_readback(text,task)
    assert report['verified'] is (damage is None)
    assert report['physical_success_awarded'] is False and report['internal_factory_directly_observed'] is False
