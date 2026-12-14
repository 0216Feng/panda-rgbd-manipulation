from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from moveit_msgs.msg import PlanningScene,RobotState,CollisionObject,AttachedCollisionObject
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
from shape_msgs.msg import SolidPrimitive
from rosidl_runtime_py.set_message import set_message_fields

from panda_manipulation import endpoint_survey as survey
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import phase_acm
from panda_manipulation.prediction_source_contract import POLICY as SOURCE
from test_computation_budget import budget_fixture
from test_upright_grasp import payload


class Node:
    def finish_failed(self,reason):
        self.failures.append(reason);self.active=False
        self.computation_budget.finish(False)


def fixture(valid_seeds=None):
    data=payload();n=Node();n.__dict__.update(deepcopy(survey.REQUIRED))
    n.active=True;n.failures=[];n.calls=[];n.computation_budget,clock=budget_fixture()
    n.endpoint_survey_policy=survey.POLICY;n.endpoint_survey_spec=deepcopy(survey.SPEC)
    n.endpoint_survey_session=None;n.endpoint_survey_inventory=None;n.endpoint_survey_screen=[]
    n.endpoint_survey_initial_joint_state=None;n.endpoint_survey_dimensions=None
    n.endpoint_survey_reports=[];n.endpoint_survey_completed=False;n.endpoint_survey_action_block_events=[]
    n.arm_timing_events=[];n.gripper_command_history=[];n.open_reverse_branch_search_count=0
    n.loaded_reverse_probe_audits=[];n.owned_attachment_calibration_count=0;n.private_prediction_events=[]
    n.shared_grasp_contract=data['shared_grasp_contract']
    n.grasp_candidate_prevalidation_candidates=[(c['orientation_yaw_offset_deg'],deepcopy(c)) for c in data['candidates']]
    n.grasp_candidate_prevalidation_start_state=RobotState()
    n.grasp_candidate_prevalidation_start_state.joint_state.name=survey.ARM+survey.FINGERS
    n.grasp_candidate_prevalidation_start_state.joint_state.position=survey.HOME+[.04,.04]
    def home():
        state=RobotState();state.joint_state.name=survey.ARM;state.joint_state.position=survey.HOME
        return state
    n.fixed_home_state=home;n.group_name='panda_arm';n.end_effector_link='panda_hand'
    n.gripper_closed_position=.024;n.place_object_clearance_m=.008
    scene=PlanningScene();box=CollisionObject(id='target_cube');box.header.frame_id='world'
    box.pose.orientation.w=1.;box.primitives=[SolidPrimitive(type=1,dimensions=[.05,.05,.08])]
    box.primitive_poses=[deepcopy(box.pose)];scene.world.collision_objects=[box]
    set_message_fields(scene.allowed_collision_matrix,phase_acm(dict(entry_names=['panda_hand'],
        entry_values=[dict(enabled=[False])],default_entry_names=[],default_entry_values=[]),'READY_WORLD'))
    n.payload_contact_session=NS(phase='READY_WORLD',busy=False,expected=scene_snapshot(scene),
        events=[dict(sequence=1,phase='READY_WORLD',apply_acknowledged=True,errors=[],expected=scene_snapshot(scene))])
    n.precheck_scene_client=object();n.payload_prediction_client=object()
    def service(client,query,success,failed,timeout_s=10.):
        n.calls.append(query)
        if client is n.precheck_scene_client:success(NS(scene=scene));return
        current=n.endpoint_survey_session
        valid=(valid_seeds or {}).get(current.face)==current.seed
        response=EvaluatePayloadPrediction.Response(valid=valid,fraction=1. if valid else 0.,wall_time_s=.01)
        response.reason='private scene prediction validated; not executed' if valid else 'private collision-aware IK failed'
        response.error_code.val=1 if valid else -31
        response.source_acquisition=SOURCE;response.source_snapshot_received=True;response.source_is_diff=False
        response.source_components=1023;response.source_acquisition_wall_s=.001;response.failure_stage='' if valid else 'ik'
        response.source_scope=deepcopy(scene);predicted=PlanningScene()
        set_message_fields(predicted.allowed_collision_matrix,phase_acm(scene_snapshot(scene)['allowed_collision_matrix'],'ATTACHED_DESCENT'))
        response.solution=deepcopy(query.start_state)
        response.solution.attached_collision_objects=[AttachedCollisionObject(link_name='panda_hand',object=deepcopy(query.payload))]
        predicted.robot_state=deepcopy(response.solution);response.predicted_scope=predicted
        response.ik_diagnostics_available=True;response.ik_validity_checks=3
        response.ik_collision_rejections=2 if valid else 3
        response.ik_first_collision_body_a='panda_link5';response.ik_first_collision_body_b='static_auxiliary_obstacle'
        response.ik_first_collision_joint_names=survey.ARM
        values=dict(zip(query.start_state.joint_state.name,query.start_state.joint_state.position))
        response.ik_first_collision_joint_positions=[values[k] for k in survey.ARM]
        clock[0]+=.01;success(response)
    n.call_place_precheck_service=service
    return n,clock,scene


def result(n):
    keys=list(survey.REQUIRED)+['endpoint_survey_policy','endpoint_survey_spec','endpoint_survey_inventory',
        'endpoint_survey_screen','endpoint_survey_dimensions','endpoint_survey_initial_joint_state',
        'endpoint_survey_reports','endpoint_survey_completed','endpoint_survey_action_block_events',
        'arm_timing_events','gripper_command_history','open_reverse_branch_search_count','loaded_reverse_probe_audits',
        'owned_attachment_calibration_count','private_prediction_events','shared_grasp_contract','place_object_clearance_m']
    value={key:deepcopy(getattr(n,key)) for key in keys}
    value.update(final_state='FAILED',failure_reason=n.failures[-1],computation_budget=n.computation_budget.snapshot(),
        private_prediction_source_policy=SOURCE,payload_contact_events=deepcopy(n.payload_contact_session.events))
    return value


def test_all_original_faces_get_at_most_three_typed_ik_rejections_without_motion():
    n,_,_=fixture();before=deepcopy(n.grasp_candidate_prevalidation_candidates)
    survey.Survey(n).start()
    assert len(n.calls)==13 and len(n.private_prediction_events)==12
    assert n.endpoint_survey_completed and n.failures==[survey.STOP]
    assert n.grasp_candidate_prevalidation_candidates==before
    assert survey.readback_errors(result(n))==[]
    assert not n.arm_timing_events and not n.gripper_command_history


@pytest.mark.parametrize('seeds',[{0:0,1:0,2:0,3:0},{0:2,2:1},{1:1,3:2}])
def test_valid_face_stops_its_seed_search_but_does_not_claim_task_or_path_success(seeds):
    n,_,_=fixture(seeds);survey.Survey(n).start();value=result(n)
    assert value['final_state']=='FAILED' and survey.readback_errors(value)==[]
    expected=sum(seeds.get(face,2)+1 for face in range(4))
    assert len(n.private_prediction_events)==expected
    for face,report in enumerate(n.endpoint_survey_reports):
        assert len(report['attempts'])==seeds.get(face,2)+1
        if face in seeds:assert report['attempts'][-1]['endpoint_valid'] is True


@pytest.mark.parametrize('damage',list(survey.REQUIRED)+['dimensions','inventory','phase','busy','budget','fingers'])
def test_admission_or_source_geometry_refusal_never_sends_ik(damage):
    n,clock,scene=fixture()
    if damage in survey.REQUIRED:
        value=getattr(n,damage);setattr(n,damage,not value if type(value) is bool else 'different')
    elif damage=='dimensions':scene.world.collision_objects[0].primitives[0].dimensions[2]=.09
    elif damage=='inventory':n.grasp_candidate_prevalidation_candidates.pop()
    elif damage=='phase':n.payload_contact_session.phase='APPROACH_WORLD'
    elif damage=='busy':n.payload_contact_session.busy=True
    elif damage=='budget':clock[0]=42.
    else:n.gripper_closed_position=0.
    survey.Survey(n).start()
    assert n.failures and not n.private_prediction_events and not n.endpoint_survey_completed


def test_second_start_cannot_duplicate_a_pending_scene_request():
    n,_,_=fixture();calls=[]
    n.call_place_precheck_service=lambda *args,**kwargs:calls.append(args)
    first=survey.Survey(n);first.start();survey.Survey(n).start()
    assert len(calls)==1 and n.failures and not n.private_prediction_events


@pytest.mark.parametrize('damage',['transport','source','diagnostic'])
def test_source_or_evidence_failure_cannot_consume_another_geometric_seed(damage):
    n,_,_=fixture();original=n.call_place_precheck_service
    def service(client,query,success,failed,timeout_s=10.):
        if client is n.precheck_scene_client:return original(client,query,success,failed,timeout_s)
        if damage=='transport':failed('transport timeout');return
        def corrupt(response):
            if damage=='source':response.failure_stage='source_snapshot'
            else:response.ik_validity_checks=1
            success(response)
        return original(client,query,corrupt,failed,timeout_s)
    n.call_place_precheck_service=service;survey.Survey(n).start()
    assert len(n.private_prediction_events)==1 and n.failures and not n.endpoint_survey_completed
    assert len(n.endpoint_survey_reports[0]['attempts'])==1


def test_ready_phase_change_before_next_seed_stops_new_prediction_work():
    n,_,_=fixture();original=n.call_place_precheck_service
    def service(client,query,success,failed,timeout_s=10.):
        if client is n.precheck_scene_client:return original(client,query,success,failed,timeout_s)
        def changed(response):
            n.payload_contact_session.phase='APPROACH_WORLD';success(response)
        return original(client,query,changed,failed,timeout_s)
    n.call_place_precheck_service=service;survey.Survey(n).start()
    assert len(n.private_prediction_events)==1 and n.failures and not n.endpoint_survey_completed


def test_foreign_pending_callback_fails_without_advancing_or_sending():
    n,_,_=fixture();held=[];original=n.call_place_precheck_service
    def service(client,query,success,failed,timeout_s=10.):
        if client is n.precheck_scene_client:return original(client,query,success,failed,timeout_s)
        held.append((success,failed))
    n.call_place_precheck_service=service;instance=survey.Survey(n);instance.start()
    assert len(held)==1
    assert instance.consume({}) is False
    assert n.failures and len(n.private_prediction_events)==1 and not n.endpoint_survey_completed


@pytest.mark.parametrize('field,value',[('endpoint_survey_inventory',[]),('endpoint_survey_screen',[{}]),
    ('endpoint_survey_dimensions',[]),('endpoint_survey_initial_joint_state',{}),('endpoint_survey_action_block_events',[{}])])
def test_unrequested_partial_observations_are_not_legacy_empty_data(field,value):
    assert survey.readback_errors(dict(endpoint_survey_policy='none',**{field:value}))


@pytest.mark.parametrize('damage',['policy','spec','bool_index','geometry','dimension','initial','face','candidate',
    'seed','sequence','duplicate','mode','phase','goal','seed_joints','fingers','payload','touch','remaining',
    'diagnostics','promoted','truncated','completed','success','motion','blocked_action','model','budget_reset'])
def test_independent_replay_rejects_tampering(damage):
    n,_,_=fixture();survey.Survey(n).start();value=result(n)
    face=value['endpoint_survey_reports'][0];report=face['attempts'][0];event=value['private_prediction_events'][0]
    if damage=='policy':value['endpoint_survey_policy']='unknown'
    elif damage=='spec':value['endpoint_survey_spec']['maximum_queries']=13
    elif damage=='bool_index':value['endpoint_survey_spec']['admitted_indices'][0]=False
    elif damage=='geometry':value['endpoint_survey_inventory'][0]['grasp_pose']['position']['x']+=.001
    elif damage=='dimension':value['endpoint_survey_dimensions'][0]=.06
    elif damage=='initial':value['endpoint_survey_initial_joint_state']['position'][0]+=.01
    elif damage=='face':face['inventory_index']=2
    elif damage=='candidate':face['candidate_id']='other'
    elif damage=='seed':report['seed_index']=2
    elif damage=='sequence':report['private_prediction_sequence']=100
    elif damage=='duplicate':face['attempts'][1]['private_prediction_sequence']=1
    elif damage=='mode':event['request']['mode']=event['mode']=1
    elif damage=='phase':event['request']['phase']='ATTACHED_TRANSFER'
    elif damage=='goal':event['request']['waypoints'][0]['position']['x']+=.001
    elif damage=='seed_joints':event['request']['start_state']['joint_state']['position'][0]+=.01
    elif damage=='fingers':event['request']['start_state']['joint_state']['position'][-1]=0.
    elif damage=='payload':event['request']['payload']['primitive_poses'][0]['position']['z']+=.001
    elif damage=='touch':event['request']['start_state']['attached_collision_objects'][0]['touch_links']=['panda_hand']
    elif damage=='remaining':report['remaining_original_budget_s']+=1.
    elif damage=='diagnostics':event['ik_diagnostics']['collision_rejections']=4
    elif damage=='promoted':report['endpoint_valid']=True
    elif damage=='truncated':value['endpoint_survey_reports'].pop()
    elif damage=='completed':value['endpoint_survey_completed']=1
    elif damage=='success':value['final_state']='SUCCESS'
    elif damage=='motion':value['arm_timing_events']=[{}]
    elif damage=='blocked_action':value['endpoint_survey_action_block_events']=[{}]
    elif damage=='model':value['owned_attachment_calibration_count']=1
    else:value['computation_budget']['limit_s']=80.
    assert survey.readback_errors(value)


@pytest.mark.parametrize('damage',['names','nonfinite','finger','attachment','extra_seed'])
def test_valid_endpoint_requires_actual_solution_payload_and_no_extra_seed(damage):
    n,_,_=fixture({0:0,1:0,2:0,3:0});survey.Survey(n).start();value=result(n)
    report=value['endpoint_survey_reports'][0]['attempts'][0]
    if damage=='names':report['solution_joint_names'][-1]='foreign'
    elif damage=='nonfinite':report['solution_joint_positions'][0]=float('nan')
    elif damage=='finger':report['solution_joint_positions'][-1]=0.
    elif damage=='attachment':report['solution_attachments']=[]
    else:value['endpoint_survey_reports'][0]['attempts'].append(deepcopy(report))
    assert survey.readback_errors(value)


@pytest.mark.parametrize('backend',['python','native'])
def test_normal_manipulation_reader_cannot_admit_survey_as_qualification(backend):
    from panda_manipulation import execution_profiles as profiles
    config=dict(endpoint_survey_policy=survey.POLICY)
    assert 'never manipulation qualification' in profiles.readback_errors(config,config,backend,profiles.FULL_RESET)[0]


def test_source_purpose_is_distinct_and_never_qualification():
    from panda_manipulation import endpoint_survey_probe as probe,private_loaded_probe as original
    import capture_controlled_rgbd_snapshot as capture
    old=original.plan('a'*40,'1'*32);before=deepcopy(old);new=probe.plan('a'*40,'1'*32)
    binding=capture.planned_source_binding(new,new['body']['sources'][0]['scene_id'],'a'*40)
    assert old==before and new['plan_id']!=old['plan_id']
    assert binding['endpoint_survey_spec']==survey.SPEC and binding['manipulation_action_forbidden'] is True
    assert binding['qualification_input_allowed'] is False


def test_incomplete_cli_survey_request_is_refused_before_any_capture(monkeypatch,tmp_path,capsys):
    import sys
    import run_shared_hand_python_smoke as collector
    out=tmp_path/'not_created'
    monkeypatch.setattr(sys,'argv',['probe','--output-dir',str(out),'--endpoint-survey-policy',survey.POLICY])
    monkeypatch.setattr(collector.physics,'run_trial',lambda *a,**k:pytest.fail('capture dispatched by incomplete survey request'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'endpoint survey requires' in capsys.readouterr().err
    assert not out.exists()


@pytest.mark.parametrize('field',['loaded_reverse_execution_audits','payload_settling_events',
    'post_lift_refresh_events','numeric_planning_calls'])
def test_unrelated_model_or_planning_work_invalidates_readonly_scope(field):
    n,_,_=fixture();survey.Survey(n).start();value=result(n);value[field]=[{}]
    assert survey.readback_errors(value)


def test_no_extra_global_contact_phase_transaction_is_permitted():
    n,_,_=fixture();survey.Survey(n).start();value=result(n)
    value['payload_contact_events'].append(deepcopy(value['payload_contact_events'][0]))
    assert survey.readback_errors(value)
