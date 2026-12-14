from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from panda_manipulation.loaded_placement_margin import POLICY,SCOPE,SPEC,grade,observation_errors,readback_errors


def measurement(distance=.01,available=True):
    return dict(available=available,distance_m=distance if available else 0.,scope=SCOPE if available else '',
                robot_body='panda_hand' if available else '',world_object='static_auxiliary_obstacle' if available else '')


@pytest.mark.parametrize('distance,passed',[(.0049,False),(.005,True),(.01,True)])
def test_candidate_margin_is_stricter_without_modifying_the_measurement(distance,passed):
    value=measurement(distance);before=deepcopy(value)
    assert observation_errors(value,True,True,1,'ATTACHED_DESCENT')==[]
    assert grade(value)['passed'] is passed and value==before


@pytest.mark.parametrize('requested,valid',[(False,True),(False,False),(True,False)])
def test_unavailable_clearance_does_not_claim_an_observation(requested,valid):
    assert not observation_errors(measurement(available=False),requested,valid,1,'ATTACHED_DESCENT')


@pytest.mark.parametrize('damage',['missing','unsolicited','nan','bool','penetration','scope','body','world','mode','phase','invented'])
def test_metric_identity_and_presence_cannot_be_replaced_by_a_valid_label(damage):
    value=measurement();requested=True;mode=1;phase='ATTACHED_DESCENT'
    if damage=='missing':value=measurement(available=False)
    elif damage=='unsolicited':requested=False
    elif damage=='nan':value['distance_m']=float('nan')
    elif damage=='bool':value['distance_m']=True
    elif damage=='penetration':value['distance_m']=-.001
    elif damage=='scope':value['scope']='all_robot'
    elif damage=='body':value['robot_body']='unknown'
    elif damage=='world':value['world_object']=''
    elif damage=='mode':mode=2
    elif damage=='phase':phase='ATTACHED_TRANSFER'
    else:value['available']=False
    assert observation_errors(value,requested,True,mode,phase)


def task_fixture():
    events=[]
    def check(distance,index,stage=None):
        value=measurement(distance)
        events.append(dict(sequence=index,request=dict(measure_palm_goal_clearance=True),palm_goal_clearance=value,
                           source_acquisition_report=dict(valid=True),mode=1,phase='ATTACHED_DESCENT'))
        return dict(stage=f'descent_{index if stage is None else stage}',private_prediction_sequence=index,
                    loaded_goal_margin=grade(deepcopy(value)),success=distance>=.005)
    rejected=dict(candidate_id='yaw0',loaded_path_valid=False,loaded_path_checks=[check(.001,1)])
    selected=dict(candidate_id='yaw90',loaded_path_valid=True,loaded_path_checks=[check(.02,i,i-1) for i in range(2,5)])
    return dict(final_state='SUCCESS',loaded_placement_margin_policy=POLICY,loaded_placement_margin_spec=deepcopy(SPEC),
        selected_grasp_candidate_id='yaw90',place_descent_stage_count=3,private_prediction_events=events,
        grasp_candidate_prevalidation_results=[rejected,selected])


def test_independent_readback_keeps_rejected_candidates_and_binds_selected_full_descent():
    task=task_fixture();before=deepcopy(task)
    assert readback_errors(task)==[] and task==before
    assert len(task['grasp_candidate_prevalidation_results'])==2


@pytest.mark.parametrize('damage',['policy','spec','selected','drop_stage','promote','measurement','sequence','request','labels','stage_order'])
def test_replayed_selection_cannot_hide_low_margin_or_missing_coverage(damage):
    task=task_fixture();result=task['grasp_candidate_prevalidation_results'][1]
    if damage=='policy':task['loaded_placement_margin_policy']='unknown'
    elif damage=='spec':task['loaded_placement_margin_spec']['minimum_margin_m']=0.
    elif damage=='selected':task['selected_grasp_candidate_id']='missing'
    elif damage=='drop_stage':result['loaded_path_checks'].pop()
    elif damage=='promote':task['grasp_candidate_prevalidation_results'][0]['loaded_path_valid']=True
    elif damage=='measurement':task['private_prediction_events'][1]['palm_goal_clearance']['distance_m']=.001
    elif damage=='sequence':result['loaded_path_checks'][0]['private_prediction_sequence']=0
    elif damage=='request':task['private_prediction_events'][1]['request']['measure_palm_goal_clearance']=False
    elif damage=='labels':result['loaded_path_checks'][0]['loaded_goal_margin']['passed']=False
    else:result['loaded_path_checks'][0]['stage']='descent_2'
    assert readback_errors(task)


@pytest.mark.parametrize('distance,passes',[(.001,False),(.01,True)])
def test_actual_loaded_lookahead_requests_margin_and_filters_before_acceptance(monkeypatch,distance,passes):
    from moveit_msgs.msg import AttachedCollisionObject,CollisionObject,RobotState
    from panda_manipulation.loaded_path_precheck import LoadedPathPrecheck
    from panda_manipulation import payload_prediction
    from test_loaded_path_precheck import Fixture,pose
    from panda_manipulation_cpp.srv import EvaluatePayloadPrediction
    node=Fixture();node.payload_contact_policy='shared_payload_contacts_v1';node.loaded_placement_margin_policy=POLICY
    state=RobotState();state.joint_state.name=[f'panda_joint{i}' for i in range(1,8)]
    state.joint_state.position=[0.]*7
    state.attached_collision_objects=[AttachedCollisionObject(object=CollisionObject(id='target_cube'))]
    check=LoadedPathPrecheck(node,{},state,lambda *args:node.outcomes.append(args));check.state=state
    monkeypatch.setattr(payload_prediction,'prediction_request',lambda *args,**kwargs:EvaluatePayloadPrediction.Request())
    calls=[]
    def predict(n,query,report,complete,failed):
        assert query.measure_palm_goal_clearance is True
        complete(NS(fraction=1.,error_code=NS(val=1),trajectory=node.trajectory(state),palm_goal_clearance_available=True,
            palm_goal_clearance_m=distance,palm_goal_clearance_scope=SCOPE,palm_goal_clearance_robot_body='panda_hand',
            palm_goal_clearance_world_object='static_auxiliary_obstacle'))
    monkeypatch.setattr(payload_prediction,'call_prediction',predict)
    check.cartesian('descent_1',pose(.45,-.08,.2),lambda:calls.append('accepted'))
    assert bool(calls) is passes
    assert check.checks[0]['loaded_goal_margin']['passed'] is passes
    if not passes:assert node.outcomes[0][0] is False and 'nominal loaded goal margin' in node.outcomes[0][2]
