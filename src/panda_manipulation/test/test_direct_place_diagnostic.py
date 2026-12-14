from copy import deepcopy

import pytest

from panda_manipulation.placement_fallback import direct_retreat_readback
from panda_manipulation.placement_fallback import goal_endpoint_residual


def fixture():
    names = [f'panda_joint{i}' for i in range(1,8)] + ['panda_finger_joint1','panda_finger_joint2']
    request = dict(source_phase='ATTACHED_TRANSFER',phase='RELEASED_CLEARANCE',
        start_state=dict(joint_state=dict(name=names,position=[0.]*7+[.035,.035]),attached_collision_objects=[]),
        payload=dict(id='target_cube',header=dict(frame_id='world')),waypoints=[{}])
    event = dict(sequence=1,mode=1,source_phase='ATTACHED_TRANSFER',phase='RELEASED_CLEARANCE',
        request=request,source_validation_errors=[],source_acquisition_report=dict(source_snapshot_received=True),
        fraction=1.,errors=[])
    check = dict(stage='direct_place_retreat',executed=False,required_fraction=1.,success=True,
        release_finger_position_m=.035,private_prediction_sequence=1,fraction=1.,moveit_error_code=1)
    return dict(direct_place_diagnostic=True,use_ompl_for_place=True,use_cartesian_pre_place_transfer=False,
        pre_place_goal_requests=[],gripper_open_position=.035,placement_fallback_checks=[check],
        private_prediction_events=[event])


def test_bound_direct_released_query_passes_without_mutation():
    task=fixture(); before=deepcopy(task)
    report=direct_retreat_readback(task)
    assert not report['errors'] and report['changed_branch_exercised'] and report['changed_branch_completed']
    assert report['qualification'] is False and task==before


def recorded_fixture():
    task=fixture()
    target=dict(frame_id='panda_link0',position=dict(x=.45,y=-.08,z=.16),
        orientation=dict(x=0.,y=0.,z=0.,w=1.))
    position=dict(header=dict(frame_id='panda_link0'),link_name='panda_hand',
        constraint_region=dict(primitive_poses=[{k:deepcopy(target[k]) for k in ('position','orientation')}]))
    orientation=dict(header=dict(frame_id='panda_link0'),link_name='panda_hand',
        orientation=deepcopy(target['orientation']),**{f'absolute_{a}_axis_tolerance':.35 for a in 'xyz'})
    task['direct_place_goal_requests']=[dict(attempt=1,executed=False,target_hand_pose=deepcopy(target),
        request=dict(goal_constraints=[dict(position_constraints=[position],orientation_constraints=[orientation])]))]
    check=task['placement_fallback_checks'][0]
    actual=deepcopy(target);actual['position']['x']+=.002
    check.update(goal_attempt=1,target_hand_pose=target,actual_hand_pose=actual,
        goal_endpoint_residual=goal_endpoint_residual(target,actual))
    return task


def test_new_goal_record_and_fk_residual_are_bound_without_implying_physical_acceptance():
    task=recorded_fixture();report=direct_retreat_readback(task)
    assert not report['errors'] and report['changed_branch_completed']
    residual=task['placement_fallback_checks'][0]['goal_endpoint_residual']
    assert residual['translation_m']==pytest.approx(.002) and residual['rotation_rad']==0.
    assert residual['acceptance_gate_awarded'] is False


def test_current_collector_cannot_silently_downgrade_to_legacy_goal_evidence():
    assert direct_retreat_readback(fixture(),require_goal_records=True)['errors']
    assert not direct_retreat_readback(recorded_fixture(),require_goal_records=True)['errors']


@pytest.mark.parametrize('fault',['missing','attempt','bool_attempt','executed','target','residual',
    'raw_position','raw_orientation','raw_frame','raw_link','raw_tolerance','frame'])
def test_goal_or_fk_evidence_cannot_be_relabelled(fault):
    task=recorded_fixture();goal=task['direct_place_goal_requests'][0];check=task['placement_fallback_checks'][0]
    constraints=goal['request']['goal_constraints'][0]
    if fault=='missing':task['direct_place_goal_requests']=[]
    elif fault=='attempt':check['goal_attempt']=2
    elif fault=='bool_attempt':check['goal_attempt']=True
    elif fault=='executed':goal['executed']=True
    elif fault=='target':goal['target_hand_pose']['position']['x']+=.1
    elif fault=='residual':check['goal_endpoint_residual']['translation_m']=0.
    elif fault=='raw_position':constraints['position_constraints'][0]['constraint_region']['primitive_poses'][0]['position']['x']+=.1
    elif fault=='raw_orientation':constraints['orientation_constraints'][0]['orientation']['w']=.9
    elif fault=='raw_frame':constraints['orientation_constraints'][0]['header']['frame_id']='world'
    elif fault=='raw_link':constraints['orientation_constraints'][0]['link_name']='panda_link8'
    elif fault=='raw_tolerance':constraints['orientation_constraints'][0]['absolute_x_axis_tolerance']=True
    else:check['actual_hand_pose']['frame_id']='world'
    assert direct_retreat_readback(task)['errors']


def test_residual_rotation_is_sign_invariant_and_reports_radians():
    from math import sin,cos,pi
    target=recorded_fixture()['placement_fallback_checks'][0]['target_hand_pose']
    actual=deepcopy(target);actual['orientation']=dict(x=0.,y=0.,z=sin(pi/12),w=cos(pi/12))
    assert goal_endpoint_residual(target,actual)['rotation_rad']==pytest.approx(pi/6)
    actual['orientation']={k:-v for k,v in actual['orientation'].items()}
    assert goal_endpoint_residual(target,actual)['rotation_rad']==pytest.approx(pi/6)


@pytest.mark.parametrize('fault', ['route','preplace','count','sequence','bool_sequence','phase','request_phase',
    'attached','closed','missing_finger','nan_joint','world','payload','waypoint','source','partial',
    'bool_fraction','nan_fraction','label_fraction','code','errors','executed','required','bool_opening'])
def test_label_only_or_wrong_phase_cannot_claim_direct_branch_coverage(fault):
    task=fixture(); check=task['placement_fallback_checks'][0]; event=task['private_prediction_events'][0]
    request=event['request']
    if fault=='route':task['direct_place_diagnostic']=False
    elif fault=='preplace':task['pre_place_goal_requests']=[{}]
    elif fault=='count':task['placement_fallback_checks']=[]
    elif fault=='sequence':check['private_prediction_sequence']=2
    elif fault=='bool_sequence':check['private_prediction_sequence']=True
    elif fault=='phase':event['phase']='ATTACHED_DESCENT'
    elif fault=='request_phase':request['phase']='ATTACHED_TRANSFER'
    elif fault=='attached':request['start_state']['attached_collision_objects']=[{}]
    elif fault=='closed':request['start_state']['joint_state']['position'][-1]=.024
    elif fault=='missing_finger':request['start_state']['joint_state']['name'].pop()
    elif fault=='nan_joint':request['start_state']['joint_state']['position'][0]=float('nan')
    elif fault=='world':request['payload']['header']['frame_id']='panda_hand'
    elif fault=='payload':request['payload']['id']='other'
    elif fault=='waypoint':request['waypoints']=[]
    elif fault=='source':event['source_validation_errors']=['changed']
    elif fault=='partial':event['fraction']=.5;check['success']=False
    elif fault=='bool_fraction':event['fraction']=True
    elif fault=='nan_fraction':event['fraction']=float('nan')
    elif fault=='label_fraction':check['fraction']=.5
    elif fault=='code':check['moveit_error_code']=True
    elif fault=='errors':event['errors']=['collision']
    elif fault=='executed':check['executed']=True
    elif fault=='required':check['required_fraction']=.98
    else:check['release_finger_position_m']=True
    report=direct_retreat_readback(task)
    assert report['errors'] and not report['changed_branch_completed']
