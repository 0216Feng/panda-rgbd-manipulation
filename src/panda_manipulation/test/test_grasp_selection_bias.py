"""Preference preserves eligible inputs and does not claim global optimality."""
from copy import deepcopy
from math import pi
from pathlib import Path
import pytest
from panda_manipulation.shared_grasp_candidates import object_frame_candidates,native_parameters
from panda_manipulation.geometry import quaternion_from_euler
from panda_manipulation.grasp_selection_bias import (
    FIRST_COMPLETE,FIXED_YAWS,NOT_EVALUATED,POLICY,complete_suffix,first_complete_audit,
    pose_bias,select_eligible_result,python_readback_errors,native_readback_errors,
)


def result(index,score):
    identifier,yaw,pitch,pose=object_frame_candidates()[index]
    return dict(score=score,feasible=True,candidate_id=identifier,candidate=dict(candidate_id=identifier,
        grasp_pose=pose.as_dict(),orientation_yaw_offset_deg=yaw,grasp_pitch_offset_deg=pitch))


@pytest.mark.parametrize('damage',[None,'missing_home','reordered_reply','sent_reply','foreign_phase',
                                   'foreign_pick','skip_order','skip_as_failed','clock','absent_candidate'])
def test_first_complete_selection_binds_private_suffix_inventory_and_budget(damage):
    from panda_manipulation.computation_budget import ComputationBudget
    from panda_manipulation.preclose_approach import ARM,FINGERS,GOALS_M,SPEC
    winner=result(8,102.)
    positions=[0.]*7+[GOALS_M[0]]*2
    winner.update(preclose_approach_valid=True,place_endpoint_valid=True,loaded_path_valid=True,
        preclose_approach_check=dict(SPEC,executed=False,success=True,fraction=1.,private_prediction_sequence=1,
            endpoint_joint_names=list(ARM+FINGERS),endpoint_joint_positions=positions,
            trajectory_end_names=list(ARM),trajectory_end_positions=positions[:7]))
    events=[]
    phases=[('lift','ATTACHED_LIFT',1),('transfer','ATTACHED_TRANSFER',1),
            *((f'descent_{i}','ATTACHED_DESCENT',1) for i in range(1,7)),
            ('release_state',None,0),('retreat','RELEASED_CLEARANCE',2),('home','FINISHED_WORLD',2)]
    def event(phase,mode):
        row=dict(sequence=len(events)+1,mode=mode,phase=phase,executed=False,fraction=1.,
            request=dict(mode=mode,phase=phase),source_acquisition_report=dict(valid=True),errors=[],
            source_validation_errors=[],diagnostic_validation_errors=[],goal_clearance_validation_errors=[])
        events.append(row)
        return row
    event('READY_WORLD',1)['request'].update(waypoints=[{},{}],start_state=dict(is_diff=True,
        attached_collision_objects=[],multi_dof_joint_state=dict(joint_names=[]),
        joint_state=dict(name=list(ARM+FINGERS),position=positions)))
    checks=[]
    for stage,phase,mode in phases:
        check=dict(stage=stage,success=True,executed=False)
        if phase is not None:check['private_prediction_sequence']=event(phase,mode)['sequence']
        checks.append(check)
    winner['loaded_path_checks']=checks
    ids=[item[0] for item in object_frame_candidates()]
    rows=[dict(feasible=False) for _ in range(8)]+[winner]+[
        dict(candidate_id=identifier,feasible=False,evaluation=NOT_EVALUATED) for identifier in ids[9:]]
    now=[10.];budget=ComputationBudget(lambda:now[0]);budget.start()
    now[0]=14.;budget.finish(True)
    stop=dict(candidate_id=ids[8],cartesian_queue=ids[8:],completed_index=0,not_evaluated=ids[9:],
              remaining_s=38.,monotonic_s=12.)
    report=dict(grasp_selection_policy=FIRST_COMPLETE,final_state='SUCCESS',private_prediction_events=events,
        grasp_selection_audit=first_complete_audit(winner),selected_grasp_candidate_id=ids[8],
        grasp_candidate_prevalidation_results=rows,first_complete_suffix_stop=stop,
        computation_budget=budget.snapshot())
    if damage=='missing_home':checks.pop()
    elif damage=='reordered_reply':checks[2]['private_prediction_sequence']=checks[1]['private_prediction_sequence']
    elif damage=='sent_reply':events[-1]['executed']=True
    elif damage=='foreign_phase':events[-1]['request']['phase']='RELEASED_CLEARANCE'
    elif damage=='foreign_pick':report['selected_grasp_candidate_id']=ids[7]
    elif damage=='skip_order':stop['not_evaluated'].reverse()
    elif damage=='skip_as_failed':rows[-1].pop('evaluation')
    elif damage=='clock':stop['remaining_s']=39.
    elif damage=='absent_candidate':rows.pop(0)
    assert bool(python_readback_errors(report,FIRST_COMPLETE)) is (damage is not None)
    if damage is None:
        assert complete_suffix(winner,events)
        assert select_eligible_result([winner],FIRST_COMPLETE)[0] is winner


@pytest.mark.parametrize('policy,index',zip(FIXED_YAWS,(0,6)))
def test_fixed_grasp_selects_only_the_predeclared_eligible_candidate(policy,index):
    values=[result(0,10.),result(6,20.)]
    original=deepcopy(values)
    selected,audit=select_eligible_result(values,policy)
    assert selected is values[0 if index==0 else 1] and values==original
    assert audit['fallback_allowed'] is False and len(audit['eligible_candidates'])==2
    alternative=[row for row in values if row is not selected]
    refused,unavailable=select_eligible_result(alternative,policy)
    assert refused is None and unavailable['selected_candidate_id'] is None
    assert select_eligible_result([],policy)[0] is None


def test_fixed_grasp_rejects_a_foreign_pose_with_matching_metadata():
    policy=next(iter(FIXED_YAWS))
    values=[result(0,10.)]
    values[0]['candidate']['grasp_pose']=result(6,10.)['candidate']['grasp_pose']
    with pytest.raises(ValueError,match='declared fixed upright'):
        select_eligible_result(values,policy)


@pytest.mark.parametrize('damage',[None,'wrong_close','missing_close','ineligible','fallback'])
def test_fixed_grasp_readback_binds_selection_and_physical_close(damage):
    policy=next(iter(FIXED_YAWS))
    values=[result(0,10.),result(6,20.)]
    selected,audit=select_eligible_result(values,policy)
    report=dict(grasp_selection_policy=policy,grasp_selection_audit=audit,final_state='FAILED',
                grasp_candidate_prevalidation_results=values,selected_grasp_candidate_id=selected['candidate_id'],
                gripper_command_history=[dict(stage='gripper_open'),dict(stage='gripper_closed')],
                upright_grasp_execution_checks=[dict(command_history_index=1,candidate=selected['candidate'])])
    if damage=='wrong_close':report['upright_grasp_execution_checks'][0]['candidate']=values[1]['candidate']
    elif damage=='missing_close':report['upright_grasp_execution_checks']=[]
    elif damage=='ineligible':values[0]['feasible']=False
    elif damage=='fallback':audit['fallback_allowed']=True
    assert bool(python_readback_errors(report,policy)) is (damage is not None)


def test_unavailable_fixed_grasp_is_evidence_only_and_never_passes_as_success():
    policy=next(iter(FIXED_YAWS))
    values=[result(6,10.)]
    _,audit=select_eligible_result(values,policy)
    report=dict(grasp_selection_policy=policy,grasp_selection_audit=audit,final_state='FAILED',
                grasp_candidate_prevalidation_results=values,selected_grasp_candidate_id=None)
    assert not python_readback_errors(report,policy)
    report['final_state']='SUCCESS'
    assert python_readback_errors(report,policy)


def test_legacy_choice_and_input_objects_are_unchanged():
    values=[result(0,103.),result(8,105.)];before=deepcopy(values)
    selected,audit=select_eligible_result(values)
    assert selected is values[1] and audit is None and values==before


def test_bias_uses_actual_pose_and_keeps_original_score():
    values=[result(0,103.),result(8,105.)];before=deepcopy(values)
    selected,audit=select_eligible_result(values,POLICY)
    assert selected is values[0] and values==before
    assert audit['eligible_candidates'][1]['geometric_score']==105.
    assert audit['eligible_candidates'][1]['ranking_score']==-895.
    assert audit['global_optimum_verified'] is False


def test_finite_bias_is_not_misrepresented_as_universal_lexicographic_priority():
    selected,audit=select_eligible_result([result(0,-2000.),result(8,105.)],POLICY)
    assert selected['candidate_id']==result(8,0)['candidate_id']
    assert audit['tilted_choice_reason']=='finite_cost_bias_under_fixed_search_budget'


def test_tilted_fallback_remains_available_when_only_tilted_are_eligible():
    values=[result(8,105.),result(16,104.)]
    selected,audit=select_eligible_result(values,POLICY)
    assert selected is values[0] and len(audit['eligible_candidates'])==2


@pytest.mark.parametrize('index',range(24))
def test_all_frozen_candidates_remain_and_have_matching_family_cost(index):
    _,_,pitch,pose=object_frame_candidates()[index]
    assert pose_bias(pose.orientation.as_dict())['cost']==(0. if pitch==0. else 1000.)


@pytest.mark.parametrize('damage',['zero','nan','up','pitch40'])
def test_unfrozen_or_invalid_orientation_cannot_be_biased(damage):
    q=dict(x=0.,y=0.,z=0.,w=0.)
    if damage=='nan':q['x']=float('nan')
    elif damage=='up':q['w']=1.
    elif damage=='pitch40':q=quaternion_from_euler(pi,40.*pi/180.,0.).as_dict()
    with pytest.raises(ValueError):pose_bias(q)


def test_empty_and_nonfinite_eligible_sets_are_rejected():
    with pytest.raises(ValueError):select_eligible_result([],POLICY)
    with pytest.raises(ValueError):select_eligible_result([result(0,float('nan'))],POLICY)


def test_python_ranking_readback_is_recomputed_without_regrading_feasibility():
    values=[result(0,103.),result(8,105.)];selected,audit=select_eligible_result(values,POLICY)
    report=dict(grasp_selection_policy=POLICY,grasp_selection_audit=audit,
                grasp_candidate_prevalidation_results=values,selected_grasp_candidate_id=selected['candidate_id'])
    assert not python_readback_errors(report,POLICY)
    report['grasp_selection_audit']['eligible_candidates'][1]['ranking_score']=200.
    assert python_readback_errors(report,POLICY)


def test_native_cost_readback_binds_actual_pose_values_and_complete_solution_cost():
    params=native_parameters()
    report=dict(grasp_selection_policy=POLICY,shared_grasp_ids=params['shared_grasp_ids'],
        shared_grasp_pose_values=params['shared_grasp_pose_values'],shared_grasp_selected_id=params['shared_grasp_ids'][8],
        grasp_selection_costs=[0.]*8+[1000.]*16,grasp_selection_selected_cost=1000.,
        grasp_selection_solution_cost=1012.,grasp_selection_selected_cost_verified=True,
        grasp_selection_global_optimum_verified=False)
    assert not native_readback_errors(report,POLICY)
    report['grasp_selection_solution_cost']=12.
    assert native_readback_errors(report,POLICY)


def test_selection_is_after_existing_feasibility_filters_and_native_cost_is_on_generator_only():
    root=Path(__file__).resolve().parents[3]
    py=(root/'src/panda_manipulation/panda_manipulation/pick_plan_pipeline.py').read_text()
    method=py.split('def select_prevalidated_grasp_candidate',1)[1].split('def ',1)[0]
    assert method.index('grasp_candidate_clearance_eligible(')<method.index('select_eligible_result(feasible,')
    cpp=(root/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    assert 'generator->setCostTerm(term)' in cpp
    assert 'alternatives->add(std::move(ik))' in cpp and 'task.plan(1)' in cpp
