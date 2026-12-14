from copy import deepcopy
import importlib.util
from pathlib import Path
import sys

import pytest

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
spec=importlib.util.spec_from_file_location('shared_ompl_diagnostic',ROOT/'scripts/run_shared_hand_python_smoke.py')
smoke=importlib.util.module_from_spec(spec);spec.loader.exec_module(smoke)


def task_fixture():
    orientation=dict(link_name='panda_hand',weight=1.,**{f'absolute_{axis}_axis_tolerance':.04 for axis in 'xyz'})
    request=dict(goal_constraints=[dict(orientation_constraints=[orientation])])
    event=dict(sequence=1,mode=1,source_phase='ATTACHED_TRANSFER',phase='ATTACHED_DESCENT',
        source_validation_errors=[],fraction=1.,errors=[],source_acquisition_report=dict(source_snapshot_received=True),
        request=dict(source_phase='ATTACHED_TRANSFER',phase='ATTACHED_DESCENT',waypoints=[{},{}]))
    return dict(final_state='SUCCESS',use_cartesian_pre_place_transfer=False,use_ompl_for_place=True,
        pre_place_goal_requests=[dict(executed=False,request=request)],private_prediction_events=[event],
        placement_fallback_checks=[dict(stage='pre_place_descent',executed=False,required_fraction=1.,
            private_prediction_sequence=1,success=True)])


def test_real_readback_requires_completed_bound_goal_and_linked_private_query_without_mutation():
    task=task_fixture();before=deepcopy(task)
    report=smoke.ompl_pre_place_readback(task)
    assert report['errors']==[] and report['changed_branch_exercised'] and report['changed_branch_completed']
    assert report['goal_request_count']==report['pose_goal_count']==report['private_descent_query_count']==1
    assert report['qualification'] is False and task==before


@pytest.mark.parametrize('fault',['cartesian','missing_route','missing_goals','no_pose','loose_goal','nan_goal','bool_goal',
    'weight','bool_weight','wrong_link','executed_goal','missing_checks','sequence','bool_sequence','duplicate',
    'private_phase','request_phase','source_errors','source_pending','waypoints','partial','label_only',
    'malformed_goals','oversized'])
def test_success_label_cannot_substitute_for_actual_diagnostic_branch_evidence(fault):
    task=task_fixture();goal=task['pre_place_goal_requests'][0]
    orientation=goal['request']['goal_constraints'][0]['orientation_constraints'][0]
    event=task['private_prediction_events'][0];check=task['placement_fallback_checks'][0]
    if fault=='cartesian':task['use_cartesian_pre_place_transfer']=True
    elif fault=='missing_route':task.pop('use_ompl_for_place')
    elif fault=='missing_goals':task['pre_place_goal_requests']=[]
    elif fault=='no_pose':goal['request']['goal_constraints'][0]['orientation_constraints']=[]
    elif fault=='loose_goal':orientation['absolute_x_axis_tolerance']=.35
    elif fault=='nan_goal':orientation['absolute_x_axis_tolerance']=float('nan')
    elif fault=='bool_goal':orientation['absolute_x_axis_tolerance']=True
    elif fault=='weight':orientation['weight']=0.
    elif fault=='bool_weight':orientation['weight']=True
    elif fault=='wrong_link':orientation['link_name']='panda_link8'
    elif fault=='executed_goal':goal['executed']=True
    elif fault=='missing_checks':task['placement_fallback_checks']=[]
    elif fault=='sequence':check['private_prediction_sequence']=2
    elif fault=='bool_sequence':check['private_prediction_sequence']=True
    elif fault=='duplicate':
        task['pre_place_goal_requests'].append(deepcopy(goal));task['placement_fallback_checks'].append(deepcopy(check))
    elif fault=='private_phase':event['phase']='ATTACHED_TRANSFER'
    elif fault=='request_phase':event['request']['phase']='ATTACHED_TRANSFER'
    elif fault=='source_errors':event['source_validation_errors']=['source changed']
    elif fault=='source_pending':event.pop('source_acquisition_report')
    elif fault=='waypoints':event['request']['waypoints'].pop()
    elif fault=='partial':event['fraction']=.99;check['success']=False
    elif fault=='label_only':event['errors']=['private Cartesian path incomplete']
    elif fault=='malformed_goals':task['pre_place_goal_requests']={}
    else:task['pre_place_goal_requests']*=5
    report=smoke.ompl_pre_place_readback(task)
    assert report['errors'] and not report['changed_branch_completed']


def test_exercised_but_incomplete_query_remains_visible_as_failed_coverage_completion():
    task=task_fixture();task['final_state']='FAILED'
    task['private_prediction_events'][0].update(fraction=.4,errors=['private Cartesian path incomplete'])
    task['placement_fallback_checks'][0]['success']=False
    report=smoke.ompl_pre_place_readback(task)
    assert report['changed_branch_exercised'] and not report['changed_branch_completed']
    assert report['completed_private_descent_queries']==0 and report['errors']
