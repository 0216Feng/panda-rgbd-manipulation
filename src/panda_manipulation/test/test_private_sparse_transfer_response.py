import json
import sys

import pytest

from panda_manipulation import private_sparse_transfer_response as sparse


def event(sequence=7, phase='ATTACHED_TRANSFER'):
    path=dict(name=sparse.POLICY,orientation_constraints=[dict(header=dict(frame_id='panda_link0'),
              link_name='panda_hand',parameterization=1)],position_constraints=[],joint_constraints=[],visibility_constraints=[])
    goal=dict(joint_constraints=[dict(joint_name=f'panda_joint{i}') for i in range(1,8)],
              position_constraints=[],orientation_constraints=[],visibility_constraints=[])
    return dict(sequence=sequence,mode=2,phase=phase,request=dict(mode=2,phase=phase,motion_plan_request=dict(
        group_name='panda_arm',planner_id=sparse.BASE,path_constraints=path,goal_constraints=[goal])))


def record():
    return dict(requested_planner=sparse.BASE,effective_planner=sparse.SPARSE,interpolate=False,
                edge_fraction=.0001,strict_response_timing_retained=True)


def log(value,actor='payload_prediction_server-7'):
    return f'[{actor}] [INFO] {sparse.MARKER}{json.dumps(value)}\n[{actor}] [INFO] {sparse.SPARSE_CONTEXT}\n'


def test_default_route_has_no_sparse_events_and_stale_marker_is_rejected():
    task=dict(private_prediction_events=[event()])
    assert sparse.readback('',task,requested=False)['verified']
    assert not sparse.readback(log(record()),task,requested=False)['verified']


@pytest.mark.parametrize('fault',['none','missing','duplicate','wrong_actor','extra_actor','coarse','retiming','context',
    'wrong_goal','wrong_planner','wrong_phase','duplicate_request','text_boolean'])
def test_sparse_evidence_must_match_the_owned_loaded_route(fault):
    task=dict(private_prediction_events=[event(6,'READY_WORLD'),event()]);value=record()
    if fault=='coarse':value['edge_fraction']=.001
    elif fault=='retiming':value['strict_response_timing_retained']=False
    elif fault=='text_boolean':value['interpolate']='false'
    text=log(value,actor='move_group-7' if fault=='wrong_actor' else 'payload_prediction_server-7')
    if fault=='missing':text=''
    elif fault=='duplicate':text+=text
    elif fault=='extra_actor':text=text.replace('[payload_prediction_server-7] [INFO] Planner',
                                               '[payload_prediction_server-8] [INFO] Planner')
    elif fault=='context':text=text.splitlines()[0]
    elif fault=='wrong_goal':task['private_prediction_events'][-1]['request']['motion_plan_request']['goal_constraints'][0]['joint_constraints'].pop()
    elif fault=='wrong_planner':task['private_prediction_events'][-1]['request']['motion_plan_request']['planner_id']='PRMkConfigDefault'
    elif fault=='wrong_phase':task['private_prediction_events'][-1]=event(7,'ATTACHED_DESCENT')
    elif fault=='duplicate_request':task['private_prediction_events'].append(event())
    report=sparse.readback(text,task,requested=True)
    assert report['verified'] is (fault=='none')
    assert report['physical_success_awarded'] is False and report['per_request_correlation'] is False
    if fault=='none':assert report['expected_sequences']==[7]


def test_collector_rejects_sparse_without_constrained_transfer_before_launch(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                  '--private-sparse-transfer-response'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded sparse launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'private sparse transfer requires' in capsys.readouterr().err


@pytest.mark.parametrize('fault',['none','missing','duplicate','other_actor','bad_count','negative','wrong_planner',
    'unrequested','no_sparse','no_original_validity'])
def test_corridor_sampling_requires_matching_sparse_owner_and_actual_samples(fault):
    route=sparse.readback(log(record()),dict(private_prediction_events=[event()]),requested=True)
    payload=dict(policy='private_loaded_corridor_sampling_v1',effective_planner=sparse.SPARSE,
                 attempts=12,accepted=5,stock_fallback=13,original_validity_retained=True)
    if fault=='bad_count':payload['accepted']=13
    elif fault=='negative':payload['stock_fallback']=-1
    elif fault=='wrong_planner':payload['effective_planner']=sparse.BASE
    elif fault=='no_original_validity':payload['original_validity_retained']=False
    actor='payload_prediction_server-9' if fault=='other_actor' else 'payload_prediction_server-7'
    text=f'[{actor}] [INFO] {sparse.CORRIDOR_MARKER}{json.dumps(payload)}\n'
    if fault=='missing':text=''
    elif fault=='duplicate':text+=text
    elif fault=='no_sparse':route['verified']=False
    report=sparse.corridor_readback(text,route,requested=fault!='unrequested')
    assert report['verified'] is (fault=='none')
    assert report['physical_success_awarded'] is False


def test_collector_rejects_corridor_without_sparse_before_launch(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                  '--private-corridor-sampling'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded corridor launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'private corridor sampling requires' in capsys.readouterr().err


@pytest.mark.parametrize('fault',['none','coarse','no_goals','too_many_goals','unrequested','other_actor','no_validity'])
def test_bounded_joint_telemetry_requires_original_validity_and_admitted_goal_samples(fault):
    payload=dict(policy='private_bounded_joint_transfer_v1',goal_samples=5,edge_fraction=.0001,original_validity_retained=True)
    if fault=='coarse':payload['edge_fraction']=.001
    elif fault=='no_goals':payload['goal_samples']=0
    elif fault=='too_many_goals':payload['goal_samples']=6
    elif fault=='no_validity':payload['original_validity_retained']=False
    actor='payload_prediction_server-9' if fault=='other_actor' else 'payload_prediction_server-7'
    witness=f'[{actor}] [INFO] {sparse.BOUNDED_JOINT_MARKER}{json.dumps(payload)}\n'
    text=log(record()).splitlines()[0]+'\n'+witness
    route=sparse.readback(text,dict(private_prediction_events=[event()]),requested=True)
    report=sparse.bounded_joint_readback(text,route,requested=fault!='unrequested')
    assert report['verified'] is (fault=='none')
    assert report['physical_success_awarded'] is False


def test_collector_rejects_bounded_joint_without_sparse_before_launch(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                  '--private-bounded-joint-search'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded bounded joint launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'private bounded joint search requires' in capsys.readouterr().err


@pytest.mark.parametrize('fault',[None,'floor','budget','owner','counter','unrequested','missing'])
def test_bounded_clearance_telemetry_requires_exact_scope_and_counts(fault):
    from panda_manipulation.loaded_transfer_duration import MINIMUM_CLEARANCE_M
    data=dict(policy='private_bounded_world_clearance_v1',minimum_m=MINIMUM_CLEARANCE_M,
              queries=500,rejected=20,cache_hits=30,query_limit=16384,original_validity_retained=True)
    if fault=='floor':data['minimum_m']=.003
    elif fault=='budget':data['queries']=16385
    elif fault=='counter':data['rejected']=501
    actor='payload_prediction_server-9' if fault=='owner' else 'payload_prediction_server-7'
    lines=log(record())
    if fault!='missing':lines+=f'[{actor}] [INFO] PANDA_PRIVATE_BOUNDED_CLEARANCE {json.dumps(data)}\n'
    route=sparse.readback(lines,dict(private_prediction_events=[event()]),requested=True)
    proof=sparse.bounded_clearance_readback(lines,route,requested=fault!='unrequested')
    assert proof['verified'] is (fault is None) and proof['physical_success_awarded'] is False


def test_bounded_clearance_can_refuse_all_goals_without_claiming_execution():
    data=dict(policy='private_bounded_joint_transfer_v1',goal_samples=0,edge_fraction=.0001,original_validity_retained=True)
    lines=log(record()).splitlines()[0]+'\n[payload_prediction_server-7] [INFO] '+sparse.BOUNDED_JOINT_MARKER+json.dumps(data)
    route=sparse.readback(lines,dict(private_prediction_events=[event()]),requested=True)
    assert not sparse.bounded_joint_readback(lines,route,requested=True)['verified']
    assert sparse.bounded_joint_readback(lines,route,requested=True,clearance_screen=True)['verified']


def test_clearance_experiment_cannot_launch_without_guarded_bounded_scope(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                  '--private-bounded-joint-clearance-screen'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded clearance launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'private clearance search requires' in capsys.readouterr().err


@pytest.mark.parametrize('fault',[None,'extra_attempt','worse_score','missing_budget','invalid_route_count'])
def test_bounded_portfolio_audit_requires_original_budget_and_nonincreasing_proxy(fault):
    data=dict(policy='private_bounded_time_proxy_v1',attempts=3,valid_routes=2,first_proxy_s=60.,
              returned_proxy_s=36.,maximum_attempts=3,original_budget_retained=True)
    if fault=='extra_attempt':data['attempts']=4
    elif fault=='worse_score':data['returned_proxy_s']=61.
    elif fault=='missing_budget':del data['original_budget_retained']
    elif fault=='invalid_route_count':data['valid_routes']=4
    text=log(record())+'[payload_prediction_server-7] [INFO] PANDA_PRIVATE_BOUNDED_PORTFOLIO '+json.dumps(data)
    route=sparse.readback(text,dict(private_prediction_events=[event()]),requested=True)
    proof=sparse.bounded_portfolio_readback(text,route,requested=True)
    assert proof['verified'] is (fault is None) and proof['physical_success_awarded'] is False


def timing_fixture(*, retry=True):
    actor='[payload_prediction_server-7] [INFO] '
    request=event()
    request.update(source_phase='APPROACH_WORLD',source_acquisition_report=dict(planning_budget_s=2.))
    context=dict(policy='private_bounded_joint_transfer_v1',goal_samples=5,edge_fraction=.0001,
                 original_validity_retained=True)
    bounded=actor+sparse.BOUNDED_JOINT_MARKER+json.dumps(context)+'\n'
    text=actor+sparse.TIMING_RETRY_ENABLED+'\n'+log(record()).splitlines()[0]+'\n'+bounded
    text+=actor+sparse.TYPED_TIMING_CALL+'\n'
    witness=dict(first_timing_refused=True,same_scene=True,attempts=2,retry_budget_s=1.8,retry_planned=True)
    if retry:
        text+=actor+sparse.TYPED_TIMING_REFUSAL+'\n'+bounded+actor+sparse.TYPED_TIMING_CALL+'\n'
        text+=actor+sparse.TIMING_RETRY_MARKER+json.dumps(witness)+'\n'
    return text,dict(private_prediction_events=[request])


@pytest.mark.parametrize('retry',[True,False])
def test_retry_evidence_reconciles_exact_extra_planner_context(retry):
    text,task=timing_fixture(retry=retry)
    report=sparse.readback(text,task,requested=True,timing_retry_requested=True)
    assert report['verified'] and report['active_contexts']==(2 if retry else 1)
    evidence=report['nominal_timing_retry']
    assert evidence['startup_observed'] and evidence['typed_delegate_observed']
    assert [row['sequence'] for row in evidence['ordered_retry_receipts']]==([7] if retry else [])
    assert sparse.bounded_joint_readback(text,report,requested=True)['verified']
    assert not sparse.readback(text,task,requested=True)['verified']


@pytest.mark.parametrize('damage',['missing_receipt','budget','physical_source','generic_failure','extra_context',
                                   'startup','foreign_actor','wrong_scope','out_of_order'])
def test_retry_reader_fails_closed_on_unbound_or_unbudgeted_retry(damage):
    text,task=timing_fixture()
    if damage=='missing_receipt':
        text='\n'.join(line for line in text.splitlines() if sparse.TIMING_RETRY_MARKER not in line)
    elif damage=='budget':
        task['private_prediction_events'][0]['source_acquisition_report']['planning_budget_s']=1.5
    elif damage=='physical_source':
        task['private_prediction_events'][0]['source_phase']='ATTACHED_TRANSFER'
    elif damage=='generic_failure':
        text=text.replace(sparse.TYPED_TIMING_REFUSAL,'generic failure')
    elif damage=='extra_context':
        text+=next(line for line in text.splitlines() if sparse.BOUNDED_JOINT_MARKER in line)+'\n'
    elif damage=='startup':text=text.replace(sparse.TIMING_RETRY_ENABLED,'startup omitted')
    elif damage=='foreign_actor':
        lines=text.splitlines()
        lines[-1]=lines[-1].replace('payload_prediction_server-7','payload_prediction_server-9')
        text='\n'.join(lines)
    elif damage=='wrong_scope':text=text.replace('"same_scene": true','"same_scene": false')
    else:
        lines=text.splitlines()
        lines.insert(2,lines.pop())
        text='\n'.join(lines)
    assert not sparse.readback(text,task,requested=True,timing_retry_requested=True)['verified']


def test_collector_rejects_timing_retry_without_bounded_route_before_launch(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                   '--private-nominal-timing-retry'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded timing retry launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'nominal timing retry requires bounded sparse' in capsys.readouterr().err


@pytest.mark.parametrize('configured',[None,'true'])
def test_retry_launch_forwarding_keeps_substitution_until_child_node(monkeypatch,configured):
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions,perform_substitutions
    from launch_ros.actions import Node

    monkeypatch.setattr(Node,'execute',lambda *args:pytest.fail('launch test must not start a node'))
    root=Path(__file__).resolve().parents[1]/'launch'
    def module(filename):
        spec=importlib.util.spec_from_file_location('retry_launch_test',root/filename)
        result=importlib.util.module_from_spec(spec);spec.loader.exec_module(result)
        return result
    flag='private_nominal_timing_retry'
    parent=module('gazebo_pick.launch.py').generate_launch_description()
    context=LaunchContext()
    if configured is not None:context.launch_configurations[flag]=configured
    declarations=[action for action in parent.entities if isinstance(action,DeclareLaunchArgument) and action.name==flag]
    declaration,=declarations
    declaration.execute(context)
    include,=[action for action in parent.entities if isinstance(action,IncludeLaunchDescription)
              and flag in dict(action.launch_arguments)]
    value=dict(include.launch_arguments)[flag]
    forwarded=perform_substitutions(context,normalize_to_list_of_substitutions(value))
    assert forwarded==(configured or 'false')
    child=module('moveit_gazebo.launch.py')
    parameters=[]
    original=child.Node
    def observe(*args,**kwargs):
        if kwargs.get('executable')=='payload_prediction_server':
            parameters.extend(kwargs['parameters'])
        return original(*args,**kwargs)
    monkeypatch.setattr(child,'Node',observe)
    description=child.generate_launch_description()
    child_argument,=[action for action in description.entities if isinstance(action,DeclareLaunchArgument) and action.name==flag]
    child_context=LaunchContext()
    if configured is not None:child_context.launch_configurations[flag]=forwarded
    child_argument.execute(child_context)
    value,=[entry[flag] for entry in parameters if flag in entry]
    assert value.evaluate(child_context) is (configured=='true')
