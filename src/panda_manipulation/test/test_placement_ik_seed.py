from copy import deepcopy
from math import cos,sin
from types import SimpleNamespace as NS

import pytest
from panda_manipulation import placement_ik_seed as seed,private_loaded_reverse as loaded
from test_private_loaded_reverse import fixture as runtime_fixture,client,HOME


def evidence():
    goal=dict(frame_id='panda_link0',position=dict(x=.25,y=-.4,z=.15),orientation=dict(x=1.,y=0.,z=0.,w=0.))
    pre=deepcopy(goal);pre['position']['z']+=.12
    events=[]
    for mode,target in ((0,goal),(1,pre)):
        events.append(dict(sequence=mode+1,mode=mode,phase='ATTACHED_DESCENT',source_phase='APPROACH_WORLD',
            executed=False,errors=[],source_validation_errors=[],diagnostic_validation_errors=[],
            goal_clearance_validation_errors=[],source_acquisition_report=dict(valid=True),fraction=1.,
            request=dict(mode=mode,phase='ATTACHED_DESCENT',source_phase='APPROACH_WORLD',header=dict(frame_id='panda_link0'),
                waypoints=[dict(position=target['position'],orientation=target['orientation'])],
                start_state=dict(joint_state=dict(name=seed.ARM+loaded.FINGERS,position=HOME+[.024,.024])))))
    branches=[dict(seed_index=i,reverse_valid=True,ik=dict(private_prediction_sequence=1),
        reverse=dict(private_prediction_sequence=2,fraction=1.)) for i in range(3)]
    probes=[dict(scope='nominal_precheck',completed=True,candidate_id='cube',place=goal,pre_place=pre,reports=branches)]
    report=dict(stage='private_reverse_place_branch',success=True,probe_audit_index=0,selected_seed_index=0,seed_checks=deepcopy(branches),
        attempts=[dict(seed_index=0,success=True,checks=[dict(stage=s,success=True) for s in ('transfer','descent_1','retreat','home')])])
    rows=[dict(candidate_id='cube',loaded_path_valid=True,loaded_path_checks=[report])]
    return rows,probes,events,goal,pre


def test_only_current_nominal_ik_coordinates_are_hints_not_commands():
    rows,probes,events,goal,pre=evidence();before=deepcopy((rows,probes,events))
    value=seed.select(rows,probes,events,'cube',goal,pre)
    assert value['positions']==HOME and value['replaces_seed_index']==1
    assert not value['trajectory_reused'] and not value['measured_fingers_replaced']
    assert (rows,probes,events)==before


@pytest.mark.parametrize('fault',['candidate','duplicate','failed','home','scope','source','rpc','partial','finger','joints','far','nan','pose'])
def test_stale_incomplete_or_failed_nominal_evidence_refused(fault):
    rows,probes,events,goal,pre=evidence()
    if fault=='candidate':rows[0]['candidate_id']='other'
    elif fault=='duplicate':rows.append(deepcopy(rows[0]))
    elif fault=='failed':rows[0]['loaded_path_valid']=False
    elif fault=='home':rows[0]['loaded_path_checks'][0]['attempts'][0]['checks'].pop()
    elif fault=='scope':probes[0]['scope']='measured_execution'
    elif fault=='source':events[0]['source_validation_errors']=['changed']
    elif fault=='rpc':events[1]['errors']=['timed out']
    elif fault=='partial':events[1]['fraction']=.99
    elif fault=='finger':events[1]['request']['start_state']['joint_state']['position'][-1]=.035
    elif fault=='joints':events[1]['request']['start_state']['joint_state']['name'][0]='wrong'
    elif fault=='far':goal=deepcopy(goal);goal['position']['x']+=.02
    elif fault=='nan':goal=deepcopy(goal);goal['position']['x']=float('nan')
    else:events[1]['request']['header']['frame_id']='camera'
    with pytest.raises((ValueError,KeyError)):seed.select(rows,probes,events,'cube',goal,pre)


def test_actual_probe_replaces_only_seed_one_preserving_measured_hand_and_budget(monkeypatch):
    node,state,response,_=runtime_fixture(monkeypatch)
    rows,probes,events,goal,pre=evidence()
    node.use_nominal_placement_ik_seed=True
    node.grasp_candidate_prevalidation_results=rows;node.loaded_reverse_probe_audits=probes;node.private_prediction_events=events
    call,queries=client(node,response);monkeypatch.setattr(loaded,'call_prediction',call)
    before=deepcopy(state)
    probe=loaded.Probe(node,state,goal,pre,'measured_execution',lambda _:None,candidate_id='cube');probe.start()
    assert not node.failures and state==before and len(queries)==6
    ik=queries[2];values=dict(zip(ik.start_state.joint_state.name,ik.start_state.joint_state.position))
    assert [values[name] for name in seed.ARM]==HOME
    assert [values[name] for name in loaded.FINGERS]==[.025,.025]
    assert [r.get('ik_seed_origin') for r in probe.reports]==[None,seed.POLICY,None]
    assert sum(e['kind']=='start' for e in node.computation_budget.events)==1
    task=dict(use_nominal_placement_ik_seed=True,grasp_candidate_prevalidation_results=rows,
        loaded_reverse_branch_policy=loaded.POLICY,
        loaded_reverse_probe_audits=probes,private_prediction_events=node.private_prediction_events,selected_grasp_candidate_id='cube')
    assert seed.readback_errors(task)==[]
    event=node.private_prediction_events[probe.reports[1]['ik']['private_prediction_sequence']-1]
    event['request']['start_state']['joint_state']['position'][0]+=.001
    assert seed.readback_errors(task)
    event['request']['start_state']['joint_state']['position'][0]-=.001
    task['use_nominal_placement_ik_seed']=False
    assert seed.readback_errors(task)


def calibrated_goals(goal,pre,*,angle=.071,offset=.007):
    result=deepcopy((goal,pre))
    for pose in result:
        pose['position']['x']+=offset
        pose['orientation'].update(x=cos(angle/2),w=sin(angle/2))
    return result


@pytest.mark.parametrize('angle,offset',[(.071,.007),(.04,.011)])
def test_valid_hint_outside_original_envelope_has_typed_refusal(angle,offset):
    rows,probes,events,goal,pre=evidence()
    place,pre_place=calibrated_goals(goal,pre,angle=angle,offset=offset)
    with pytest.raises(seed.OutsideReuseEnvelope) as refusal:
        seed.select(rows,probes,events,'cube',place,pre_place)
    data=refusal.value.evidence
    assert data['original_seed_index']==1 and data['nominal_coordinates_reused'] is False
    assert data['translation_limit_m']==.01 and data['rotation_limit_rad']==.05
    assert data['deltas']['place']==pytest.approx(dict(translation_m=offset,rotation_rad=angle))


@pytest.mark.parametrize('damage',['source','goal_frame','nan','finger'])
def test_corrupt_hint_is_not_eligible_for_fallback_even_when_goal_is_far(damage):
    rows,probes,events,goal,pre=evidence()
    place,pre_place=calibrated_goals(goal,pre)
    if damage=='source':events[0]['source_validation_errors']=['changed']
    elif damage=='goal_frame':place['frame_id']='world'
    elif damage=='nan':pre_place['orientation']['w']=float('nan')
    else:events[1]['request']['start_state']['joint_state']['position'][-1]=.035
    with pytest.raises(ValueError) as error:
        seed.select(rows,probes,events,'cube',place,pre_place)
    assert not isinstance(error.value,seed.OutsideReuseEnvelope)


def test_refusal_restores_original_three_queries_and_binds_actual_seed_one(monkeypatch):
    node,state,response,_=runtime_fixture(monkeypatch)
    rows,probes,events,goal,pre=evidence()
    place,pre_place=calibrated_goals(goal,pre)
    node.use_nominal_placement_ik_seed=True
    node.grasp_candidate_prevalidation_results=rows;node.loaded_reverse_probe_audits=probes;node.private_prediction_events=events
    call,queries=client(node,response);monkeypatch.setattr(loaded,'call_prediction',call)
    before=deepcopy(state);completed=[]
    probe=loaded.Probe(node,state,place,pre_place,'measured_execution',completed.append,candidate_id='cube')
    probe.start()
    assert not node.failures and state==before and len(completed)==1
    assert [q.mode for q in queries]==[0,1]*3
    assert list(queries[0].start_state.joint_state.position)==HOME+[.025,.025]
    assert list(queries[2].start_state.joint_state.position)==[.5,-.785,1.5,-2.356,-1.,1.571,.785,.025,.025]
    assert list(queries[4].start_state.joint_state.position)==[-.5,-.785,-1.5,-2.356,1.,1.571,.785,.025,.025]
    assert all(q.waypoints==[node.to_pose(place)] for q in queries[::2])
    assert all('ik_seed_origin' not in r for r in probe.reports)
    assert 'nominal_ik_seed_hint' not in probe.audit
    assert sum(event['kind']=='start' for event in node.computation_budget.events)==1
    task=dict(use_nominal_placement_ik_seed=True,grasp_candidate_prevalidation_results=rows,
        loaded_reverse_branch_policy=loaded.POLICY,loaded_reverse_probe_audits=probes,
        private_prediction_events=events,selected_grasp_candidate_id='cube')
    assert not seed.readback_errors(task)
    for damage in ('refusal','coordinates','false_hint','disabled'):
        changed=deepcopy(task)
        audit=changed['loaded_reverse_probe_audits'][-1]
        if damage=='refusal':audit['nominal_ik_seed_refusal']['deltas']['pre_place']['rotation_rad']=0.
        elif damage=='coordinates':
            query=changed['private_prediction_events'][audit['reports'][1]['ik']['private_prediction_sequence']-1]['request']
            query['start_state']['joint_state']['position'][:7]=HOME
        elif damage=='false_hint':audit['nominal_ik_seed_hint']=dict(positions=HOME)
        else:changed['use_nominal_placement_ik_seed']=False
        assert seed.readback_errors(changed)


def test_cli_refuses_hint_without_guarded_loaded_diagnostic(monkeypatch,tmp_path,capsys):
    import sys
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
        '--use-nominal-placement-ik-seed'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *args,**kw:pytest.fail('unguarded hint launched a process'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'nominal placement IK seed requires' in capsys.readouterr().err


def test_enabled_hint_reaches_launch_but_default_is_unchanged(monkeypatch,tmp_path):
    from test_benchmark_telemetry import capture_launch
    import run_gazebo_physics_benchmark as runner
    monkeypatch.setattr(runner,'stop_gazebo_world',lambda _:None)
    command=capture_launch(runner,monkeypatch,tmp_path,False,use_nominal_placement_ik_seed=True,
        loaded_reverse_branch_policy=loaded.POLICY)
    assert command.count('use_nominal_placement_ik_seed:=true')==1
