"""Seed-one direction and provenance; no extra seeds, commands or budgets."""
from copy import deepcopy
import sys

import pytest
from panda_manipulation import private_loaded_reverse as loaded, placement_ik_seed as hints
from test_private_loaded_reverse import fixture, client, HOME
from test_placement_ik_seed import evidence
from test_loaded_path_precheck import pose


def run_probe(monkeypatch,*,enabled=True,mode_fail=None,bad_fraction=None,bad_margin=False):
    node,state,response,clock=fixture(monkeypatch)
    node.use_pre_place_first_ik_seed=enabled
    call,queries=client(node,response,mode_fail=mode_fail,bad_fraction=bad_fraction,bad_margin=bad_margin)
    def distinguish(n,query,report,success,failure):
        def received(value):
            if query.mode==1:
                value.trajectory.joint_trajectory.points[-1].positions[0]+=.02
                index=list(value.solution.joint_state.name).index('panda_joint1')
                value.solution.joint_state.position[index]+=.02
            success(value)
        call(n,query,report,received,failure)
    monkeypatch.setattr(loaded,'call_prediction',distinguish)
    before=deepcopy(state);completed=[]
    probe=loaded.Probe(node,state,node.candidate['place_pose'],node.candidate['pre_place_pose'],
                       'measured_execution',completed.append,candidate_id='cube')
    probe.start()
    assert state==before
    return node,probe,queries,completed,clock


def task_evidence(node,clock):
    clock[0]=11.;node.computation_budget.finish(False)
    return dict(use_pre_place_first_ik_seed=True,loaded_reverse_branch_policy=loaded.POLICY,
        use_ompl_for_place=True,use_cartesian_pre_place_transfer=False,
        loaded_reverse_probe_audits=node.loaded_reverse_probe_audits,loaded_reverse_execution_audits=[],
        private_prediction_events=node.private_prediction_events,computation_budget=node.computation_budget.snapshot(),
        shared_grasp_contract=dict(place_center=pose(.5,-.3,.15)),pre_place_height_offset=.12,
        grasp_candidate_prevalidation_min_joint_limit_margin=.01,final_state='FAILED')


def test_only_seed_one_changes_direction_and_uses_first_not_last_joint_endpoint(monkeypatch):
    node,probe,queries,completed,clock=run_probe(monkeypatch)
    assert not node.failures and len(completed)==1 and len(queries)==6
    assert [q.mode for q in queries]==[0,1]*3
    for i,(ik,preview) in enumerate(zip(queries[::2],queries[1::2])):
        a=node.candidate['pre_place_pose' if i==1 else 'place_pose']
        b=node.candidate['place_pose' if i==1 else 'pre_place_pose']
        assert ik.waypoints==[node.to_pose(a)] and preview.waypoints==[node.to_pose(b)]
        assert ik.phase==preview.phase=='ATTACHED_DESCENT'
        assert list(ik.start_state.joint_state.position[-2:])==[.025,.025]
        assert list(preview.start_state.joint_state.position[-2:])==[.025,.025]
    assert probe.reports[1]['pre_grasp_joint_positions']==HOME
    assert probe.reports[0]['pre_grasp_joint_positions'][0]==.02
    assert probe.reports[2]['pre_grasp_joint_positions'][0]==.02
    assert sum(e['kind']=='start' for e in node.computation_budget.events)==1
    assert loaded.SPEC['maximum_seeds']==3 and loaded.SPEC['original_budget_s']==40.
    assert loaded.readback_errors(task_evidence(node,clock))==[]


def test_default_route_and_legacy_evidence_stay_unchanged(monkeypatch):
    node,probe,queries,_,_=run_probe(monkeypatch,enabled=False)
    assert not node.failures and 'pre_place_first_seed_policy' not in probe.audit
    assert all('placement_seed_route' not in row for row in probe.reports)
    assert all(query.waypoints==[node.to_pose(node.candidate['place_pose'])] for query in queries[::2])


@pytest.mark.parametrize('fault',['flag','policy','route','wrong_seed','ik_goal','preview_goal','endpoint','start','fraction','margin'])
def test_reader_rejects_misdirected_or_unrequested_seed_evidence(monkeypatch,fault):
    node,probe,_,_,clock=run_probe(monkeypatch)
    task=task_evidence(node,clock);row=probe.reports[1]
    if fault=='flag':task['use_pre_place_first_ik_seed']=False
    elif fault=='policy':probe.audit['pre_place_first_seed_policy']='other'
    elif fault=='route':row['placement_seed_route']['pre_place_endpoint']='last'
    elif fault=='wrong_seed':probe.reports[0]['placement_seed_route']=deepcopy(loaded.PRE_PLACE_ROUTE)
    elif fault=='ik_goal':node.private_prediction_events[2]['request']['waypoints'][0]['position']['z']-=.12
    elif fault=='preview_goal':node.private_prediction_events[3]['request']['waypoints'][0]['position']['z']+=.12
    elif fault=='endpoint':row['pre_grasp_joint_positions']=row['reverse']['joint_positions'][-1][:]
    elif fault=='start':row['reverse']['joint_positions'][0][0]+=.001
    elif fault=='fraction':row['reverse']['fraction']=.99
    else:row['reverse']['joint_limit_margin']=.99
    assert loaded.readback_errors(task)


@pytest.mark.parametrize('mode',[0,1])
def test_new_route_geometric_failures_use_only_original_three_slots(monkeypatch,mode):
    node,probe,queries,completed,_=run_probe(monkeypatch,mode_fail=mode)
    assert not node.failures and len(queries)==3*(mode+1) and len(completed)==1
    assert not any(row['reverse_valid'] for row in probe.reports)


@pytest.mark.parametrize('fault',['fraction','margin'])
def test_partial_or_near_limit_downward_preview_is_never_promoted(monkeypatch,fault):
    node,probe,_,completed,_=run_probe(monkeypatch,bad_fraction=.99 if fault=='fraction' else None,bad_margin=fault=='margin')
    assert not node.failures and completed and not any(row['reverse_valid'] for row in probe.reports)


def test_nominal_pre_place_seed_hint_has_distinct_semantics_and_actual_goal_binding():
    rows,probes,events,goal,pre=evidence()
    probe=probes[0];probe['pre_place_first_seed_policy']=loaded.PRE_PLACE_FIRST
    probe['reports'][1]['placement_seed_route']=deepcopy(loaded.PRE_PLACE_ROUTE)
    report=rows[0]['loaded_path_checks'][0]
    report['selected_seed_index']=report['attempts'][0]['seed_index']=1
    report['seed_checks']=deepcopy(probe['reports'])
    events[0]['request']['waypoints']=[dict(position=pre['position'],orientation=pre['orientation'])]
    events[1]['request']['waypoints']=[dict(position=goal['position'],orientation=goal['orientation'])]
    value=hints.select(rows,probes,events,'cube',goal,pre,pre_place_first_enabled=True)
    assert value['policy']==hints.PRE_PLACE_POLICY and value['positions']==HOME
    assert not value['trajectory_reused'] and not value['measured_fingers_replaced']
    with pytest.raises(ValueError):hints.select(rows,probes,events,'cube',goal,pre)


def test_cli_rejects_unrequested_private_policy_before_launch(monkeypatch,tmp_path,capsys):
    import run_shared_hand_python_smoke as collector
    monkeypatch.setattr(sys,'argv',['run_shared_hand_python_smoke.py','--output-dir',str(tmp_path/'capture'),
                                  '--use-pre-place-first-ik-seed'])
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unguarded process launch'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'pre-place-first IK seed requires' in capsys.readouterr().err


def test_explicit_seed_option_reaches_launch_and_default_does_not(monkeypatch,tmp_path):
    from test_benchmark_telemetry import capture_launch
    import run_gazebo_physics_benchmark as runner
    monkeypatch.setattr(runner,'stop_gazebo_world',lambda _:None)
    default=capture_launch(runner,monkeypatch,tmp_path,False)
    assert not any('use_pre_place_first_ik_seed' in item for item in default)
    command=capture_launch(runner,monkeypatch,tmp_path,False,use_pre_place_first_ik_seed=True,
                           loaded_reverse_branch_policy=loaded.POLICY)
    assert command.count('use_pre_place_first_ik_seed:=true')==1


@pytest.mark.parametrize('fault',['none','ik_goal','preview_goal','start','endpoint'])
def test_exhausted_nominal_reader_binds_new_direction_before_continuing_search(fault):
    from test_nominal_branch_rejection import fixture as nominal_fixture
    node,report,candidate=nominal_fixture();node.use_pre_place_first_ik_seed=True
    audit=node.loaded_reverse_probe_audits[0]
    audit.update(pre_place_first_seed_policy=loaded.PRE_PLACE_FIRST,
                 place=pose(.25,-.4,.15,downward=True),pre_place=pose(.25,-.4,.27,downward=True))
    for row in audit['reports']:
        if row['seed_index']==1:row['placement_seed_route']=deepcopy(loaded.PRE_PLACE_ROUTE)
        ik_key,preview_key,_=loaded.preview_route(True,audit,row)
        for label,key in (('ik',ik_key),('reverse',preview_key)):
            query=node.private_prediction_events[row[label]['private_prediction_sequence']-1]['request']
            query.update(header=dict(frame_id='panda_link0'),
                         waypoints=[dict(position=deepcopy(audit[key]['position']),orientation=deepcopy(audit[key]['orientation']))],
                         start_state=dict(joint_state=dict(name=loaded.ARM+loaded.FINGERS,
                             position=row['reverse']['joint_positions'][0]+[.024,.024])))
    if fault=='ik_goal':node.private_prediction_events[2]['request']['waypoints'][0]['position']['z']-=.12
    elif fault=='preview_goal':node.private_prediction_events[3]['request']['waypoints'][0]['position']['z']+=.12
    elif fault=='start':node.private_prediction_events[3]['request']['start_state']['joint_state']['position'][0]+=.01
    elif fault=='endpoint':audit['reports'][0]['pre_grasp_joint_positions'][0]+=.01
    report['seed_checks']=deepcopy(audit['reports'])
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate) is (fault=='none')
