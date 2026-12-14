"""Qualification registration and refusal checks; fixtures are never physical trials."""
from copy import deepcopy
from types import SimpleNamespace
import pytest
from panda_manipulation import stock_obstacle_qualification as stock,resumable_experiment as flow
from test_goal_scene_regression import source_grade as goal_grade,COMMIT,RUNTIME,collector
from test_random_regression import task_grade
import run_stock_obstacle_qualification as cli


def test_postplan_hold_profile_only_changes_native_and_never_reuses_origin_slots():
    import run_postplan_hold_obstacle as new
    import run_scene_origin_obstacle as old
    ident='8'*32;first=old.protocol.plan(COMMIT,'obstacle','qualification',ident)
    latest=new.protocol.plan(COMMIT,'obstacle','qualification',ident)
    assert first['body']['tasks']==latest['body']['tasks'] and first['plan_id']!=latest['plan_id']
    with pytest.raises(ValueError):new.protocol.initial_journal(first)
    name=latest['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(latest,name,COMMIT)==new.protocol.source_capture_binding(latest,name)
    for b in ('native','python'):
        cmd=['task','--grasp-selection-policy','upright_cost_bias_v1']
        assert new.protocol.task_command(cmd,b)==old.protocol.task_command(cmd,b)+(['--native-postplan-hold'] if b=='native' else [])


def test_origin_registry_cannot_consume_old_qualification(tmp_path):
    import run_bounded_transfer_obstacle as old
    import run_scene_origin_obstacle as new
    ident='7'*32;old_plan=old.protocol.plan(COMMIT,'obstacle','qualification',ident)
    plan=new.protocol.plan(COMMIT,'obstacle','qualification',ident)
    assert old_plan['body']['tasks']==plan['body']['tasks'] and old_plan['plan_id']!=plan['plan_id']
    with pytest.raises(ValueError):new.protocol.initial_journal(old_plan)
    name=plan['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(plan,name,COMMIT)==new.protocol.source_capture_binding(plan,name)
    for b in ('python','native'):
        cmd=['task','--grasp-selection-policy','upright_cost_bias_v1']
        assert ('--use-scene-origin' in new.protocol.task_command(cmd,b))==(b=='python')
    s=new.Session.create(tmp_path/'origin',new.plan(COMMIT,'obstacle','qualification',ident,RUNTIME))
    assert s.summary()['task_unrun']==6 and not s.summary()['release_obstacle_limits_met']


def test_bounded_transfer_cannot_consume_scene_only_sources(tmp_path):
    import run_scene_handoff_qualification as old
    import run_bounded_transfer_obstacle as new
    ident='6'*32;first=old.protocol.plan(COMMIT,'obstacle','qualification',ident)
    plan=new.protocol.plan(COMMIT,'obstacle','qualification',ident)
    assert first['body']['tasks']==plan['body']['tasks'] and first['plan_id']!=plan['plan_id']
    with pytest.raises(ValueError):new.protocol.initial_journal(first)
    name=plan['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(plan,name,COMMIT)==new.protocol.source_capture_binding(plan,name)
    session=new.Session.create(tmp_path/'bounded',new.plan(COMMIT,'obstacle','qualification',ident,RUNTIME))
    assert session.summary()['task_unrun']==6 and not session.summary()['release_obstacle_limits_met']
    assert len(new.protocol.plan(COMMIT,'obstacle','cohort',ident)['body']['tasks'])==60
    for b in ('python','native'):
        cmd=['task','--grasp-selection-policy','upright_cost_bias_v1']
        assert ('--bound-transfer-derivatives' in new.protocol.task_command(cmd,b))==(b=='python')
        assert '--bound-transfer-derivatives' not in old.protocol.task_command(cmd,b)


def test_scene_sync_sources_and_commands_are_distinct(tmp_path):
    import run_scene_handoff_qualification as sync
    import run_settled_obstacle_qualification as prev
    ident='5'*32
    plan=sync.protocol.plan(COMMIT,'obstacle','qualification',ident)
    old=prev.protocol.plan(COMMIT,'obstacle','qualification',ident)
    assert old['body']['tasks']==plan['body']['tasks'] and plan['plan_id']!=old['plan_id']
    with pytest.raises(ValueError):sync.protocol.initial_journal(old)
    scene=plan['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(plan,scene,COMMIT)==sync.protocol.source_capture_binding(plan,scene)
    for backend in ('python','native'):
        cmd=['task','--grasp-selection-policy','upright_cost_bias_v1']
        assert ('--require-scene-handoff' in sync.protocol.task_command(cmd,backend))==(backend=='python')
        assert '--require-scene-handoff' not in prev.protocol.task_command(cmd,backend)
    session=sync.Session.create(tmp_path/'sync',sync.plan(COMMIT,'obstacle','qualification',ident,RUNTIME))
    assert session.summary()['task_unrun']==6 and not session.summary()['centered_qualification_passed']
    assert not session.summary()['release_obstacle_limits_met']
    with pytest.raises(ValueError):sync.qualification_reference(session.root,COMMIT,RUNTIME,'ignored','obstacle')
    with pytest.raises(ValueError):sync.plan(COMMIT,'obstacle','cohort',ident,RUNTIME)
    with pytest.raises(ValueError):sync.protocol.plan(COMMIT,'fixed','cohort',ident)
    cohort=sync.protocol.plan(COMMIT,'obstacle','cohort',ident)
    assert len(cohort['body']['sources'])==30 and len(cohort['body']['tasks'])==60
    assert sync.protocol.source_capture_binding(plan,scene)!=sync.protocol.source_capture_binding(cohort,scene)


def test_stationary_profile_rejects_previous_purpose_and_preserves_matrix(tmp_path):
    import run_settled_obstacle_qualification as new
    from panda_manipulation import pitched_obstacle_qualification as prev
    ident='4'*32;old=prev.plan(COMMIT,'obstacle','qualification',ident)
    plan=new.protocol.plan(COMMIT,'obstacle','qualification',ident)
    assert old['body']['tasks']==plan['body']['tasks'] and plan['plan_id']!=old['plan_id']
    with pytest.raises(ValueError):new.protocol.initial_journal(old)
    scene=plan['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(plan,scene,COMMIT)==new.protocol.source_capture_binding(plan,scene)
    for b in ('python','native'):
        cmd=['task','--grasp-selection-policy','upright_cost_bias_v1']
        assert ('--settled-transfer-handoff' in new.protocol.task_command(cmd,b))==(b=='python')
        assert '--settled-transfer-handoff' not in prev.task_command(cmd,b)
    store=new.Session.create(tmp_path/'settled',new.plan(COMMIT,'obstacle','qualification',ident,RUNTIME))
    assert store.summary()['task_unrun']==6 and not store.summary()['centered_qualification_passed']


def test_pivot_qualification_has_fresh_purpose_and_fixed_profile(tmp_path):
    import run_pitched_obstacle_qualification as new
    from panda_manipulation import connected_obstacle_qualification as prev
    run_id='3'*32;old=prev.plan(COMMIT,'obstacle','qualification',run_id)
    plan=new.protocol.plan(COMMIT,'obstacle','qualification',run_id)
    assert old['body']['tasks']==plan['body']['tasks'] and old['plan_id']!=plan['plan_id']
    row=plan['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(plan,row,COMMIT)==new.protocol.source_capture_binding(plan,row)
    with pytest.raises(ValueError):new.protocol.initial_journal(old)
    for backend in ('native','python'):
        cmd=new.protocol.task_command(['task','--grasp-selection-policy','upright_cost_bias_v1'],backend)
        assert '--stock-pitch-compensation' in cmd and '--verify-workcell-fk' in cmd
        assert ('--native-release-midpoints' if backend=='native' else '--outside-release-midpoints') in cmd
        assert '--stock-pitch-compensation' not in prev.task_command(['task','--grasp-selection-policy','upright_cost_bias_v1'],backend)
    store=new.Session.create(tmp_path/'pivot',new.plan(COMMIT,'obstacle','qualification',run_id,RUNTIME))
    assert store.summary()['task_unrun']==6 and not store.summary()['centered_qualification_passed']


def test_connected_native_requires_both_dispatched_loaded_clearances():
    transfer=dict(phase='ATTACHED_TRANSFER',stage='move to place',minimum_world_clearance_m=.005,controller_commanded=True)
    descent=dict(transfer,phase='ATTACHED_DESCENT',stage='lower object')
    assert not stock.native_loaded_clearance_errors([transfer,descent])
    for invalid in ([],[transfer],[descent],[transfer,transfer],
                    [transfer,dict(descent,controller_commanded=False)],
                    [transfer,dict(descent,stage='move to place')]):
        assert stock.native_loaded_clearance_errors(invalid)
    for value in (True,None,float('inf'),float('nan'),.00499):
        assert stock.native_loaded_clearance_errors([transfer,dict(descent,minimum_world_clearance_m=value)])


def test_connected_qualification_requires_own_source_and_backend_policies(tmp_path):
    from panda_manipulation import connected_obstacle_qualification as connected
    import run_connected_obstacle_qualification as v2
    run_id='2'*32
    old=stock.plan(COMMIT,'obstacle','qualification',run_id)
    new=connected.plan(COMMIT,'obstacle','qualification',run_id)
    assert old['body']['tasks']==new['body']['tasks'] and old['plan_id']!=new['plan_id']
    scene=new['body']['sources'][0]['scene_id']
    assert collector.planned_source_binding(new,scene,COMMIT)==connected.source_capture_binding(new,scene)
    assert connected.source_capture_binding(new,scene)!=stock.source_capture_binding(old,scene)
    store=v2.Session.create(tmp_path/'connected',v2.plan(COMMIT,'obstacle','qualification',run_id,RUNTIME))
    assert store.summary()['policy']==v2.POLICY and store.summary()['task_unrun']==6
    with pytest.raises(ValueError):cli.Session(store.root)
    with pytest.raises(ValueError):stock.initial_journal(new)
    with pytest.raises(ValueError):connected.initial_journal(old)
    for backend,wanted in [('native','--native-model-palm-clearance'),('python','--outside-shape-timing')]:
        cmd=connected.task_command(['task','--grasp-selection-policy','upright_cost_bias_v1'],backend)
        assert wanted in cmd and '--verify-workcell-fk' in cmd and '--observe-probe-contacts' not in cmd
        assert wanted not in stock.task_command(['task','--grasp-selection-policy','upright_cost_bias_v1'],backend)


def test_plan_only_admits_three_fresh_sources_and_six_nonreplaceable_slots(tmp_path):
    s=cli.Session.create(tmp_path/'q',cli.plan(COMMIT,'obstacle','qualification','1'*32,RUNTIME))
    assert (s.summary()['planned_sources'],s.summary()['planned_tasks'],s.summary()['task_unrun'])==(3,6,6)
    assert s.summary()['policy']==cli.POLICY and not s.summary()['centered_qualification_passed']
    with pytest.raises(ValueError):cli.goal.Session(s.root)
    with pytest.raises(ValueError):stock.plan(COMMIT,'obstacle','cohort','1'*32)
    bad=deepcopy(s.base);bad['body']['stock_workcell']['physical_slots']=5
    with pytest.raises(ValueError):stock.initial_journal(bad)
    for row in s.rows['sources']:
        assert collector.planned_source_binding(s.base,row['scene_id'],COMMIT)['candidate']==stock.CENTERED
    for backend in ('native','python'):
        c=stock.task_command(['tool','--grasp-selection-policy','upright_cost_bias_v1'],backend)
        assert '--verify-workcell-fk' in c and '--observe-probe-contacts' not in c
        assert ('--native-center-stock-pinch' if backend=='native' else '--center-stock-pinch') in c


@pytest.mark.parametrize('failed',[False,True])
def test_parent_sources_cannot_be_substituted_and_any_failed_slot_denies_six_of_six(tmp_path,failed):
    s=cli.Session.create(tmp_path/'q',cli.plan(COMMIT,'obstacle','qualification','1'*32,RUNTIME));s.begin_segment(RUNTIME)
    for row in s.rows['sources']:
        source=s.begin('sources',row['scene_id']);source.mkdir(parents=True)
        flow.atomic(source/'fixture.json',dict(unit_test=True))
        v=goal_grade(SimpleNamespace(base=s.base['body']['parent_plan']),row)
        with pytest.raises(ValueError):stock.validate_binding(v['input_binding'],row,COMMIT,RUNTIME['selected_sensor_runtime'],s.base)
        v['input_binding']['acquisition_binding']=stock.source_capture_binding(s.base,row['scene_id'])
        s.terminal('RECORDED',verdict=v,return_code=0)
    corpus=stock.make_corpus(s.base,s.project(),RUNTIME)
    flow.atomic(s.root/'corpus.json',corpus);s.append('CORPUS',corpus)
    for i,row in enumerate(s.rows['tasks']):
        d=s.begin('tasks',row['case_id']);d.mkdir(parents=True);flow.atomic(d/'fixture.json',dict(unit_test=True))
        code=int(failed and i==1);s.terminal('RECORDED',verdict=task_grade(row,code),return_code=code)
    s.append('COMPLETED',{})
    assert s.summary()['centered_qualification_passed'] is (not failed)
    assert s.summary()['stable_acceptance_completed'] is False
