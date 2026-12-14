from copy import deepcopy
from hashlib import sha256
import json
from types import SimpleNamespace

import pytest

from diagnostics import run_pad_contact_clock_witness as witness, sdk_cpu_partition as masks
from diagnostics.run_pad_contact_clock_witness import (
    comparison_verdict,matched_native_exposure,sealed_supervision,verify_affinity,verify_split_resume,
)


def layout():
    return masks.partition(range(32),lambda c:{2*(c//2),2*(c//2)+1})


@pytest.mark.parametrize('policy,monotonic', [(witness.SINGLE_POLICY,False),(witness.MONOTONIC_SINGLE_POLICY,True)])
def test_single_replay_keeps_its_frozen_clock_and_has_no_affinity(tmp_path,monkeypatch,policy,monotonic):
    plan=dict(policy=policy,formal_slots=0,retries=0,task=['frozen'],runtime={'source':'candidate'})
    path=tmp_path/'plan.json'
    path.write_text(json.dumps(plan))
    snapshot={'snapshot_id':'sealed'}
    monkeypatch.setattr(witness,'replay_witness_source',lambda out,value: snapshot)
    def replay(directory,name,runtime,seen,*,monotonic_diagnostic):
        assert directory==tmp_path/'probe' and name=='probe'
        assert runtime==plan['runtime'] and seen is snapshot
        assert monotonic_diagnostic is monotonic
        return {'formal_slots':0},None,None
    monkeypatch.setattr(witness,'replay_case',replay)
    assert witness.replay_single(tmp_path)=={'formal_slots':0}
    for mutation in ({'layout':{}},{'tasks':{}},{'formal_slots':1},{'retries':1}):
        path.write_text(json.dumps(dict(plan,**mutation)))
        with pytest.raises(ValueError,match='not a sealed single witness'):
            witness.replay_single(tmp_path)


def test_paced_witness_keeps_reference_and_checks_both_commands(tmp_path,monkeypatch):
    scene='obstacle.negative_y_barrier.01'
    old=dict(source_commit='reference',dirty='',simulation_pacing_profile='gazebo_rtf_055_v1')
    current=dict(old,source_commit='diagnostic')
    def runtime(clock,*,pacing):
        assert clock=='frozen-clock' and pacing==old['simulation_pacing_profile']
        return current
    monkeypatch.setattr(witness,'runtime_identity',runtime)
    monkeypatch.setattr(witness.registry,'task_command',lambda cmd,*_,**__:cmd)
    with pytest.raises(ValueError,match='passive monotonic'):
        witness.witness_runtime(old,'frozen-clock',single_monotonic=False)
    assert witness.witness_runtime(old,'frozen-clock',single_monotonic=True)==current
    snap=tmp_path/'source/snapshot.json'
    acquire=witness.source_argv(tmp_path,scene,current)
    task=witness.task_argv(scene,tmp_path/'probe/python',snap,current)
    assert acquire[-2:]==task[-2:]==['--simulation-pacing-profile','gazebo_rtf_055_v1']
    record=dict(policy=witness.MONOTONIC_SINGLE_POLICY,formal_slots=0,retries=0,
                reference={'scene_id':scene},runtime=current,acquire=acquire,task=task)
    monkeypatch.setattr(witness,'replay_witness_source',lambda *_:'snapshot')
    monkeypatch.setattr(witness,'replay_case',lambda *_,**__:({'formal_slots':0},None,None))
    path=tmp_path/'plan.json'
    path.write_text(json.dumps(record))
    assert witness.replay_single(tmp_path)=={'formal_slots':0}
    for field in ('acquire','task'):
        path.write_text(json.dumps(dict(record,**{field:record[field][:-2]})))
        with pytest.raises(ValueError,match='acquisition or task command differs'):
            witness.replay_single(tmp_path)


def test_formal_fixed_reference_binds_retained_failure_and_not_lifecycle_crash(tmp_path,monkeypatch):
    import run_pad_formal_regression as formal
    scene=witness.FORMAL_FIXED_SCENE
    out=tmp_path/'attempt_001'
    out.mkdir()
    result=out/'result.json'
    result.write_text(json.dumps({'strict_shutdown_verified':True}))
    row=dict(backend='python',status='RECORDED',verdict=dict(integrity_verified=True,passed=False,
        evidence_files_sha256={'result.json':sha256(result.read_bytes()).hexdigest()}),
        scene_id=scene,case_id=scene+'.python',attempts=[{'directory':'attempt_001'}])
    crash=dict(row,verdict=dict(row['verdict'],integrity_verified=False))
    verified=[]
    store=SimpleNamespace(state='HALTED',root=tmp_path,plan={'plan_id':'formal',
        'body':dict(runtime={'source_commit':'old'},source_commit='old')},
        base={'body':dict(family='fixed',mode='cohort')},rows={'tasks':[row,crash]},
        summary=lambda:{'head_event_id':'head'},verify_evidence=lambda:verified.append(True))
    monkeypatch.setattr(formal,'NormalSession',lambda _:store)
    refusal=dict(stage='cartesian_place_descent_stage_2_of_6',publication_gap_already_over_limit=True,
                 bracket_contacts_bilateral=True)
    monkeypatch.setattr(witness,'replay_gap',lambda _:refusal)
    runtime,ref=witness.reference_refusal(tmp_path,formal_fixed=True)
    assert verified==[True] and runtime=={'source_commit':'old'}
    assert ref['case_id']==scene+'.python' and ref['head_event_id']=='head' and ref['session_plan_id']=='formal'
    refusal['publication_gap_already_over_limit']=False
    with pytest.raises(ValueError,match='publication-side'):
        witness.reference_refusal(tmp_path,formal_fixed=True)
    result.write_text('{}')
    with pytest.raises(ValueError,match='changed'):
        witness.reference_refusal(tmp_path,formal_fixed=True)


def test_formal_fixed_witness_freezes_the_same_runtime_except_exit_policy(tmp_path,monkeypatch):
    old=dict(source_commit='b'*40,dirty='',simulation_pacing_profile='gazebo_rtf_055_v1',
             sensor='serialized',controller='signed',control_bridge_exit=dict(
                 policy=witness.ORDERED_EXIT,bridge_sha256='b'*64))
    commit='a'*40
    current=dict(old,source_commit=commit,control_bridge_exit=dict(
        old['control_bridge_exit'],policy=witness.ORDERED_ACQUISITION_EXIT))
    def identity(clock,*,pacing,bridge_exit):
        assert (clock,pacing,bridge_exit)==('clock','gazebo_rtf_055_v1',witness.ORDERED_ACQUISITION_EXIT)
        return current
    monkeypatch.setattr(witness,'runtime_identity',identity)
    assert witness.witness_runtime(old,'clock',single_monotonic=True,formal_fixed=True)==current
    current['controller']='different'
    with pytest.raises(ValueError,match='same installed'):
        witness.witness_runtime(old,'clock',single_monotonic=True,formal_fixed=True)
    current['controller']='signed'

    monkeypatch.setattr(witness,'ROOT',tmp_path)
    reference_dir=tmp_path/'artifacts/runs/reference'
    reference_dir.mkdir(parents=True)
    out=reference_dir.with_name('diagnostic')
    out.mkdir()
    plugin=reference_dir/'libpanda_step_witness.so'
    plugin.write_bytes(b'archived passive witness')
    scene=witness.FORMAL_FIXED_SCENE
    reference=dict(directory=str(reference_dir),scene_id=scene,head_event_id='original')
    monkeypatch.setattr(witness,'reference_refusal',lambda path,*,formal_fixed:(old,reference))
    monkeypatch.setattr(witness.registry,'task_command',lambda cmd,*_,**__:cmd)
    monkeypatch.setattr(witness,'replay_witness_source',lambda *_:'snapshot')
    monkeypatch.setattr(witness,'replay_case',lambda *_,**kwargs:({'monotonic':kwargs['monotonic_diagnostic']},None,None))
    records=dict(policy=witness.FORMAL_FIXED_POLICY,formal_slots=0,retries=0,reference=reference,runtime=current,
        plugin=str(plugin),plugin_sha256=sha256(plugin.read_bytes()).hexdigest(),
        acquire=witness.source_argv(out,scene,current),
        task=witness.task_argv(scene,out/'probe/python',out/'source/snapshot.json',current))
    path=out/'plan.json'
    path.write_text(json.dumps(records))
    acquisition=out/'acquisition_plan.json'
    acquisition.write_text(json.dumps(witness.registry.plan(commit,'fixed','qualification','1'*32)))
    assert witness.replay_single(out)=={'monotonic':True}
    acquisition.write_text(json.dumps(witness.registry.plan(commit,'random','qualification','1'*32)))
    with pytest.raises(ValueError,match='acquisition plan differs'):
        witness.replay_single(out)
    records['reference']=dict(reference,head_event_id='rewritten')
    path.write_text(json.dumps(records))
    with pytest.raises(ValueError,match='sealed fixed reference'):
        witness.replay_single(out)


def test_missing_task_terminal_is_not_a_negative_result_or_a_pass():
    reason='trial timed out after 240s; last task activity: Executing return_home.'
    result={'final_state':'FAILED','pipeline_result':{},'errors':[reason]}
    row={'physical_success':True,'integrity_errors':[],'reason':None}
    expected=(witness.MISSING_TERMINAL,None,None)
    assert witness.assess_task_timing({},result,row,monotonic_trace=True)==expected
    assert row['physical_success'] is False and row['reason']==reason
    assert row['integrity_errors']==['task lacks a terminal with sealed arm timing events']
    assert witness.assess_task_timing({}, {'pipeline_result':{'final_state':'FAILED','arm_timing_events':[]}},
                                      {'physical_success':False,'integrity_errors':[]},
                                      monotonic_trace=True)==('receipt_gap_not_reproduced',None,None)


def test_partition_reserves_whole_sibling_groups_without_changing_worker_count():
    v=layout()
    assert len(v['render'])==len(v['execution'])==16
    assert set(v['render']).isdisjoint(v['execution'])
    assert set(v['render'])|set(v['execution'])==set(v['allowed'])
    assert all(set(pair)<=set(v['render']) or set(pair)<=set(v['execution']) for pair in v['siblings'])
    with pytest.raises(ValueError,match='complete sibling'):
        masks.partition(range(31),lambda c:{2*(c//2),2*(c//2)+1})
    with pytest.raises(ValueError,match='eight render cores'):
        masks.partition(range(20),lambda c:{2*(c//2),2*(c//2)+1})


@pytest.mark.parametrize('split',[False,True])
def test_affinity_only_touches_identified_sdk_threads_and_readbacks_fail_closed(monkeypatch,split):
    v=layout();sdk={'pid':20,'start_ticks':30,'pgid':1}
    rows=[dict(tid=20+i,comm=f'llvmpipe-{i-1}' if i else 'gzserver',start_ticks=130+i,affinity=v['allowed'])
          for i in range(9)]
    applied=[]
    monkeypatch.setattr(masks,'task_snapshot',lambda pid:deepcopy(rows) if pid==20 else pytest.fail('unrelated PID'))
    monkeypatch.setattr(masks,'identity',lambda p:{k:r[k] for r in rows if r['tid']==int(p.parent.name)
                                                  for k in ('tid','comm','start_ticks')})
    def set_mask(tid,cpus):
        row=next(r for r in rows if r['tid']==tid)
        applied.append(tid);row['affinity']=cpus
    monkeypatch.setattr(masks.os,'sched_setaffinity',set_mask)
    m=masks.Monitor(v,split=split,owner=lambda ident:ident==sdk)
    m.observe(sdk);m.observe(sdk)
    assert applied==(list(range(20,29)) if split else [])
    assert rows==masks.expected(rows,v,split)
    rows[-1]['affinity']=[]
    with pytest.raises(ValueError,match='observed SDK affinity'):m.observe(sdk)
    with pytest.raises(ValueError,match='identity changed'):m.observe(dict(sdk,start_ticks=31))


def timeline(gaps):
    rows={};steady=1_000_000_000
    for step in range(30_001):
        rows[10_000_000_000+step*1_000_000]=(step+1,steady,0)
        steady+=52_000_000 if step<gaps else 1_000_000
    return dict(world_step=rows,gazebo_contact_receipt=rows.copy())


def test_matched_native_comparison_needs_exact_steps_exposure_and_physical_success():
    a,b=timeline(8),timeline(3)
    p=matched_native_exposure([a,b])
    assert [r['intervals'] for r in p['profiles']]==[30_000,30_000]
    assert [r['coincident_over_50ms'] for r in p['profiles']]==[8,3]
    baseline=dict(task=dict(physical_success=False,integrity_errors=[]));split=dict(task=dict(physical_success=True,integrity_errors=[]))
    assert comparison_verdict(p,[baseline,split],[])=='split_associated_with_fewer_stalls_in_this_pair'
    assert comparison_verdict(p,[baseline,baseline],[])=='preregistered_reduction_with_physical_completion_not_observed'
    assert comparison_verdict(p,[baseline,split],['bad scope'])=='inconclusive_capture_not_comparable'
    del b['gazebo_contact_receipt'][10_001_000_000]
    with pytest.raises(ValueError,match='exact adjacent'):matched_native_exposure([a,b])


def test_monitor_log_waits_for_matching_physical_terminal_and_ignores_partial_line(tmp_path):
    path=tmp_path/'trial.log';end=masks.TerminalLog(path)
    task={'final_state':'SUCCESS'}
    path.write_text('[gazebo_pick_pipeline]: {"final_state":"WAITING"}\n')
    assert end.observe() is None
    with path.open('a') as stream:
        stream.write('[gazebo_pick_pipeline]: '+json.dumps(task)+'\n')
        stream.write('[gazebo_pick_validator]: {"final_state":"FAILED","pipeline_state":"FAILED","lift_delta_m":0}\n')
    assert end.observe() is None
    with path.open('a') as stream:stream.write('[gazebo_pick_validator]: {"final_state":"SUCCESS",')
    assert end.observe() is None
    with path.open('a') as stream:stream.write('"pipeline_state":"SUCCESS","lift_delta_m":0.12}\n')
    sealed=end.observe()
    assert sealed['task_sha256']==masks.digest(task) and sealed['physical_state']=='SUCCESS'
    assert end.observe()==sealed


@pytest.mark.parametrize('fault,reason',[
    (None,None),('hash','snapshot digest'),('mask','snapshot digest'),
    ('count','does not match'),('command','do not bracket'),('terminal','do not bracket'),
])
def test_archived_affinity_must_prove_masks_and_bound_every_arm_send(fault,reason):
    v=layout()
    sdk=dict(pid=20,start_ticks=30,pgid=1)
    rows=[dict(tid=20+i,comm='gzserver' if not i else f'llvmpipe-{i-1}',start_ticks=30+i) for i in range(9)]
    rows=masks.expected(rows,v,True)
    if fault=='mask':rows[0]['affinity']=v['allowed']
    sha=masks.digest(rows)
    if fault=='hash':sha='forged'
    task=dict(final_state='SUCCESS',arm_action_deadline_events=[
        dict(transport_attempted=True,sent_monotonic_s=2. if fault!='command' else 4.),
        dict(transport_attempted=False,sent_monotonic_s=8.)])
    log_terminal=dict(task_sha256=masks.digest(task),task_state='SUCCESS',physical_state='SUCCESS',log_end_offset=24)
    end=dict(log_terminal,observed_monotonic_ns=4_000_000_000)
    if fault=='terminal':end['log_end_offset']+=1
    obs=[dict(monotonic_ns=t,threads=len(rows),sha256=sha) for t in (1_000_000_000,3_000_000_000)]
    if fault=='count':obs[1]['threads']+=1
    affinity=dict(sdk=sdk,layout=v,split=True,first=rows,last=rows,observations=obs,snapshots={sha:rows},terminal=end)
    if reason:
        with pytest.raises(ValueError,match=reason):verify_affinity(affinity,v,True,sdk,task,log_terminal)
    else:
        verify_affinity(affinity,v,True,sdk,task,log_terminal)


def test_archived_supervision_never_relaunches_a_partial_case(tmp_path):
    p=tmp_path/'python-supervision.json'
    with pytest.raises(FileNotFoundError):sealed_supervision(tmp_path,'python')
    assert not list(tmp_path.iterdir())
    receipt=dict(return_code=0,cancelled=False,cleanup=dict(forced=False,remaining=[],visibility_error=None),
                 producer_result_present=True)
    p.write_text(json.dumps(receipt))
    with pytest.raises(ValueError,match='unproven collector exit'):sealed_supervision(tmp_path,'python')
    assert list(tmp_path.iterdir())==[p]
    (tmp_path/'python.log').touch()
    (tmp_path/'python').mkdir()
    (tmp_path/'python/result.json').write_text('{}')
    assert sealed_supervision(tmp_path,'python')==receipt
    receipt['cleanup']['visibility_error']='ownership unknown'
    p.write_text(json.dumps(receipt))
    with pytest.raises(ValueError,match='unproven collector exit'):sealed_supervision(tmp_path,'python')


def test_split_resume_binds_file_bytes_and_acquisition_not_a_cross_case_clock(tmp_path):
    plan=b'{ "plan": true }\n'
    body=b'{"trace_sha256": "sealed"}\n'
    snapshot=dict(snapshot_id='source')
    (tmp_path/'plan.json').write_bytes(plan)
    (tmp_path/'baseline').mkdir()
    (tmp_path/'baseline/diagnostic.json').write_bytes(body)
    resume=dict(policy='resume_only_unstarted_split_v1',plan_sha256=sha256(plan).hexdigest(),
        baseline_diagnostic_sha256=sha256(body).hexdigest(),baseline_trace_sha256='sealed',
        snapshot_id='source',resumed_monotonic_ns=1,formal_slots=0,baseline_rerun=False)
    (tmp_path/'resume-split.json').write_text(json.dumps(resume))
    baseline=dict(trace_sha256='sealed',sdk_affinity=dict(terminal=dict(observed_monotonic_ns=1000)))
    verify_split_resume(tmp_path,baseline,snapshot)
    (tmp_path/'plan.json').write_bytes(plan+b'\n')
    with pytest.raises(ValueError,match='sealed baseline'):verify_split_resume(tmp_path,baseline,snapshot)
