from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import pytest

import run_pad_formal_regression as cli
from capture_controlled_rgbd_snapshot import planned_source_binding
from panda_manipulation import bounded_obstacle_qualification as bounded, pad_release_admission as admission, regression_scene
from panda_manipulation import qualified_python_success as success_path
from panda_manipulation.finger_contact_geometry import (
    FLAT,PAD_FORMAL_POLICY,PAD_FORMAL_STOP_POLICY,fixed_pad_scope,require_pad_stop)
from panda_manipulation.arm_stop_clock import POLICY as STOP_CLOCK_POLICY
from panda_manipulation.gazebo_stop_ack import CLIENT_SHA_KEY, SUPERVISOR_SHA_KEY
from panda_manipulation.rgbd_bridge_partition import (
    EXIT_OPTION,EXIT_RUNTIME_KEY,ORDERED_EXIT,ORDERED_EXIT_POLICIES,ORDERED_RECOVERY_RGBD_EXIT,
    ORDERED_SPLIT_EXIT_POLICIES,ORDERED_TYPED_RGBD_EXIT_POLICIES,
)
from test_bounded_hand_obstacle import runtime as base_runtime


def fixture():
    runtime=dict(base_runtime(),**{bounded.PAD_MODEL_KEY:'a'*64,bounded.PAD_SPAWN_KEY:'b'*64,
                                   bounded.PAD_STOP_CLOCK_KEY:STOP_CLOCK_POLICY})
    refs={family:dict(directory='/qualification/'+family,plan_id=str(i+1)*64,head_event_id=str(i+5)*64)
          for i,family in enumerate(admission.QUAL_COUNTS)}
    return runtime,refs


POSE_OPTION='--target-pose-acquisition-profile'


def pose_runtime(runtime):
    return dict(runtime,**{regression_scene.PACING_KEY:regression_scene.PACED_055,
                           regression_scene.TARGET_POSE_PROFILE_KEY:regression_scene.TARGET_POSE_100_HZ})


def test_formal_certificate_binds_exact_four_unique_receipts_and_runtime():
    runtime,refs=fixture();cert=admission.seal(runtime,refs)
    assert admission.validate(cert,runtime)==refs
    for rejected in ({k:v for k,v in refs.items() if k!='stop'},dict(refs,stop=refs['fixed']),
                     dict(refs,stop=dict(refs['stop'],directory='relative'))):
        with pytest.raises(ValueError,match='four distinct'):admission.seal(runtime,rejected)
    with pytest.raises(ValueError,match='source/runtime'):
        admission.validate(cert,dict(runtime,**{bounded.PAD_SPAWN_KEY:'c'*64}))
    with pytest.raises(ValueError,match='source/runtime'):
        admission.validate(cert,dict(runtime,source_commit='f'*40))
    wrong=deepcopy(cert);wrong['body']['formal_slots']['stop']=1
    with pytest.raises(ValueError,match='source/runtime'):admission.validate(wrong,runtime)


@pytest.mark.parametrize('enabled',[False,True])
def test_all_formal_sessions_have_unique_mode_bindings_and_exact_160_slots(tmp_path,enabled):
    runtime,refs=fixture()
    if enabled:runtime=pose_runtime(runtime)
    cert=admission.seal(runtime,refs)
    enrolled=0
    for i,(family,count) in enumerate(admission.FORMAL_COUNTS.items()):
        plan=cli.formal_plan(runtime,family,str(i+1)*32,cert)
        session=cli.StopSession if family=='stop' else cli.NormalSession
        store=session.create(tmp_path/family,plan);summary=store.summary()
        assert (summary['formal_slots'],summary['task_unrun'],summary['recorded_tasks'])==(count,count,0)
        assert summary['release_family_passed'] is summary['stable_acceptance_completed'] is False
        assert store.plan['body']['qualification']==refs[family]
        old=cli.stop.PadStopSession if family=='stop' else cli.normal.Session
        with pytest.raises(ValueError):old(store.root)
        scene=store.rows['sources'][-1]['scene_id'];commit=runtime['source_commit']
        binding=planned_source_binding(store.base,scene,commit)
        child=cli.flow.read(store.root/'acquisition_plan.json')
        parent,wrapped_id=regression_scene.resolve_target_pose_acquisition(child,scene,
            **regression_scene.world_options(runtime))
        assert parent==store.base
        assert (wrapped_id is not None) is enabled
        if enabled:assert wrapped_id==child['plan_id']!=store.base['plan_id']
        else:assert child==store.base
        assert binding['mode']=='cohort'
        if family=='stop':
            assert binding['policy']==PAD_FORMAL_STOP_POLICY and scene=='fixed.nominal.10'
            require_pad_stop({'body':{'source_commit':commit,'acquisition_binding':binding}},'a'*64,guarded=True,scene=scene)
        else:
            assert binding['policy']==PAD_FORMAL_POLICY
            args=dict(scene=scene,guarded=True,lift_time='off',hand=bounded.HAND_POLICY,release=bounded.QUINTIC_RELEASE)
            assert fixed_pad_scope(True,FLAT,**args,binding=binding)==FLAT
            with pytest.raises(ValueError):fixed_pad_scope(True,FLAT,**args,binding=dict(binding,mode='qualification'))
        enrolled+=summary['formal_slots']
    assert enrolled==160


def fake_qualification(runtime,refs,family):
    slots=admission.QUAL_COUNTS[family]
    return SimpleNamespace(root=Path(refs[family]['directory']),state='COMPLETED',
        plan={'body':{'runtime':runtime,'source_commit':runtime['source_commit'],'execution_profile':cli.profiles.FULL_RESET}},
        base={'body':{'family':family,'mode':'qualification','tasks':[{}]*slots,'sources':[{}]*(slots//2)}},
        rows={'tasks':[{'verdict':{'passed':True}}]*slots},summary=lambda:dict(recorded_tasks=slots,source_successes=slots//2))


def test_actual_admission_replays_all_families_and_rejects_mixed_source_before_replay(monkeypatch):
    runtime,refs=fixture();seen=[]
    sessions={f:fake_qualification(runtime,refs,f) for f in refs}
    monkeypatch.setattr(cli,'private_dir',Path)
    monkeypatch.setattr(cli,'qualification_session',lambda f,p:sessions[f])
    def replay(path,commit,current,profile,family,**options):
        assert current==runtime and commit==runtime['source_commit']
        seen.append(family);return refs[family]
    monkeypatch.setattr(cli.normal.base,'qualification_reference',replay)
    paths={f:r['directory'] for f,r in refs.items()}
    assert cli.verify_qualification_set(runtime,paths)==admission.seal(runtime,refs)
    assert seen==list(refs)
    seen.clear();sessions['stop'].plan['body']['source_commit']='e'*40
    with pytest.raises(ValueError,match='completed pad qualification required: stop'):
        cli.verify_qualification_set(runtime,paths)
    assert seen==[]
    sessions['stop'].plan['body']['source_commit']=runtime['source_commit'];sessions['random'].rows['tasks'][0]['verdict']['passed']=False
    with pytest.raises(ValueError,match='completed pad qualification required: random'):
        cli.verify_qualification_set(runtime,paths)
    assert seen==[]


@pytest.mark.parametrize('family',['obstacle','fixed','random','stop'])
@pytest.mark.parametrize('enabled',[False,True])
@pytest.mark.parametrize('ordered,registered',[
    *((order, None) for order in (None, *ORDERED_EXIT_POLICIES)),
    *((order, success_path.POLICY) for order in ORDERED_SPLIT_EXIT_POLICIES),
])
def test_frozen_pacing_and_exit_flows_to_the_right_collectors(tmp_path,family,ordered,registered,enabled):
    runtime,_=fixture()
    runtime[regression_scene.PACING_KEY]=regression_scene.PACED_055
    if enabled:runtime=pose_runtime(runtime)
    if ordered:
        runtime[EXIT_RUNTIME_KEY]=dict(policy=ordered,bridge_sha256='a'*64)
        if ordered in ORDERED_TYPED_RGBD_EXIT_POLICIES:
            runtime[EXIT_RUNTIME_KEY][CLIENT_SHA_KEY]='b'*64
        if ordered==ORDERED_RECOVERY_RGBD_EXIT:
            runtime[EXIT_RUNTIME_KEY][SUPERVISOR_SHA_KEY]='c'*64
    runtime=success_path.bind_runtime(runtime,registered)
    commit=runtime['source_commit']
    if family=='stop':
        session=cli.stop.PadStopSession
        plan=cli.stop.plan(commit,'qualification','1'*32,runtime,
                           acquisition_protocol=session.cohort_protocol,session_policy=session.policy)
        driver=cli.stop.Adapter.collector_argv
    else:
        session=cli.normal.Session
        plan=cli.normal.plan(commit,family,'qualification','1'*32,runtime)
        driver=lambda store,group,row,out:cli.normal.Adapter(store).command(store,group,row,out)
    s=session.create(tmp_path/family,plan)
    flag='--simulation-pacing-profile'
    child=cli.flow.read(s.root/'acquisition_plan.json')
    for source in s.rows['sources']:
        source_cmd=driver(s,'sources',source,s.root/'new-source')
        assert EXIT_OPTION not in source_cmd
        assert success_path.OPTION not in source_cmd
        assert source_cmd[source_cmd.index(flag)+1]==regression_scene.PACED_055
        parent,wrapped_id=regression_scene.resolve_target_pose_acquisition(child,source['scene_id'],
            **regression_scene.world_options(runtime))
        assert parent==s.base and (wrapped_id is not None) is enabled
        binding=planned_source_binding(parent,source['scene_id'],commit)
        if enabled:assert source_cmd.count(POSE_OPTION)==1 and source_cmd[source_cmd.index(POSE_OPTION)+1]==regression_scene.TARGET_POSE_100_HZ
        else:assert POSE_OPTION not in source_cmd
        assert binding['mode']=='qualification'
        source.update(status='RECORDED',verdict={'passed':True},attempts=[{'directory':'source'}])
    for row in s.rows['tasks']:
        cmd=driver(s,'tasks',row,s.root/'new-task')
        assert cmd.count(flag)==1 and cmd[cmd.index(flag)+1]==regression_scene.PACED_055
        if enabled:assert cmd.count(POSE_OPTION)==1 and cmd[cmd.index(POSE_OPTION)+1]==regression_scene.TARGET_POSE_100_HZ
        else:assert POSE_OPTION not in cmd
        if ordered:
            assert cmd.count(EXIT_OPTION)==1 and cmd[cmd.index(EXIT_OPTION)+1]==ordered
        else:
            assert EXIT_OPTION not in cmd
        if '--timeout-s' in cmd:assert cmd[cmd.index('--timeout-s')+1]=='240'
        if registered is not None and family!='stop' and row['backend']=='python':
            assert cmd.count(success_path.OPTION)==1 and cmd[cmd.index(success_path.OPTION)+1]==registered
        else:
            assert success_path.OPTION not in cmd


def test_formal_admission_rejects_one_nominal_qualification_among_paced_ones(monkeypatch):
    nominal,refs=fixture()
    paced=dict(nominal,**{regression_scene.PACING_KEY:regression_scene.PACED_055})
    sessions={f:fake_qualification(nominal if f=='stop' else paced,refs,f) for f in refs}
    monkeypatch.setattr(cli,'private_dir',Path)
    monkeypatch.setattr(cli,'qualification_session',lambda f,p:sessions[f])
    monkeypatch.setattr(cli.normal.base,'qualification_reference',lambda *_args,**_kw:pytest.fail('replayed mixed pacing'))
    paths={f:r['directory'] for f,r in refs.items()}
    with pytest.raises(ValueError,match='qualification required: stop'):
        cli.verify_qualification_set(paced,paths)
    with pytest.raises(ValueError,match='source/runtime'):
        admission.validate(admission.seal(paced,refs),nominal)


def test_formal_admission_rejects_mixing_pose_profiles_even_with_same_pacing(monkeypatch):
    nominal,refs=fixture()
    paced=dict(nominal,**{regression_scene.PACING_KEY:regression_scene.PACED_055})
    target=pose_runtime(nominal)
    sessions={f:fake_qualification(paced if f=='stop' else target,refs,f) for f in refs}
    monkeypatch.setattr(cli,'private_dir',Path)
    monkeypatch.setattr(cli,'qualification_session',lambda f,p:sessions[f])
    monkeypatch.setattr(cli.normal.base,'qualification_reference',lambda *_args,**_kw:pytest.fail('replayed mixed pose cadence'))
    with pytest.raises(ValueError,match='qualification required: stop'):
        cli.verify_qualification_set(target,{f:r['directory'] for f,r in refs.items()})
    with pytest.raises(ValueError,match='source/runtime'):
        admission.validate(admission.seal(target,refs),paced)
    bad=dict(nominal,**{regression_scene.TARGET_POSE_PROFILE_KEY:regression_scene.TARGET_POSE_100_HZ})
    with pytest.raises(ValueError,match='paced runtime'):
        admission.seal(bad,refs)


def test_reopening_rejects_original_plan_replacing_the_bound_pose_envelope(tmp_path):
    base,_=fixture()
    runtime=pose_runtime(base)
    plan=cli.normal.plan(runtime['source_commit'],'obstacle','qualification','1'*32,runtime)
    store=cli.normal.Session.create(tmp_path/'qualified',plan)
    wrapper=cli.flow.read(store.root/'acquisition_plan.json')
    assert cli.normal.Session(store.root).plan==store.plan
    with pytest.raises(ValueError,match='scene is not in the original plan'):
        regression_scene.resolve_target_pose_acquisition(wrapper,'fixed.nominal.01',
            **regression_scene.world_options(runtime))
    cli.flow.atomic(store.root/'acquisition_plan.json',store.base,replace=True)
    with pytest.raises(ValueError,match='acquisition template changed'):
        cli.normal.Session(store.root)


@pytest.mark.parametrize('family',['obstacle','stop'])
@pytest.mark.parametrize('mismatch',[False,True])
def test_pose_corpus_preserves_qualified_source_and_rejects_cross_profile_input(tmp_path,family,mismatch):
    from panda_manipulation import prospective_scene_regression as prospective
    from test_regression_scene import BASE

    template,_=fixture()
    runtime=pose_runtime(template)
    commit=runtime['source_commit']
    if family=='stop':
        session=cli.stop.PadStopSession
        plan=cli.stop.plan(commit,'qualification','1'*32,runtime,
                           acquisition_protocol=session.cohort_protocol,session_policy=session.policy)
    else:
        session=cli.normal.Session
        plan=cli.normal.plan(commit,family,'qualification','1'*32,runtime)
    store=session.create(tmp_path/'session',plan)
    store.begin_segment(runtime)
    for source in store.base['body']['sources']:
        scene_id=source['scene_id']
        store.begin('sources',scene_id)
        _,record=regression_scene.prepare_world(BASE,scene_id,pacing=regression_scene.PACED_055,
            target_pose=None if mismatch else regression_scene.TARGET_POSE_100_HZ)
        context=prospective.envelope(dict(policy=regression_scene.CAPTURE_POLICY,scene=record,snapshot_id='d'*64,
            derived_world_sha256='e'*64,sensor_runtime=runtime['selected_sensor_runtime'],source_capture_commit=commit,
            scope='single development capture; unchanged limits, no random/obstacle gate awarded'),'context_id')
        binding=dict(scene_id=scene_id,snapshot_id='d'*64,world_sha256='e'*64,context=context,
            files_sha256={k:'f'*64 for k in prospective.SOURCE_FILES},
            acquisition_binding=planned_source_binding(store.base,scene_id,commit))
        store.terminal('RECORDED',verdict=dict(passed=True,integrity_verified=True,errors=[],input_binding=binding),
                       return_code=0)
    protocol=store.cohort_protocol
    if mismatch:
        with pytest.raises(ValueError,match='source pose acquisition profile differs'):
            protocol.make_corpus(store.base,store.project(),runtime)
    else:
        corpus=protocol.make_corpus(store.base,store.project(),runtime)
        assert all(regression_scene.bound_target_pose_profile(b['context']['body']['scene'])
                   ==regression_scene.TARGET_POSE_100_HZ for b in corpus['body']['inputs'])
        cli.flow.atomic(store.root/'corpus.json',corpus)
        store.append('CORPUS',corpus)
        assert session(store.root).corpus==corpus


@pytest.mark.parametrize('option',[
    ['--simulation-pacing-profile',regression_scene.PACED_055],
    [POSE_OPTION,regression_scene.TARGET_POSE_100_HZ],
    [EXIT_OPTION,ORDERED_EXIT],
    [success_path.OPTION,success_path.POLICY],
])
def test_sealed_controls_disallow_replacing_frozen_runtime_settings(tmp_path,monkeypatch,option):
    args=['--output-dir',str(tmp_path/'sealed'),'--resume','--execute',
          *option]
    with pytest.raises(SystemExit):
        cli.normal.main(args)
    monkeypatch.setattr(cli,'private_dir',Path)
    with pytest.raises(SystemExit):
        cli.main(['--family','stop',*args])
    monkeypatch.setattr(cli.stop,'ROOT',tmp_path)
    out=tmp_path/'artifacts/runs/stop'
    monkeypatch.setattr('sys.argv',['run_pad_stop_qualification','--output-dir',str(out),*args[2:]])
    with pytest.raises(ValueError,match='cannot replace frozen plan'):
        cli.stop.main(session_type=cli.stop.PadStopSession)


@pytest.mark.parametrize('ordered',ORDERED_SPLIT_EXIT_POLICIES)
def test_formal_admission_binds_new_policy_without_changing_denominators(ordered):
    runtime,refs=fixture()
    runtime[regression_scene.PACING_KEY]=regression_scene.PACED_055
    runtime[EXIT_RUNTIME_KEY]=dict(policy=ordered,bridge_sha256='a'*64)
    if ordered in ORDERED_TYPED_RGBD_EXIT_POLICIES:
        runtime[EXIT_RUNTIME_KEY][CLIENT_SHA_KEY]='b'*64
    if ordered==ORDERED_RECOVERY_RGBD_EXIT:
        runtime[EXIT_RUNTIME_KEY][SUPERVISOR_SHA_KEY]='c'*64
    qualified=success_path.bind_runtime(runtime,success_path.POLICY)
    cert=admission.seal(qualified,refs)
    assert cert['body']['formal_slots']==admission.FORMAL_COUNTS
    with pytest.raises(ValueError,match='source/runtime'):
        admission.validate(cert,runtime)
    p=cli.formal_plan(qualified,'random','3'*32,cert)
    assert p['body']['runtime'][success_path.FIELD]==success_path.contract()
    assert len(p['body']['acquisition_plan']['body']['tasks'])==60


def test_resume_rejects_replaced_qualification_head(tmp_path,monkeypatch):
    runtime,refs=fixture();cert=admission.seal(runtime,refs)
    store=cli.NormalSession.create(tmp_path/'formal',cli.formal_plan(runtime,'fixed','2'*32,cert))
    driver=cli.NormalAdapter(store)
    changed=deepcopy(refs);changed['stop']['head_event_id']='c'*64
    monkeypatch.setattr(cli,'verify_qualification_set',lambda *_:admission.seal(runtime,changed))
    with pytest.raises(ValueError,match='receipts changed'):
        driver.qualification_reference(refs['fixed']['directory'],runtime['source_commit'],runtime,cli.profiles.FULL_RESET)
    assert store.state=='READY' and not store.events


def test_missing_qualification_stops_before_plan_or_motion(tmp_path,monkeypatch):
    monkeypatch.setattr(cli,'private_dir',Path)
    monkeypatch.setattr(cli.normal,'runtime_identity',lambda *_:pytest.fail('read runtime without all qualifications'))
    out=tmp_path/'without-prereqs'
    with pytest.raises(SystemExit):
        cli.main(['--family','fixed','--controller-clock-profile','clock.json','--output-dir',str(out),'--execute'])
    assert not out.exists()


def test_matrix_audit_requires_all_families_to_pass_not_just_the_denominator(tmp_path,monkeypatch):
    runtime,refs=fixture();cert=admission.seal(runtime,refs)
    stores={f:SimpleNamespace(plan={'body':{'runtime':runtime,'formal_admission':cert}},summary=
        lambda f=f,n=n:dict(family=f,state='COMPLETED',planned_tasks=n,recorded_tasks=n))
        for f,n in admission.FORMAL_COUNTS.items()}
    monkeypatch.setattr(cli,'private_dir',Path)
    monkeypatch.setattr(cli,'NormalSession',lambda path:stores[path.name])
    monkeypatch.setattr(cli,'StopSession',lambda path:stores[path.name])
    monkeypatch.setattr(cli,'NormalAdapter',lambda store:None)
    monkeypatch.setattr(cli,'StopAdapter',lambda store:None)
    replayed=[]
    monkeypatch.setattr(cli,'reverify',lambda *_:replayed.append('qualifications'))
    def replay(store,_):
        family=store.summary()['family'];replayed.append(family)
        return {'release_family_passed':family!='random'}
    monkeypatch.setattr(cli,'replay_formal',replay)
    result=cli.audit_matrix(tmp_path)
    assert result['formal_slots']==160 and not result['physical_stop_matrix_passed'] and not result['stable_acceptance_completed']
    assert replayed==['qualifications',*admission.FORMAL_COUNTS]
    replayed.clear();stores['stop'].plan['body']['formal_admission']={}
    with pytest.raises(ValueError,match='160 same-admission completed slots: stop'):
        cli.audit_matrix(tmp_path)
    assert not replayed
