from copy import deepcopy
from pathlib import Path
import sys
import pytest

ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'scripts/diagnostics')]
from panda_manipulation import moving_stop_regression as stop, prospective_scene_regression as normal
from capture_controlled_rgbd_snapshot import planned_source_binding
import run_moving_stop_regression as cli

COMMIT='1'*40
RUN='2'*32
RUNTIME=dict(source_commit=COMMIT,dirty='')
Q=dict(directory='/qual/stop',plan_id='3'*64,head_event_id='4'*64)
O=dict(directory='/qual/obstacle',plan_id='5'*64,head_event_id='6'*64)


@pytest.mark.parametrize('mode,sources,tasks',[('qualification',1,2),('cohort',10,20)])
def test_dedicated_acquisition_and_denominators(mode,sources,tasks,tmp_path):
    refs=dict(obstacle_ref=O,qualification=Q) if mode=='cohort' else {}
    p=cli.plan(COMMIT,mode,RUN,RUNTIME,**refs)
    s=cli.Session.create(tmp_path/'stop',p);report=s.summary()
    assert report['formal_stop_gate_passed'] is False
    assert (report['planned_sources'],report['planned_tasks'])==(sources,tasks)
    assert report['task_unrun']==tasks
    base=s.base
    for row in base['body']['sources']:
        sid=row['scene_id']
        b=stop.source_capture_binding(base,sid)
        assert b==planned_source_binding(base,sid,COMMIT)
        assert b!=normal.source_capture_binding(base['body']['parent_plan'],sid)
    assert all(row['case_id'].startswith('stop.nominal.') and row['scene_id'].startswith('fixed.nominal.')
               for row in base['body']['tasks'])


def test_formal_dispatch_requires_two_prior_references():
    for kw in ({},{'qualification':Q},{'obstacle_ref':O},{'qualification':Q,'obstacle_ref':Q}):
        with pytest.raises(ValueError):cli.plan(COMMIT,'cohort',RUN,RUNTIME,**kw)
    with pytest.raises(ValueError):cli.plan(COMMIT,'qualification',RUN,RUNTIME,obstacle_ref=O)


def test_ten_of_ten_and_no_promotion_of_canceled_task():
    p=stop.plan(COMMIT,'cohort',RUN)
    j=stop.initial_journal(p)
    j['corpus_id']='0'*64
    for s in j['sources']:s.update(status='RECORDED',verdict=dict(passed=True,integrity_verified=True))
    for t in j['tasks']:t.update(status='RECORDED',verdict=dict(passed=True,integrity_verified=True,
        controller_failure=False,task_state='FAILED',physics_state='FAILED',stop_state='SUCCESS'))
    assert stop.summary(p,j)['stop_limits_met']
    first=j['tasks'][0];first['verdict']['passed']=False
    summary=stop.summary(p,j);assert not summary['stop_limits_met']
    assert summary['backends'][first['backend']]['successes']==9
    assert summary['backends'][first['backend']]['gate']=='FAIL'
    first['verdict'].update(passed=True,task_state='SUCCESS')
    with pytest.raises(ValueError,match='retain task and physics failure'):stop.summary(p,j)
    malformed=deepcopy(p);malformed['body']['probe']['minimum_motion_rad']=0.
    with pytest.raises(ValueError):stop.initial_journal(malformed)


def test_recorded_command_binds_newest_declared_scene_without_home(tmp_path):
    s=cli.Session.create(tmp_path/'stop',cli.plan(COMMIT,'cohort',RUN,RUNTIME,qualification=Q,obstacle_ref=O))
    for t in s.rows['tasks'][-2:]:
        argv=cli.task_command(t['backend'],tmp_path/'out',tmp_path/'snap',t['scene_id'])
        assert argv[argv.index('--regression-scene')+1]=='fixed.nominal.10'
        assert '--observe-home-feedback' not in argv and '--owned-execute-trajectory' in argv
    row=deepcopy(s.rows['sources'][0]);row['attempts']=[dict(attempt=1)]
    ad=cli.Adapter(s);out=s.root/'future'
    argv=ad.command(s,'sources',row,out)
    assert cli.flow.read(ad.receipt(s,'sources',row))['argv']==argv
    assert not ad.grade(s,'sources',row,out,0)['passed']  # Command alone is never a successful capture.
    with pytest.raises(FileExistsError):ad.command(s,'sources',row,out)


def test_eight_worker_stop_has_a_new_campaign_and_preserves_all_twenty_slots(tmp_path):
    from test_bounded_hand_obstacle import runtime
    enrolled=dict(runtime(),source_commit=COMMIT)
    profile=cli.EightWorkerStopSession
    frozen=cli.plan(COMMIT,'cohort',RUN,enrolled,obstacle_ref=O,qualification=Q,
                    acquisition_protocol=profile.cohort_protocol,session_policy=profile.policy)
    store=profile.create(tmp_path/'eight',frozen)
    assert store.summary()['task_unrun']==20 and not store.summary()['formal_stop_gate_passed']
    first=store.rows['sources'][0]['scene_id']
    assert stop.eight.source_capture_binding(store.base,first)==planned_source_binding(store.base,first,COMMIT)
    with pytest.raises(ValueError):stop.initial_journal(store.base)
    with pytest.raises(ValueError):cli.Session(store.root)


def test_pad_stop_freezes_new_input_and_both_installed_models(tmp_path):
    from test_bounded_hand_obstacle import runtime
    from panda_manipulation import bounded_obstacle_qualification as bounded
    from panda_manipulation.finger_contact_geometry import require_pad_stop

    enrolled=dict(runtime(),source_commit=COMMIT)
    profile=cli.PadStopSession
    kw=dict(acquisition_protocol=profile.cohort_protocol,session_policy=profile.policy)
    with pytest.raises(ValueError,match='both frozen'):cli.plan(COMMIT,'qualification',RUN,enrolled,**kw)
    enrolled.update({bounded.PAD_MODEL_KEY:'a'*64,bounded.PAD_SPAWN_KEY:'b'*64})
    frozen=cli.plan(COMMIT,'qualification',RUN,enrolled,**kw)
    store=profile.create(tmp_path/'pad-stop',frozen)
    assert store.summary()['task_unrun']==2 and not store.summary()['pad_stop_qualification_passed']
    assert store.summary()['formal_slots']==0
    with pytest.raises(ValueError):stop.eight.initial_journal(store.base)
    with pytest.raises(ValueError):cli.plan(COMMIT,'cohort',RUN,enrolled,obstacle_ref=O,qualification=Q,**kw)
    sid=store.rows['sources'][0]['scene_id']
    binding=planned_source_binding(store.base,sid,COMMIT)
    snapshot={'body':{'source_commit':COMMIT,'acquisition_binding':binding}}
    require_pad_stop(snapshot,'a'*64,guarded=True,scene=sid)
    with pytest.raises(ValueError,match='dedicated sealed'):
        require_pad_stop(snapshot,'a'*64,guarded=False,scene=sid)
    with pytest.raises(ValueError,match='dedicated sealed'):
        require_pad_stop({'body':{'source_commit':COMMIT,'acquisition_binding':dict(binding,policy=stop.EIGHT_POLICY)}},'a'*64,guarded=True)
    store.rows['sources'][0].update(status='RECORDED',verdict={'passed':True},attempts=[{'directory':'source'}])
    for row in store.rows['tasks']:
        cmd=cli.Adapter.collector_argv(store,'tasks',row,store.root/'out')
        option='--peer-flat-pad-urdf-sha256' if row['backend']=='native' else '--stop-pad-urdf-sha256'
        assert cmd[cmd.index(option)+1]=='a'*64
        assert '--observe-home-feedback' not in cmd
