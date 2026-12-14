"""Profile binding and offline archive replay, never new physical observations."""
from copy import deepcopy
from pathlib import Path
import json
import sys
import tarfile
import pytest
from archived_inputs import original as private_fixture

from panda_manipulation import execution_profiles as profiles,random_regression as random,regression_scene as scene
from test_random_regression import COMMIT,SENSOR,binding,drive

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))


def test_pose_manifest_preserves_original_protocol_bytes_and_all_denominators():
    old=random.protocol_manifest();new=random.protocol_manifest(profiles.FULL_POSE)
    assert old==json.loads((ROOT/'docs/random_regression_v1.json').read_text())
    assert new==json.loads((ROOT/'docs/random_regression_pose_v2.json').read_text())
    extra=deepcopy(new['body']);profile=extra.pop('execution_profile')
    assert extra==old['body'] and profile==profiles.manifest(profiles.FULL_POSE)
    assert new['manifest_id']!=old['manifest_id']


def test_settling_manifest_is_a_new_identity_without_rebinding_old_pose_protocol():
    old=random.protocol_manifest(profiles.FULL_POSE);new=random.protocol_manifest(profiles.FULL_SETTLED)
    assert new==json.loads((ROOT/'docs'/profiles.machine_filename(profiles.FULL_SETTLED)).read_text())
    assert new['body']['spec']==old['body']['spec'] and new['body']['task_order']==old['body']['task_order']
    assert new['manifest_id']!=old['manifest_id']
    assert old==json.loads((ROOT/'docs/random_regression_pose_v2.json').read_text())
    for backend in ('native','python'):
        command=profiles.command(scene.command(backend,'random.positive_y.01','/out','/input','/python'),backend,profiles.FULL_SETTLED)
        assert command[command.index('--payload-settling-policy')+1]=='shared_payload_settling_v1'
        assert profiles.readback_errors({'payload_settling_policy':'shared_payload_settling_v1'},
            {'payload_settling_policy':'shared_payload_settling_v1'},backend,profiles.FULL_POSE)


def test_reset_v4_changes_profile_identity_not_scene_counts_or_physical_gates():
    from panda_manipulation.payload_settling_reset import CONTRACT
    old=random.protocol_manifest(profiles.FULL_SETTLED);new=random.protocol_manifest(profiles.FULL_RESET)
    assert new==json.loads((ROOT/'docs'/profiles.machine_filename(profiles.FULL_RESET)).read_text())
    assert old==json.loads((ROOT/'docs'/profiles.machine_filename(profiles.FULL_SETTLED)).read_text())
    a,b=deepcopy(old['body']),deepcopy(new['body']);a.pop('execution_profile');b.pop('execution_profile')
    assert a==b and old['manifest_id']!=new['manifest_id']
    assert profiles.manifest(profiles.FULL_RESET)['payload_settling']==CONTRACT
    for backend in ('native','python'):
        base=scene.command(backend,'random.center_y.01','/out','/input','/python')
        v3=profiles.command(base,backend,profiles.FULL_SETTLED)
        v4=profiles.command(base,backend,profiles.FULL_RESET)
        assert v4[v4.index('--payload-settling-policy')+1]=='shared_payload_settling_reset_v2'
        restored=list(v4);restored[restored.index('--payload-settling-policy')+1]='shared_payload_settling_v1'
        assert restored==v3 and profiles.command(base,backend)==base
        assert '--settling-disturbance-profile' not in v4


@pytest.mark.parametrize('backend',['native','python'])
def test_profile_changes_only_explicit_calibration_request_and_not_factory_defaults(backend):
    old=scene.command(backend,'random.negative_y.01','/out','/input','/python')
    original=deepcopy(old);new=profiles.command(old,backend,profiles.FULL_POSE)
    assert old==original and profiles.command(old,backend)==old
    key='--native-payload-calibration-policy' if backend=='native' else '--owned-attachment-calibration-policy'
    assert new.count(key)==1
    value=new[new.index(key)+1]
    assert value==(profiles.NATIVE_POSE if backend=='native' else profiles.PYTHON_POSE)
    if backend=='native':new[new.index(key)+1]='native_measured_attachment_suffix_v1'
    else:new=new[:-2]
    assert new==old


@pytest.mark.parametrize('backend',['native','python'])
def test_legacy_reader_cannot_adopt_an_explicit_full_pose_capture(backend):
    config=profiles.expected_config(backend,profiles.FULL_POSE)
    assert profiles.readback_errors(config,dict(config),backend,profiles.LEGACY)


@pytest.mark.parametrize('profile',[None,True,'unknown'])
def test_unknown_profile_has_no_implicit_fallback(profile):
    with pytest.raises(ValueError):random.plan(COMMIT,execution_profile=profile)


@pytest.mark.parametrize('fault',['name','drop','protocol','limit','mode'])
@pytest.mark.parametrize('profile',[profiles.FULL_POSE,profiles.FULL_RESET])
def test_pose_plan_cannot_be_relabelled_as_legacy_or_have_limits_relaxed(fault,profile):
    frozen=random.plan(COMMIT,execution_profile=profile)
    if fault=='name':frozen['body']['execution_profile']=profiles.LEGACY
    elif fault=='drop':frozen['body'].pop('execution_profile')
    elif fault=='protocol':frozen['body']['protocol']=random.protocol_manifest()
    elif fault=='limit':frozen['body']['protocol']['body']['spec']['random_required']=1
    else:frozen['body']['mode']='qualification'
    with pytest.raises(ValueError):random.initial_journal(frozen)


def test_pose_corpus_and_summary_bind_the_nonlegacy_profile_and_cannot_reuse_legacy_inputs():
    frozen,journal,report,_,_=drive('qualification',profiles.FULL_POSE)
    corpus=random.make_corpus(frozen,journal,dict(selected_sensor_runtime=SENSOR))
    assert corpus['body']['protocol_id']==random.protocol_manifest(profiles.FULL_POSE)['manifest_id']
    assert report['execution_profile']==profiles.FULL_POSE and report['formal_random_gate_passed'] is False
    assert profiles.FULL_POSE in random.reports(frozen,journal)[1]
    old=random.plan(COMMIT,'qualification')
    unit=frozen['body']['sources'][0]
    with pytest.raises(ValueError):random.validate_binding(binding(unit,old),unit,COMMIT,SENSOR,frozen)


@pytest.mark.parametrize('requested,recorded',[(profiles.LEGACY,profiles.FULL_POSE),(profiles.FULL_POSE,profiles.LEGACY),
    (profiles.FULL_RESET,profiles.FULL_SETTLED),(profiles.FULL_SETTLED,profiles.FULL_RESET)])
def test_qualification_profile_mismatch_rejects_before_any_replay(tmp_path,monkeypatch,requested,recorded):
    import run_random_regression as runner
    frozen=random.plan(COMMIT,'qualification',execution_profile=recorded)
    for name,value in (('plan.json',frozen),('journal.json',random.initial_journal(frozen))):
        (tmp_path/name).write_text(json.dumps(value))
    monkeypatch.setattr(runner,'verify_inputs',lambda *args:pytest.fail('mismatched readiness reached inputs'))
    result=runner.grade_qualification(tmp_path,COMMIT,{},execution_profile=requested)
    assert result['passed'] is False and 'source/protocol/mode' in result['errors'][0]


@pytest.mark.parametrize('profile',[profiles.FULL_POSE,profiles.FULL_SETTLED,profiles.FULL_RESET])
def test_cli_binds_pose_profile_to_actual_task_dispatch_and_capture_reader(tmp_path,monkeypatch,profile):
    import run_random_regression as runner
    root=tmp_path/'repo';(root/'docs').mkdir(parents=True)
    (root/'docs'/profiles.machine_filename(profile)).write_text(json.dumps(random.protocol_manifest(profile)))
    out=root/'artifacts/runs/unit_qualification';runtime=dict(selected_sensor_runtime=SENSOR,source_commit=COMMIT,dirty='')
    monkeypatch.setattr(runner,'ROOT',root)
    monkeypatch.setattr(runner.reader,'git',lambda *args:COMMIT if args[0]=='rev-parse' else '')
    monkeypatch.setattr(runner,'runtime_identity',lambda:runtime)
    dispatched=[];graded=[]
    monkeypatch.setattr(runner.subprocess,'run',lambda command,**kwargs:dispatched.append(command) or type('Exit',(),{'returncode':0})())
    monkeypatch.setattr(runner,'load_snapshot',lambda *args:{'unit_fixture_only':True})
    def grade(*args,**kwargs):graded.append(kwargs);return dict(passed=True)
    monkeypatch.setattr(runner.reader,'grade_capture',grade)
    def execute(frozen,journal,**options):
        rows=[next(row for row in journal['tasks'] if row['backend']==backend) for backend in ('native','python')]
        corpus=dict(body=dict(inputs=[dict(scene_id=rows[0]['scene_id'],context={'unit_fixture_only':True})]))
        runner.reader.write(out/'corpus.json',corpus)
        for row in rows:
            assert options['invoke_task'](row)==0
            assert options['grade_task'](row,0)==dict(passed=True)
        return dict(halt_reason=None,backends={name:dict(gate='DEVELOPMENT_PASS') for name in ('native','python')})
    monkeypatch.setattr(runner.protocol,'execute',execute)
    assert runner.main(['--output-dir',str(out),'--mode','qualification','--execute',
                        '--execution-profile',profile])==0
    assert len(dispatched)==len(graded)==2
    assert dispatched[0][dispatched[0].index('--native-payload-calibration-policy')+1]==profiles.NATIVE_POSE
    assert dispatched[1][dispatched[1].index('--owned-attachment-calibration-policy')+1]==profiles.PYTHON_POSE
    assert all(value['execution_profile']==profile for value in graded)
    if profile in (profiles.FULL_SETTLED,profiles.FULL_RESET):
        assert all(command[command.index('--payload-settling-policy')+1]==profiles.settling_policy(profile) for command in dispatched)


def archived_native(tmp_path):
    from hashlib import sha256
    from test_regression_scene import declared_capture_fixture
    import run_mtc_plan_smoke as planning
    bundle=private_fixture('native_pose_calibration_20261024/evidence.tar.gz')
    with tarfile.open(bundle,'r:gz') as archive:
        for member in archive.getmembers():
            if not member.name.startswith('pilot/native/'):continue
            name=Path(member.name).name;assert name==member.name.removeprefix('pilot/native/')
            text=archive.extractfile(member).read().decode().replace('<REPO>',ROOT.as_posix()).replace('<HOME>',str(Path.home()))
            (tmp_path/name).write_text(text)
    config=json.loads((tmp_path/'experiment_config.json').read_text())
    # Rebind only offline setup/path metadata, exactly as existing scene fixtures do.
    _,_,commit,snapshot,runtime,context=declared_capture_fixture((tmp_path,'native',config['source_commit']))
    result=json.loads((tmp_path/'result.json').read_text())
    raw=(tmp_path/'launch_raw.log').read_bytes();normalized=planning.sanitize_output(raw.decode())
    (tmp_path/'launch.log').write_text(normalized)
    digest=sha256(raw).hexdigest()
    result['capture_log'].update(bytes=len(raw),hot_log_sha256=digest,archive_sha256=digest)
    result['native_log_normalization'].update(raw_sha256=digest,normalized_sha256=sha256(normalized.encode()).hexdigest())
    (tmp_path/'result.json').write_text(json.dumps(result))
    return snapshot,runtime,context,commit


@pytest.mark.parametrize('fault',['none','old_request','old_effective','missing_stability','missing_command','old_profile'])
def test_full_capture_reader_replays_real_native_pose_archive_with_unchanged_physical_gates(tmp_path,fault):
    import run_fixed_regression as reader
    snapshot,runtime,context,commit=archived_native(tmp_path)
    config=reader.read(tmp_path/'experiment_config.json');result=reader.read(tmp_path/'result.json')
    task=result['native_result']
    if fault=='old_request':config['native_payload_calibration_policy']='native_measured_attachment_suffix_v1'
    elif fault=='old_effective':task['native_payload_calibration_policy']='native_measured_attachment_suffix_v1'
    elif fault=='missing_stability':task['execution_events']=[e for e in task['execution_events'] if e['event']!='native_calibration_stability']
    elif fault=='missing_command':
        at=next(i for i,e in enumerate(task['execution_events']) if e['event']=='controller_command' and e['stage']=='return home')
        task['execution_events'].pop(at)
    for name,value in (('experiment_config.json',config),('result.json',result)):(tmp_path/name).write_text(json.dumps(value))
    verdict=reader.grade_capture(tmp_path,'native',commit,snapshot,source_check=lambda *args:None,
        expected_runtime=runtime,scene_context=context,execution_profile=profiles.LEGACY if fault=='old_profile' else profiles.FULL_POSE)
    assert verdict['passed'] is (fault=='none'),verdict['errors']


@pytest.mark.parametrize('fault',['none','old_request','old_effective','missing_sampling','missing_transaction'])
def test_python_profile_requires_effective_full_pose_and_actual_owned_transaction(monkeypatch,fault):
    from panda_manipulation import shared_payload_contact
    task=dict(owned_attachment_calibration_policy=profiles.PYTHON_POSE,
              calibration_sampling_policy='shared_measured_fk_sampling_v2')
    config=dict(owned_attachment_calibration_policy=profiles.PYTHON_POSE)
    calls=[]
    monkeypatch.setattr(shared_payload_contact,'python_readback_errors',lambda value:calls.append(value) or (
        ['missing transaction'] if fault=='missing_transaction' else []))
    if fault=='old_request':config['owned_attachment_calibration_policy']='auto'
    elif fault=='old_effective':task['owned_attachment_calibration_policy']='python_owned_attachment_calibration_v1'
    elif fault=='missing_sampling':task['calibration_sampling_policy']='none'
    errors=profiles.readback_errors(config,task,'python',profiles.FULL_POSE)
    assert bool(errors)==(fault!='none') and calls==[task]


def archived_normal_reset_native(tmp_path):
    """Offline real-data replay with fixture metadata only; not new qualification."""
    from hashlib import sha256
    from test_regression_scene import declared_capture_fixture
    import run_mtc_plan_smoke as planning
    import run_fixed_regression as reader
    bundle=private_fixture('settling_reset_physics_20261025/evidence.tar.gz')
    with tarfile.open(bundle,'r:gz') as archive:
        for member in archive.getmembers():
            prefix='captures/native/'
            if not member.isfile() or not member.name.startswith(prefix):continue
            relative=Path(member.name.removeprefix(prefix))
            if len(relative.parts)!=1:continue
            text=archive.extractfile(member).read().decode()
            text=text.replace('REDACTED_REPO',ROOT.as_posix()).replace('<REPO>',ROOT.as_posix())
            text=text.replace('REDACTED_HOME',str(Path.home())).replace('<HOME>',str(Path.home()))
            (tmp_path/relative.name).write_text(text)
    config=reader.read(tmp_path/'experiment_config.json')
    config['settling_disturbance_profile']='none'
    reader.write(tmp_path/'experiment_config.json',config)
    _,_,commit,snapshot,runtime,context=declared_capture_fixture((tmp_path,'native',config['source_commit']))
    result=reader.read(tmp_path/'result.json')
    raw=(tmp_path/'launch_raw.log').read_bytes();normalized=planning.sanitize_output(raw.decode())
    (tmp_path/'launch.log').write_text(normalized)
    digest=sha256(raw).hexdigest()
    result['capture_log'].update(bytes=len(raw),hot_log_sha256=digest,archive_sha256=digest)
    result['native_log_normalization'].update(raw_sha256=digest,normalized_sha256=sha256(normalized.encode()).hexdigest())
    reader.write(tmp_path/'result.json',result)
    return snapshot,runtime,context,commit


@pytest.mark.parametrize('fault',['none','old_profile','failed_capture','missing_event','pulse','missing_nofault','hidden_pulse'])
def test_v4_full_reader_replays_ordinary_v2_and_preserves_all_failure_and_no_fault_gates(tmp_path,fault):
    import run_fixed_regression as reader
    snapshot,runtime,context,commit=archived_normal_reset_native(tmp_path)
    config=reader.read(tmp_path/'experiment_config.json');result=reader.read(tmp_path/'result.json')
    if fault=='failed_capture':result['final_state']='FAILED'
    elif fault=='missing_event':result['native_result']['payload_settling_events']=[]
    elif fault=='pulse':config['settling_disturbance_profile']='settling_hand_y025n_050ms_v1'
    elif fault=='missing_nofault':config.pop('settling_disturbance_profile')
    elif fault=='hidden_pulse':
        from hashlib import sha256
        import run_mtc_plan_smoke as planning
        with tarfile.open(private_fixture('settling_hand_axis_pair_20261025/evidence.tar.gz'),'r:gz') as archive:
            lines=archive.extractfile('captures/native/launch_raw.log').read().decode().splitlines()
        line=next(line for line in lines if '[settling_disturbance_injector]' in line and 'settling_disturbance_v1' in line)
        raw=(tmp_path/'launch_raw.log').read_bytes()+('\n'+line+'\n').encode()
        normalized=planning.sanitize_output(raw.decode())
        (tmp_path/'launch_raw.log').write_bytes(raw);(tmp_path/'launch.log').write_text(normalized)
        digest=sha256(raw).hexdigest()
        result['capture_log'].update(bytes=len(raw),hot_log_sha256=digest,archive_sha256=digest)
        result['native_log_normalization'].update(raw_sha256=digest,normalized_sha256=sha256(normalized.encode()).hexdigest())
    for name,value in (('experiment_config.json',config),('result.json',result)):reader.write(tmp_path/name,value)
    verdict=reader.grade_capture(tmp_path,'native',commit,snapshot,source_check=lambda *args:None,
        expected_runtime=runtime,scene_context=context,
        execution_profile=profiles.FULL_SETTLED if fault=='old_profile' else profiles.FULL_RESET)
    assert verdict['passed'] is (fault=='none'),verdict['errors']
    if fault=='hidden_pulse':assert any('settling physical disturbance' in e for e in verdict['errors'])
