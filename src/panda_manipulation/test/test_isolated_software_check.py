"""Command/identity fixtures only, not clean-environment or physical proof."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import pytest
from panda_manipulation import isolated_software_check as check,resumable_experiment as flow
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[3];sys.path.insert(0,str(ROOT/'scripts'))
import run_isolated_software_check as cli
COMMIT='a'*40


def frozen(tmp_path):
    root=tmp_path/'repo';root.mkdir();out=root/'artifacts/runs/new'
    return check.plan(root,out,COMMIT)


def test_plan_commands_use_only_fresh_outputs_and_all_three_packages(tmp_path):
    value=frozen(tmp_path);body=value['body'];out=Path(body['output_dir']);checkout=Path(body['source_root']);commands=check.commands(value)
    check.validate_plan(value)
    assert body['clean_os_verified'] is body['container_run'] is body['physical_execution_verified'] is False
    for name in ('build','test'):
        command=commands[name];start=command.index('--packages-select')+1
        assert command[start:start+3]==list(check.PACKAGES)
        assert command[command.index('--build-base')+1]==str(checkout/'build')
        assert command[command.index('--install-base')+1]==str(checkout/'install')
        assert command[command.index('--base-paths')+1]==str(checkout/'src')
    assert '--return-code-on-test-failure' in commands['test']
    assert '-DCMAKE_BUILD_TYPE=Release' in commands['build']
    assert commands['test_result'][commands['test_result'].index('--test-result-base')+1]==str(checkout/'build')
    assert checkout==out/'checkout' and body['independent_source_checkout'] and body['shared_git_objects_read_only']
    assert str(out/'graph') in commands['graph']


@pytest.mark.parametrize('jobs',(0,-1,9,True,1.5))
def test_invalid_worker_counts_are_refused(tmp_path,jobs):
    root=tmp_path/'repo'
    with pytest.raises(ValueError):check.plan(root,root/'artifacts/runs/new',COMMIT,jobs)


def test_outside_existing_workspace_paths_and_changed_plan_are_refused(tmp_path):
    root=tmp_path/'repo'
    for out in (root,root/'build',root/'install',tmp_path/'elsewhere',root/'artifacts/runs'):
        with pytest.raises(ValueError):check.plan(root,out,COMMIT)
    value=frozen(tmp_path);value['body']['packages'].pop()
    with pytest.raises(ValueError):check.validate_plan(value)


def test_environment_is_not_inherited_and_overlays_are_rejected(tmp_path,monkeypatch):
    value=frozen(tmp_path);out=Path(value['body']['output_dir'])
    monkeypatch.setenv('PYTHONPATH','/old/install/python');monkeypatch.setenv('LD_LIBRARY_PATH','/old/lib')
    env=check.clean_environment(value)
    assert 'PYTHONPATH' not in env and 'LD_LIBRARY_PATH' not in env
    assert env['HOME']==str(out/'home') and env['CCACHE_DISABLE']=='1'
    assert env['TMPDIR'].startswith('/tmp/panda-isolated-') and env['TMPDIR']!=str(out/'tmp')
    assert env['CMAKE_BUILD_PARALLEL_LEVEL']=='2' and env['MAKEFLAGS']=='-j2'
    env.update(AMENT_PREFIX_PATH='/opt/ros/jazzy',PYTHONPATH='/opt/ros/jazzy/lib/python3.12/site-packages')
    check.validate_environment(env,value)
    env['AMENT_PREFIX_PATH']=str(out/'checkout/install/panda_manipulation')+':/opt/ros/jazzy'
    with pytest.raises(ValueError):check.validate_environment(env,value)
    check.validate_environment(env,value,installed=True)
    for variable in (*check.PREFIX_VARIABLES,'PYTHONPATH','LD_LIBRARY_PATH','PKG_CONFIG_PATH'):
        bad=deepcopy(env);bad[variable]='/old/workspace/install'
        with pytest.raises(ValueError):check.validate_environment(bad,value,installed=True)


def test_installed_prefixes_and_python_are_bound_to_new_install(tmp_path):
    value=frozen(tmp_path);install=Path(value['body']['source_root'])/'install'
    report=dict(prefixes={name:str(install/name) for name in check.PACKAGES},
        python_module=str(install/'panda_manipulation/lib/python3.12/site-packages/panda_manipulation/__init__.py'),
        sensor_library=str(install/'panda_gazebo_sensors/lib/panda_gazebo_sensors/libgz-sim-sensors-system.so'),sensor_sha256='b'*64)
    assert check.validate_prefixes(report,value)
    for field in ('python_module','sensor_library'):
        bad=deepcopy(report);bad[field]='/old/install/file'
        with pytest.raises(ValueError):check.validate_prefixes(bad,value)
    bad=deepcopy(report);bad['prefixes']['panda_manipulation_cpp']='/opt/ros/jazzy'
    with pytest.raises(ValueError):check.validate_prefixes(bad,value)
    bad=deepcopy(report);bad['sensor_sha256']='z'*64
    with pytest.raises(ValueError):check.validate_prefixes(bad,value)


def test_cli_plan_only_never_launches_and_refuses_reuse(tmp_path,monkeypatch):
    root=tmp_path/'repo';root.mkdir();out=root/'artifacts/runs/check'
    monkeypatch.setattr(cli,'ROOT',root);monkeypatch.setattr(cli,'git',lambda *args:COMMIT if args[0]=='rev-parse' else '')
    monkeypatch.setattr(cli,'launch',lambda *args:pytest.fail('unexpected build'))
    assert cli.main(['--output-dir',str(out)])==0
    assert flow.read(out/'plan.json')['body']['physical_execution_verified'] is False
    assert not (out/'build').exists() and not (out/'install').exists()
    with pytest.raises(SystemExit):cli.main(['--output-dir',str(out)])


def test_worker_requires_launcher_and_fresh_build_tree(tmp_path,monkeypatch):
    value=frozen(tmp_path);out=Path(value['body']['output_dir']);out.mkdir(parents=True);flow.atomic(out/'plan.json',value)
    monkeypatch.setattr(cli,'ROOT',Path(value['body']['source_root']))
    monkeypatch.delenv('PANDA_ISOLATED_CHECK_ID',raising=False)
    with pytest.raises(ValueError,match='launcher'):cli.worker(out)
    env=check.clean_environment(value);monkeypatch.setattr(cli.os,'environ',env)
    (Path(value['body']['source_root'])/'build').mkdir(parents=True)
    with pytest.raises(ValueError,match='not fresh'):cli.worker(out)


@pytest.mark.parametrize('damage',('exit','cancel','forced','remaining'))
def test_software_stage_failures_are_retained_and_environment_restored(tmp_path,monkeypatch,damage):
    value=frozen(tmp_path);out=Path(value['body']['output_dir']);out.mkdir(parents=True)
    result=dict(return_code=0,cancelled=False,cleanup=dict(forced=False,remaining=[],visibility_error=None))
    if damage=='exit':result['return_code']=1
    elif damage=='cancel':result['cancelled']=True
    elif damage=='forced':result['cleanup']['forced']=True
    else:result['cleanup']['remaining']=[dict(pid=123)]
    monkeypatch.setattr(cli,'run_collector',lambda *args,**kwargs:deepcopy(result))
    old=dict(cli.os.environ)
    with pytest.raises(ValueError):cli.step('build',['unit'],{'PATH':'/unit'},value,SimpleNamespace(mode=None))
    assert dict(cli.os.environ)==old
    assert flow.read(out/'build_supervision.json')['stage']=='build'


@pytest.mark.parametrize('damage',(None,'worker_failed','missing_stage','cancelled','forced','leftover'))
def test_launcher_does_not_promote_worker_or_cleanup_failure(tmp_path,monkeypatch,damage):
    value=frozen(tmp_path);out=Path(value['body']['output_dir']);out.mkdir(parents=True)
    good=dict(return_code=0,cancelled=False,cleanup=dict(forced=False,remaining=[],visibility_error=None),producer_result_present=False)
    reports=[dict(deepcopy(good),stage=name) for name in ('build','prefixes','test','test_result','graph')]
    worker=dict(final_state='SUCCESS',failed_stage=None,source_commit=COMMIT,reports=reports,same_host_fresh_workspace_verified=True)
    supervision=deepcopy(good);cleanup=dict(actions=[],remaining=[],forced=False,visibility_error=None)
    if damage=='worker_failed':worker['final_state']='FAILED'
    elif damage=='missing_stage':worker['reports'].pop()
    elif damage=='cancelled':supervision['cancelled']=True
    elif damage=='forced':supervision['cleanup']['forced']=True
    elif damage=='leftover':cleanup['forced']=True
    flow.atomic(out/'worker_result.json',worker)
    monkeypatch.setattr(cli,'visibility_proof',lambda:dict(boot_id='unit',preexisting_opaque=[]))
    monkeypatch.setattr(cli,'run_collector',lambda *args,**kwargs:supervision)
    monkeypatch.setattr(cli,'cleanup_owned',lambda tag:cleanup)
    result=cli.launch(value,['unit'])
    saved=flow.read(out/'result.json')
    assert result==(0 if damage is None else 1)
    assert saved['same_host_fresh_workspace_verified']==(damage is None)
    assert saved['clean_os_verified'] is saved['container_run'] is saved['physical_execution_verified'] is False


def test_snapshot_uses_local_read_only_objects_and_detached_exact_source(tmp_path,monkeypatch):
    value=frozen(tmp_path);out=Path(value['body']['output_dir']);out.mkdir(parents=True);calls=[]
    monkeypatch.setattr(cli,'visibility_proof',lambda:dict(boot_id='unit',preexisting_opaque=[]))
    def invoke(command,cwd,output,log,tag,pause,**kwargs):
        calls.append((command,cwd,dict(cli.os.environ)))
        return dict(return_code=0,cancelled=False,cleanup=dict(forced=False,remaining=[],visibility_error=None))
    monkeypatch.setattr(cli,'run_collector',invoke);cli.snapshot_source(value)
    assert len(calls)==2
    assert '--shared' in calls[0][0] and '--no-checkout' in calls[0][0]
    assert calls[0][0][-2:]==[value['body']['source_repository'],value['body']['source_root']]
    assert calls[1][0][-3:]==['checkout','--detach',COMMIT]
    assert all(env['HOME']==str(out/'home') for _,_,env in calls)
    assert all('AMENT_PREFIX_PATH' not in env for _,_,env in calls)


def test_snapshot_failure_stops_before_checkout_and_keeps_report(tmp_path,monkeypatch):
    value=frozen(tmp_path);out=Path(value['body']['output_dir']);out.mkdir(parents=True);calls=[]
    monkeypatch.setattr(cli,'visibility_proof',lambda:dict(boot_id='unit',preexisting_opaque=[]))
    def invoke(*args,**kwargs):
        calls.append(args);return dict(return_code=1,cancelled=False,cleanup=dict(forced=False,remaining=[],visibility_error=None))
    monkeypatch.setattr(cli,'run_collector',invoke)
    with pytest.raises(ValueError):cli.snapshot_source(value)
    assert len(calls)==1 and flow.read(out/'snapshot_1_supervision.json')['return_code']==1


def test_native_temporary_descriptor_probe_exercises_read_and_truncate(tmp_path):
    result=check.temporary_storage_probe(tmp_path)
    assert result['passed'] is True
    assert result['policy']=='deleted_temporary_descriptor_truncation_v1'


def test_failed_temporary_descriptor_probe_is_not_promoted(tmp_path,monkeypatch):
    class Descriptor:
        def __enter__(self):raise FileNotFoundError(2,'unit deleted-descriptor failure')
        def __exit__(self,*args):pass
    monkeypatch.setattr(check.tempfile,'TemporaryFile',lambda *args,**kwargs:Descriptor())
    result=check.temporary_storage_probe(tmp_path)
    assert result['passed'] is False and result['errno']==2
