#!/usr/bin/env python3
"""Fresh build/install/home on the existing host, not a clean OS or container."""
import argparse
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation import isolated_software_check as check,resumable_experiment as flow
from panda_manipulation.experiment_process import PauseSignals,visibility_proof,ownership_scope,run_collector,owned_processes,cleanup_owned

GIT=['git','-c','safe.directory='+ROOT.as_posix(),'-c','core.autocrlf=false','-c','core.safecrlf=false']
def git(*args):return subprocess.check_output(GIT+list(args),cwd=ROOT,text=True).strip()


def capture_environment(install=None):
    if install is None:return dict(os.environ)
    raw=subprocess.check_output(['/bin/bash','--noprofile','--norc',str(ROOT/'scripts/isolated_software_env.sh'),
        '--dump-env',str(install)],env=os.environ,cwd=ROOT)
    return {key.decode():value.decode() for entry in raw.split(b'\0') if entry for key,value in [entry.split(b'=',1)]}


def step(name,command,environment,frozen,signals):
    out=Path(frozen['body']['output_dir']);deadline=time.monotonic()+frozen['body']['deadlines_s'][name]
    previous=dict(os.environ);os.environ.clear();os.environ.update(environment)
    try:
        def cancellation():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
            if time.monotonic()>=deadline:return dict(mode='cancel',reason='software stage deadline: '+name)
            return None
        print('Starting isolated stage:',name,flush=True)
        result=run_collector(command,ROOT,out/'stages'/name,out/(name+'.log'),frozen['plan_id'],cancellation)
    finally:os.environ.clear();os.environ.update(previous)
    result.update(stage=name,command=command)
    flow.atomic(out/(name+'_supervision.json'),result)
    check.require(result['return_code']==0 and not result['cancelled'] and not result['cleanup']['forced'],name+' did not finish normally')
    check.require(not result['cleanup']['remaining'] and not result['cleanup'].get('visibility_error'),'stage cleanup not verified')
    return result


PREFIX_CODE='''import hashlib,json
from pathlib import Path
import panda_manipulation
from ament_index_python.packages import get_package_prefix
names=('panda_manipulation','panda_manipulation_cpp','panda_gazebo_sensors')
p={name:get_package_prefix(name) for name in names}
lib=Path(p['panda_gazebo_sensors'])/'lib/panda_gazebo_sensors/libgz-sim-sensors-system.so'
print(json.dumps(dict(prefixes=p,python_module=panda_manipulation.__file__,sensor_library=str(lib),sensor_sha256=hashlib.sha256(lib.read_bytes()).hexdigest())))
'''


def worker(output):
    out=Path(output).resolve();frozen=flow.read(out/'plan.json');check.validate_plan(frozen)
    check.require(frozen['body']['source_root']==str(ROOT) and frozen['body']['output_dir']==str(out),'worker directory identity differs')
    check.require(os.environ.get('PANDA_ISOLATED_CHECK_ID')==frozen['plan_id'],'worker requires its isolated launcher')
    check.validate_environment(os.environ,frozen)
    check.require(not (out/'result.json').exists() and not (out/'worker_result.json').exists() and not (out/'started.json').exists(),'never resume or overwrite a software check')
    check.require(all(not (ROOT/name).exists() for name in ('build','install','log')),'build/install/log are not fresh')
    with (out/'worker.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        check.require(git('rev-parse','HEAD')==frozen['body']['source_commit'] and not git('status','--porcelain'),'source changed before isolated build')
        flow.atomic(out/'started.json',dict(plan_id=frozen['plan_id'],wall_ns=time.time_ns(),environment=dict(os.environ)))
        reports=[];current='preflight';proof=visibility_proof()
        try:
            with ownership_scope(proof),PauseSignals() as signals:
                stage_commands=check.commands(frozen);base_env=dict(os.environ)
                current='build';reports.append(step(current,stage_commands[current],base_env,frozen,signals))
                install_env=capture_environment(ROOT/'install');check.validate_environment(install_env,frozen,installed=True)
                flow.atomic(out/'installed_environment.json',install_env)
                current='prefixes';prefix_command=['/usr/bin/python3','-c',PREFIX_CODE]
                reports.append(step(current,prefix_command,install_env,frozen,signals))
                prefixes=json.loads((out/'prefixes.log').read_text());check.validate_prefixes(prefixes,frozen)
                flow.atomic(out/'installed_prefixes.json',prefixes)
                for current in ('test','test_result','graph'):
                    reports.append(step(current,stage_commands[current],install_env,frozen,signals))
                check.require(not owned_processes(frozen['plan_id']),'owned software-check processes remain')
            check.require(git('rev-parse','HEAD')==frozen['body']['source_commit'] and not git('status','--porcelain'),'source changed during check')
            result=dict(final_state='SUCCESS',failed_stage=None,reports=reports,prefixes=prefixes,
                source_commit=frozen['body']['source_commit'],same_host_fresh_workspace_verified=True,
                clean_os_verified=False,container_run=False,physical_execution_verified=False,
                source_overlay_reused=False,original_workspace_modified=False,process_proof=proof)
            flow.atomic(out/'worker_result.json',result);print(json.dumps(result,sort_keys=True),flush=True);return 0
        except Exception as error:
            result=dict(final_state='FAILED',failed_stage=current,reason=type(error).__name__+': '+str(error),
                reports=reports,source_commit=frozen['body']['source_commit'],same_host_fresh_workspace_verified=False,
                clean_os_verified=False,container_run=False,physical_execution_verified=False,process_proof=proof)
            flow.atomic(out/'worker_result.json',result);print(json.dumps(result,sort_keys=True),flush=True);return 1


def launch(frozen,command):
    out=Path(frozen['body']['output_dir']);environment=check.clean_environment(frozen)
    previous=dict(os.environ);proof=visibility_proof();deadline=time.monotonic()+frozen['body']['deadlines_s']['launcher']
    with ownership_scope(proof),PauseSignals() as signals:
        def cancel():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
            if time.monotonic()>=deadline:return dict(mode='cancel',reason='isolated software check deadline')
            return None
        os.environ.clear();os.environ.update(environment)
        try:
            supervision=run_collector(command,ROOT,out,out/'launcher.log','isolated-worker-'+frozen['plan_id'],cancel,cancel_grace_s=90.)
        finally:os.environ.clear();os.environ.update(previous)
        leftover=cleanup_owned(frozen['plan_id'])
    flow.atomic(out/'launcher_supervision.json',dict(supervision=supervision,stage_cleanup=leftover,process_proof=proof))
    worker_report=flow.read(out/'worker_result.json') if (out/'worker_result.json').exists() else None
    passed=bool(worker_report and worker_report['final_state']=='SUCCESS'
        and worker_report['source_commit']==frozen['body']['source_commit']
        and worker_report['same_host_fresh_workspace_verified'] is True
        and [r['stage'] for r in worker_report['reports']]==['build','prefixes','test','test_result','graph']
        and all(r['return_code']==0 and not r['cancelled'] and not r['cleanup']['forced']
            and not r['cleanup']['remaining'] and not r['cleanup'].get('visibility_error') for r in worker_report['reports'])
        and supervision['return_code']==0
        and not supervision['cancelled'] and not supervision['cleanup']['forced']
        and not leftover['forced'] and not leftover['remaining'] and not leftover.get('visibility_error'))
    result=dict(final_state='SUCCESS' if passed else 'FAILED',source_commit=frozen['body']['source_commit'],
        failed_stage=worker_report.get('failed_stage') if worker_report else 'worker_startup',
        worker_final_state=worker_report['final_state'] if worker_report else None,supervision=supervision,
        stage_cleanup=leftover,same_host_fresh_workspace_verified=passed,clean_os_verified=False,
        container_run=False,physical_execution_verified=False,original_workspace_modified=False)
    flow.atomic(out/'result.json',result);print(json.dumps(result,sort_keys=True),flush=True)
    return 0 if passed else 1


def snapshot_source(frozen):
    body=frozen['body'];out=Path(body['output_dir']);checkout=Path(body['source_root'])
    check.require(not checkout.exists(),'source snapshot directory already exists')
    commands=[GIT+['clone','--shared','--no-checkout',body['source_repository'],str(checkout)],
        ['git','-c','safe.directory='+checkout.as_posix(),'-C',str(checkout),'checkout','--detach',body['source_commit']]]
    env=check.clean_environment(frozen);previous=dict(os.environ);proof=visibility_proof()
    with ownership_scope(proof),PauseSignals() as signals:
        os.environ.clear();os.environ.update(env)
        try:
            for index,command in enumerate(commands,1):
                deadline=time.monotonic()+body['deadlines_s']['snapshot']
                def cancel():
                    if signals.mode or time.monotonic()>=deadline:return dict(mode='cancel',reason='snapshot interrupted or timed out')
                    return None
                result=run_collector(command,Path(body['source_repository']),out,out/f'snapshot_{index}.log',
                    'isolated-snapshot-'+frozen['plan_id'],cancel)
                flow.atomic(out/f'snapshot_{index}_supervision.json',result)
                check.require(result['return_code']==0 and not result['cancelled'] and not result['cleanup']['forced'],'source snapshot command failed')
        finally:os.environ.clear();os.environ.update(previous)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path);parser.add_argument('--jobs',type=int,default=2)
    parser.add_argument('--execute',action='store_true');parser.add_argument('--worker',type=Path,help=argparse.SUPPRESS)
    args=parser.parse_args(argv)
    if args.worker:return worker(args.worker)
    if args.output_dir is None:parser.error('--output-dir required')
    if os.name!='posix':parser.error('run in Ubuntu/WSL')
    if args.output_dir.exists():parser.error('choose a new output; no resume or overwrite')
    commit=git('rev-parse','HEAD')
    if args.execute and git('status','--porcelain'):parser.error('commit source before an actual isolated check')
    frozen=check.plan(ROOT,args.output_dir,commit,args.jobs);out=Path(frozen['body']['output_dir']);out.mkdir(parents=True)
    flow.atomic(out/'plan.json',frozen)
    for name in ('home','cache','config','tmp'):(out/name).mkdir()
    (out/'config/colcon_defaults.yaml').write_text('{}\n')
    if not args.execute:print(json.dumps(dict(plan_id=frozen['plan_id'],execute=False,scope=check.POLICY)));return 0
    temporary=Path(frozen['body']['temporary_dir'])
    check.require(not temporary.exists() and not temporary.is_symlink(),'temporary directory is not fresh')
    temporary.mkdir(mode=0o700)
    probe=check.temporary_storage_probe(temporary);flow.atomic(out/'temporary_storage.json',probe)
    check.require(probe['passed'],'native temporary descriptor probe failed; do not start a long build')
    snapshot_source(frozen)
    checkout=Path(frozen['body']['source_root'])
    command=['/bin/bash','--noprofile','--norc',str(checkout/'scripts/isolated_software_env.sh'),
        str(checkout/'scripts/run_isolated_software_check.py'),'--worker',str(out)]
    return launch(frozen,command)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,KeyError,TypeError,subprocess.SubprocessError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
