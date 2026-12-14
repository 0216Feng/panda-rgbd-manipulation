"""Fresh same-world simulated arm-stop pair. Neither task nor physics is promoted."""
import argparse
from contextlib import ExitStack
import fcntl
from hashlib import sha256
from pathlib import Path
import subprocess
import sys
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from panda_manipulation import fixed_regression,regression_scene,sensor_runtime
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import run_collector,ownership_scope,visibility_proof
from panda_manipulation.resumable_experiment import atomic,read
from panda_manipulation.start_scene_admission import paired_admission_errors
from panda_manipulation.native_arm_cancel import capture_errors
from run_arm_motion_cancel_smoke import verify_capture

SCENE='fixed.nominal.01'


def require(ok,why):
    if not ok:raise ValueError(why)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def task_command(backend,out,snapshot,scene_id):
    scene=['--regression-scene',scene_id,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    snapshot=['--controlled-target-snapshot-file',str(snapshot)]
    flags=[x for x in fixed_regression.COMMON if x not in ('--observe-home-feedback','--observe-transfer-rotation','--observe-physical-trace')]
    if backend=='native':
        return [sys.executable,'scripts/run_mtc_gazebo_smoke.py','--output-dir',str(out)]+scene+snapshot+flags+fixed_regression.NATIVE+['--probe-arm-cancellation']
    if backend=='python':
        return [sys.executable,'scripts/run_arm_motion_cancel_smoke.py','--output-dir',str(out)]+snapshot+['--owned-execute-trajectory','--regression-scene',scene_id]
    raise ValueError('unknown stop backend')


def commands(out):
    result=dict(source=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(out/'source'),
                        '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf'])
    result.update({b:task_command(b,out/b,out/'source/snapshot.json',SCENE) for b in ('native','python')})
    return result


def grade(out):
    plan=read(out/'plan.json')
    records={};require(plan['formal_slots']==0 and plan['commands']==commands(out),'pair plan changed')
    before=plan['sensor_runtime']
    for group in ('source','native','python'):
        receipt=read(out/(group+'-supervisor.json'))
        require(receipt['return_code']==0 and not receipt['cancelled'] and receipt['producer_result_present'] and
                receipt['cleanup']==dict(actions=[],remaining=[],forced=False,visibility_error=None),
                'incomplete supervisor receipt: '+group)
        d=out/group;cfg=read(d/'experiment_config.json');r=read(d/'result.json')
        require(cfg['source_commit']==plan['source_commit'] and r['final_state']=='SUCCESS','source or capture differs: '+group)
        records[group]=cfg,r
    snap=load_snapshot(out/'source/snapshot.json')
    require(snap['body']['source_commit']==plan['source_commit'] and records['source'][1]['snapshot_id']==snap['snapshot_id'],'source mismatch')
    cfg,src=records['source']
    require(cfg['sensor_runtime_before']==src['sensor_runtime_before']==before and src['sensor_files_unchanged']
            and src['strict_shutdown_verified'] and src['actual_sdk_sensor']['actual_process_maps'],
            'source SDK or strict shutdown receipt differs')
    rows=[];admissions=[]
    for group in ('native','python'):
        cfg,r=records[group];d=out/group
        require(cfg['controlled_target_snapshot']==snap and digest(d/'world.sdf')==snap['body']['world_sha256'],
                'different input/world: '+group)
        sr=r['selected_sensor_runtime']
        require(cfg['selected_sensor_runtime_before']==before==sr['frozen_runtime'] and sr['verified'] is True
                and sr['files_unchanged'] is True and sr['errors']==[],'different SDK evidence: '+group)
        native=group=='native'
        t=r['native_result' if native else 'pipeline_result']
        physical=r['physical_validation' if native else 'physical_row']
        stop=r['independent_stop_feedback' if native else 'independent_arm_stop']
        errs=capture_errors(t,stop,physical) if native else verify_capture(t,stop,physical,cfg)
        require(not errs and r['task_failure_promoted'] is False and r['formal_fault_acceptance_completed'] is False,
                group+' stop replay failed: '+str(errs))
        require(r['shutdown_health_verified'] if native else physical['lifecycle']['strict_shutdown_verified'],
                group+' strict shutdown absent')
        require(stop['final_state']=='SUCCESS' and t['final_state']==physical['final_state']=='FAILED',
                'fault changed to a physically successful pick')
        if group=='python':
            require(isinstance(stop.get('clock_entry'),dict) or isinstance(stop.get('clock_alignment'),dict),
                    'missing time-aligned Python stop receipt')
        admissions.append(t['start_scene_admission'])
        rows.append(dict(backend=group,stop='SUCCESS',task='FAILED',physical='FAILED',samples=len(stop['samples']),
                         stop_window_s=stop['elapsed_s'],capture_sha256=digest(d/'result.json')))
    errors=paired_admission_errors(*admissions)
    require(not errors,'task admission mismatch: '+str(errors))
    return dict(source_commit=plan['source_commit'],snapshot_id=snap['snapshot_id'],world_sha256=snap['body']['world_sha256'],
                rows=rows,formal_slots=0,qualification_diagnostic=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path);p.add_argument('--execute',action='store_true');p.add_argument('--audit',action='store_true')
    a=p.parse_args();out=a.output.resolve()
    require(out.parent==ROOT/'artifacts/runs' and not(a.execute and a.audit),'invalid private output/control')
    if a.audit:
        require(grade(out)==read(out/'diagnostic.json'),'saved pair differs from replay')
        print('paired cancellation rechecked; no formal slots');return
    git=['git','-c',f'safe.directory={ROOT}','-c','core.autocrlf=false','-c','core.safecrlf=false','-C',str(ROOT)]
    require(not subprocess.check_output(git+['status','--porcelain']), 'commit candidate first')
    commit=subprocess.check_output(git+['rev-parse','HEAD'],text=True).strip()
    world,_=regression_scene.prepare_world((ROOT/'src/panda_manipulation/worlds/panda_table.sdf').read_bytes(),SCENE)
    _,_,_,runtime=sensor_runtime.prepare_capture_sensor(ROOT,world,'serialized','absolute_sdf')
    plan=dict(source_commit=commit,formal_slots=0,commands=commands(out),sensor_runtime=runtime,outer_deadline_s=350,
              question='Does each backend cancel its own moving simulated arm, stop, and exit cleanly on identical visual input?')
    if not a.execute:out.mkdir();atomic(out/'plan.json',plan);print(out);return
    require(read(out/'plan.json')==plan,'plan/runtime changed')
    with ExitStack() as stack:
        obstacle=ROOT/'artifacts/runs/formal_obstacle_72ae31e'
        for path,mode in ((obstacle/'writer.lock',fcntl.LOCK_SH),(out.parent/'normal_release_family.lock',fcntl.LOCK_EX)):
            f=stack.enter_context(path.open('r' if mode==fcntl.LOCK_SH else 'a+'));fcntl.flock(f,mode|fcntl.LOCK_NB)
        proof=visibility_proof();tag=uuid.uuid4().hex;atomic(out/'started.json',dict(tag=tag,proof=proof))
        stack.enter_context(ownership_scope(proof))
        for group in ('source','native','python'):
            start=time.monotonic()
            s=run_collector(plan['commands'][group],ROOT,out/group,out/(group+'.log'),tag,
                lambda:dict(mode='cancel') if time.monotonic()-start>=plan['outer_deadline_s'] else None)
            atomic(out/(group+'-supervisor.json'),s)
            require(not s['cancelled'] and s['producer_result_present'] and s['return_code']==0,
                    'collector failed/no replacement: '+group)
        atomic(out/'diagnostic.json',grade(out))
        print('paired cancellation verified; zero formal slots')


if __name__=='__main__':main()
