#!/usr/bin/env python3
"""Prove that both backends can execute the same fixed flat-pad workcell input."""
import argparse
import fcntl
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.run_fixed_lift_load_witness import file_hash
from diagnostics.run_fixed_lift_time_study import job as python_job
from diagnostics.run_fixed_pad_pair import capture_once,model_identity
from diagnostics.run_release_waveform_study import checkpoint,collect_once,replay
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded,execution_profiles as profiles,regression_scene
from panda_manipulation.admission_model import verify_terminal
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,owned_processes,ownership_scope,visibility_proof
from panda_manipulation.finger_contact_geometry import FIXED_PAD_SCENE as SCENE,FLAT,task_contact_profile
from panda_manipulation.lift_load_witness import replay as lift_replay
from panda_manipulation.native_outside import readback_errors as native_outside_errors
from panda_manipulation.postplan_hold import hold_errors
from panda_manipulation.resumable_experiment import digest
from panda_manipulation.start_scene_admission import paired_admission_errors


BACKENDS=('native','python')


def job(backend,out,snapshot,runtime,peer_hash):
    if backend=='python':
        return python_job('off',out,snapshot,runtime)+['--finger-contact-profile',FLAT,'--fixed-pad-diagnostic']
    cmd=regression_scene.command(backend,SCENE,out,snapshot,sys.executable)
    cmd=profiles.command(cmd,backend,profiles.FULL_RESET)
    cmd+=['--placement-goal-xy',*map(str,bounded.eight_worker_nominal_registry.parent.PLACEMENT_XY)]
    return bounded.eight_worker_nominal_registry.task_command(cmd,backend,runtime=runtime)+[
        '--peer-flat-pad-urdf-sha256',peer_hash,'--fixed-pad-diagnostic']


def audit_contact(backend,task,out):
    if task_contact_profile(task)!=FLAT:
        raise ValueError('record does not bind the fixed pad model')
    if backend=='native':
        issues=native_outside_errors(task)+hold_errors(task,require_witness=True)
        if issues:raise ValueError('; '.join(issues))
        hold=task.get('postplan_hold_record') or {}
        if hold.get('accepted') is not True:raise ValueError('no admitted native postplan bilateral pad hold')
        return dict(source='native postplan raw contact pairs',samples=len(hold['samples']))
    summary,_=lift_replay(out/'python-lift-native.jsonl',task,out/'python/world.sdf')
    if not summary['complete_paired_force_samples']:
        raise ValueError('no native CDR bilateral pad evidence in Python lift')
    return dict(source='passive native CDR lift',samples=summary['complete_paired_force_samples'],
                classification=summary['classification'],peak_deg=summary['peak']['relative_deg'])


def audit_case(out,backend,runtime,snapshot,receipt,peer_hash):
    directory=out/backend
    row,start=replay(directory,backend,bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,
                     worker_profile=bounded.EIGHT,fixed_pad_diagnostic=True)
    result=read(directory/'result.json')
    task=result['native_result' if backend=='native' else 'pipeline_result']
    row['collector_errors']=result.get('errors',[])
    row['selected_grasp']=task.get('shared_grasp_selected_id' if backend=='native' else 'selected_grasp_candidate_id')
    try:
        if start['robot_description_sha256']!=peer_hash or verify_terminal(task,directory/'world.sdf',FLAT)!=result['fk_replay']:
            raise ValueError('actual or independently replayed model differs from the shared pad model')
        row['pad_contact']=audit_contact(backend,task,out)
    except (ValueError,KeyError,TypeError,OSError,RuntimeError,AttributeError,IndexError) as error:
        row['integrity_errors'].append('pad evidence: '+str(error))
    return row,start


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--resume',action='store_true')
    a=p.parse_args();out=a.output_dir.resolve()
    if (not out.is_relative_to(ROOT/'artifacts/runs') or out.exists()!=a.resume
            or a.resume==(a.controller_clock_profile is not None)
            or any(os.environ.get('PANDA_NATIVE_'+k+'_STREAM') for k in ('LIFT','PULSE','FINGER','CARRY'))):
        raise ValueError('use a fresh private directory with a clock, or explicit same-source resume')
    clock=Path(read(out/'plan.json')['runtime'][bounded.RUNTIME_KEY]['profile_path']) if a.resume else a.controller_clock_profile
    runtime=runtime_identity(clock)
    if runtime['dirty']:raise ValueError('commit the paired source first')
    peer_hash=model_identity()['urdf'][FLAT]
    binaries=[ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp'/name
              for name in ('pulse_stream_witness','held_state_reader','mtc_manipulation_smoke')]
    source=out/'source'
    capture=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
             '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    commands={key:job(key,out/key,source/'snapshot.json',runtime,peer_hash) for key in BACKENDS}
    plan=dict(policy='fixed_pad_same_model_backend_pair_v1',scene=SCENE,runtime=runtime,peer_hash=peer_hash,
              source=capture,order=list(BACKENDS),commands=commands,formal_slots=0,retries=0,
              executable_sha256={binary.name:file_hash(binary) for binary in binaries})
    if not a.resume:out.mkdir(parents=True,exist_ok=False)
    checkpoint(out/'plan.json',plan);tag=digest(plan)
    rows=[];starts=[]
    with (out/'writer.lock').open('a') as lock,ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if owned_processes(tag):raise ValueError('previous study processes are still running')
        def pause():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        receipt=collect_once(out,'source',capture,tag,pause)
        if receipt['return_code'] or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh fixed input did not pass')
        snapshot=load_snapshot(source/'snapshot.json')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        for backend in BACKENDS:
            collector=capture_once if backend=='python' else collect_once
            receipt=collector(out,backend,commands[backend],tag,pause)
            row,start=audit_case(out,backend,runtime,snapshot,receipt,peer_hash)
            rows.append(row);starts.append(start)
            checkpoint(out/(backend+'-readback.json'),row)
            print(backend+': '+str(row['physical_success'])+' '+str(row['integrity_errors'])+' '+str(row['reason']),flush=True)
    if {binary.name:file_hash(binary) for binary in binaries}!=plan['executable_sha256']:
        raise ValueError('task or observer binaries changed during capture')
    errors=paired_admission_errors(*starts)+[error for row in rows for error in row['integrity_errors']]
    passed=not errors and all(row['physical_success'] for row in rows)
    checkpoint(out/'diagnostic.json',dict(source_commit=runtime['source_commit'],snapshot_id=snapshot['snapshot_id'],
        peer_hash=peer_hash,cases=rows,paired_admission_errors=errors,passed=passed,formal_slots=0))
    print('Same-model fixed pad physical pair:',passed,errors,flush=True)
    return int(not passed)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,RuntimeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
