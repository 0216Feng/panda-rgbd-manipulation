#!/usr/bin/env python3
"""One passive fixed-scene Gazebo load observation; no motion profile change."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.audit_fixed_lift_drift import replay as drift_replay
from diagnostics.run_fixed_lift_time_study import SCENE,job
from diagnostics.run_release_waveform_study import checkpoint,collect_once,replay
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,ownership_scope,visibility_proof
from panda_manipulation.lift_load_witness import SPEC,replay as load_replay
from panda_manipulation.resumable_experiment import digest

ENV='PANDA_NATIVE_LIFT_STREAM'


def file_hash(path):
    return sha256(path.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller-clock-profile',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args();out=a.output_dir.resolve()
    if (not out.is_relative_to(ROOT/'artifacts/runs') or out.exists() or
            any(os.environ.get('PANDA_NATIVE_'+k+'_STREAM') for k in ('LIFT','PULSE','FINGER','CARRY'))):
        raise ValueError('use a fresh private output and no inherited witness')
    runtime=runtime_identity(a.controller_clock_profile)
    if runtime['dirty']:raise ValueError('commit the observational diagnostic source first')
    observer=ROOT/'install/panda_manipulation_cpp/lib/panda_manipulation_cpp/pulse_stream_witness'
    source=out/'source'
    capture=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
             '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    argv=job('off',out/'python',source/'snapshot.json',runtime)
    plan=dict(policy='one_fixed_lift_load_witness_v1',scene=SCENE,runtime=runtime,source=capture,
              task=argv,observer_sha256=file_hash(observer),witness=SPEC,formal_slots=0,retries=0,
              question='At the original held-rotation crossing, what were both simulated contact loads and patch centroids?')
    out.mkdir(parents=True,exist_ok=False)
    checkpoint(out/'plan.json',plan)
    tag=digest(plan)
    with ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        def pause():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        acquisition=collect_once(out,'source',capture,tag,pause)
        if acquisition['return_code'] or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh fixed input did not pass')
        snapshot=load_snapshot(source/'snapshot.json')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        with TemporaryDirectory(prefix='panda-fixed-lift-',dir='/tmp') as staging:
            spool=Path(staging)/'lift-native.jsonl'
            os.environ[ENV]=str(spool)
            try:receipt=collect_once(out,'python',argv,tag,pause)
            finally:
                os.environ.pop(ENV,None)
                if spool.is_file():
                    with (out/'lift-native.jsonl').open('xb') as archive,spool.open('rb') as original:
                        shutil.copyfileobj(original,archive)
    if file_hash(observer)!=plan['observer_sha256']:raise ValueError('observer binary changed')
    row,_=replay(out/'python','python',bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,worker_profile=bounded.EIGHT)
    result=read(out/'python/result.json')
    task=result['pipeline_result']
    detail=series=None
    try:
        detail,series=load_replay(out/'lift-native.jsonl',task,out/'python/world.sdf')
        checkpoint(out/'lift-series.json',series)
    except (OSError,ValueError,KeyError,TypeError,IndexError,StopIteration,RuntimeError) as error:
        row['integrity_errors'].append('native lift load did not replay: '+str(error))
    drift=None
    if task.get('failure_reason')=='late held dispatch refused: observed payload drift exceeds held-state limits':
        drift=drift_replay(out/'python')
    checkpoint(out/'diagnostic.json',dict(task=row,drift=drift,contact_load=detail,formal_slots=0))
    print('Lift load:',None if detail is None else detail['classification'],
          'physical:',row['physical_success'],'errors:',row['integrity_errors'],flush=True)
    return int(bool(row['integrity_errors']))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,RuntimeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
