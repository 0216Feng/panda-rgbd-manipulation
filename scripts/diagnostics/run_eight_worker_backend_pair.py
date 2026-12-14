#!/usr/bin/env python3
"""Validate the same eight-worker configuration on both backends of one negative-Y input."""
import argparse
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.run_release_waveform_study import checkpoint,collect_once,replay
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded,execution_profiles as profiles,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,ownership_scope,visibility_proof
from panda_manipulation.resumable_experiment import digest
from panda_manipulation.start_scene_admission import paired_admission_errors

SCENE='obstacle.negative_y_barrier.01'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller-clock-profile',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args()
    out=a.output_dir.resolve()
    if not out.is_relative_to(ROOT/'artifacts/runs') or out.exists():
        raise ValueError('use a fresh private run directory')
    runtime=runtime_identity(a.controller_clock_profile)
    if runtime['dirty']:raise ValueError('commit the diagnostic source first')
    source=out/'source'
    source_argv=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
                 '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    def job(backend):
        cmd=regression_scene.command(backend,SCENE,out/backend,source/'snapshot.json',sys.executable)
        cmd=profiles.command(cmd,backend,profiles.FULL_RESET)
        cmd+=['--placement-goal-xy',*map(str,bounded.registry.parent.PLACEMENT_XY)]
        return bounded.eight_worker_registry.task_command(cmd,backend,runtime=runtime)
    jobs={backend:job(backend) for backend in ('native','python')}
    plan=dict(policy='same_snapshot_eight_worker_backend_pair_v1',runtime=runtime,scene=SCENE,
              source=source_argv,tasks=jobs,formal_slots=0,retries=0)
    out.mkdir(parents=True,exist_ok=False)
    checkpoint(out/'plan.json',plan)
    tag=digest(plan)
    rows=[];starts=[]
    with ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        def stop():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        source_receipt=collect_once(out,'source',source_argv,tag,stop)
        if source_receipt['return_code'] or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh RGB-D acquisition did not pass')
        snapshot=load_snapshot(source/'snapshot.json')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        for backend,cmd in jobs.items():
            receipt=collect_once(out,backend,cmd,tag,stop)
            row,start=replay(out/backend,backend,bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,worker_profile=bounded.EIGHT)
            rows.append(row);starts.append(start)
            checkpoint(out/(backend+'-readback.json'),row)
            print(backend+': '+str(row['physical_success'])+' '+str(row['reason']),flush=True)
    errors=paired_admission_errors(*starts)+[e for row in rows for e in row['integrity_errors']]
    passed=not errors and all(row['physical_success'] for row in rows)
    checkpoint(out/'diagnostic.json',dict(source_commit=runtime['source_commit'],snapshot_id=snapshot['snapshot_id'],
        paired_admission_errors=errors,passed=passed,cases=rows,formal_slots=0))
    return int(not passed)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
