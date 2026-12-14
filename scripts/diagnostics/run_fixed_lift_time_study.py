#!/usr/bin/env python3
"""Compare the original lift with 6/5 duration from one new fixed input."""
import argparse
import fcntl
from math import degrees
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.run_release_waveform_study import checkpoint,collect_once,replay
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded,execution_profiles as profiles,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,owned_processes,ownership_scope,visibility_proof
from panda_manipulation.fixed_lift_time_study import REFERENCE,SLOW,replay as lift_replay
from panda_manipulation.late_held_diagnostic import replay_evidence
from panda_manipulation.outside_time_law import shape_bound
from panda_manipulation.resumable_experiment import digest
from panda_manipulation.start_scene_admission import paired_admission_errors

SCENE='fixed.nominal.01'
MODES=(REFERENCE,SLOW)


def job(mode,out,snapshot,runtime):
    cmd=regression_scene.command('python',SCENE,out,snapshot,sys.executable)
    cmd=profiles.command(cmd,'python',profiles.FULL_RESET)
    cmd+=['--placement-goal-xy',*map(str,bounded.eight_worker_nominal_registry.parent.PLACEMENT_XY)]
    return bounded.eight_worker_nominal_registry.task_command(cmd,'python',runtime=runtime)+['--fixed-lift-time-profile',mode]


def lift_outcome(directory,mode,row):
    result=read(directory/'result.json');task=result['pipeline_result']
    source=None
    try:
        proof,source=lift_replay(directory,task,mode)
        row['lift_schedule']=proof
    except (OSError,ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        row['integrity_errors'].append('no comparable lift archive: '+str(error))
    row['selected_grasp_candidate_id']=task.get('selected_grasp_candidate_id')
    selected=[e for e in task['arm_timing_events'] if e['step']=='cartesian_pre_place_transfer_stage_1_of_4']
    row['first_transfer_commanded']=bool(selected and selected[0]['controller_commanded'])
    if selected and (held:=selected[0].get('late_held_dispatch')) and 'attachment' in held:
        replay_evidence(held,task)
        arc=held['attachment']['physical']
        row['first_transfer_boundary']=dict(translation_m=arc['translation_m'],rotation_deg=degrees(arc['rotation_rad']),
            guard_passed=held['attachment']['passed'],reason=held.get('reason'))
    return source


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--controller-clock-profile',type=Path)
    p.add_argument('--resume',action='store_true')
    args=p.parse_args();out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT/'artifacts/runs') or out.exists()!=args.resume:
        raise ValueError('use a fresh private output or explicitly resume the same study')
    if args.resume==(args.controller_clock_profile is not None):
        raise ValueError('provide the clock only for a new study')
    clock=args.controller_clock_profile
    if args.resume:clock=Path(read(out/'plan.json')['runtime'][bounded.RUNTIME_KEY]['profile_path'])
    runtime=runtime_identity(clock)
    if runtime['dirty']:raise ValueError('commit the comparison source first')
    source=out/'source'
    capture=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
             '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    commands={mode:job(mode,out/mode,source/'snapshot.json',runtime) for mode in MODES}
    plan=dict(policy='fixed_same_snapshot_lift_time_pair_v1',scene=SCENE,runtime=runtime,
              source=capture,order=list(MODES),commands=commands,formal_slots=0,retries=0,
              question='Does changing only lift duration preserve the original grasp through the first transfer guard?')
    if not args.resume:out.mkdir(parents=True,exist_ok=False)
    checkpoint(out/'plan.json',plan)
    tag=digest(plan)
    rows=[];sources=[];starts=[]
    with (out/'writer.lock').open('a') as lock,ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if owned_processes(tag):raise ValueError('study still has owned processes')
        def stop():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        src=collect_once(out,'source',capture,tag,stop)
        if src['return_code']!=0 or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh fixed input did not pass')
        snapshot=load_snapshot(source/'snapshot.json')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        for mode in MODES:
            receipt=collect_once(out,mode,commands[mode],tag,stop)
            row,start=replay(out/mode,'python',bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,
                worker_profile=bounded.EIGHT,lift_profile=mode)
            sources.append(lift_outcome(out/mode,mode,row))
            starts.append(start)
            rows.append(dict(row,mode=mode))
            checkpoint(out/(mode+'-readback.json'),rows[-1])
            print(mode+': '+str(row['physical_success'])+' '+str(row['reason']),flush=True)
    errors=paired_admission_errors(*starts)+[e for row in rows for e in row['integrity_errors']]
    if rows[0]['selected_grasp_candidate_id']!=rows[1]['selected_grasp_candidate_id']:
        errors.append('selected grasp differs across the pair')
    cross_shape=None
    if all(path is not None for path in sources):
        try:cross_shape=shape_bound(*sources)
        except ValueError as error:errors.append('canonical paths between runs differ: '+str(error))
    if any('first_transfer_boundary' not in row for row in rows):
        errors.append('both cases did not reach the comparable transfer boundary')
    checkpoint(out/'diagnostic.json',dict(source_commit=runtime['source_commit'],snapshot_id=snapshot['snapshot_id'],
        cases=rows,paired_geometry=cross_shape,comparison_errors=errors,duration_only_comparable=not errors,
        formal_slots=0))
    print('Comparison errors:',errors,flush=True)
    return int(bool(errors))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
