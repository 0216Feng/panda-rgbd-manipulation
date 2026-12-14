#!/usr/bin/env python3
"""Collect one positive-Y input and three preregistered release trials; no gate credit."""
import argparse
from hashlib import sha256
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]

from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded,bounded_hand_effort as effort
from panda_manipulation import execution_profiles as profiles,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import PauseSignals,ownership_scope,run_collector,visibility_proof
from panda_manipulation.native_hand_effort_readback import verify_hold_interruption
from panda_manipulation.resumable_experiment import atomic,digest,inventory
from panda_manipulation.start_scene_admission import paired_admission_errors

SCENE='obstacle.positive_y_barrier.01'
CASES=(('native_linear','native',effort.LINEAR_RELEASE),('native_quintic','native',effort.QUINTIC_RELEASE),
       ('python_quintic','python',effort.QUINTIC_RELEASE))


def task_command(backend,waveform,output,snapshot,runtime):
    base=regression_scene.command(backend,SCENE,output,snapshot,sys.executable)
    base=profiles.command(base,backend,profiles.FULL_RESET)
    base+=['--placement-goal-xy',*map(str,bounded.registry.parent.PLACEMENT_XY)]
    return bounded.registry.task_command(base,backend,runtime=runtime)+['--hand-release-waveform',waveform]


def replay(directory,backend,waveform,runtime,snapshot,receipt,*,worker_profile='stock',lift_profile='off',
           fixed_pad_diagnostic=False,pad_qualification=False):
    config=read(directory/'experiment_config.json')
    result=read(directory/'result.json')
    verify_source(read(directory/'source_manifest.json'),config,runtime['source_commit'])
    native=backend=='native'
    task=result['native_result' if native else 'pipeline_result']
    metrics=result['physical_validation' if native else 'physical_row']
    if config.get('controlled_target_snapshot')!=snapshot or sha256((directory/'world.sdf').read_bytes()).hexdigest()!=snapshot['body']['world_sha256']:
        raise ValueError('study task snapshot or world differs')
    log=(directory/('launch.log' if native else 'trial_001.log')).read_text().splitlines()
    raw=(directory/'launch_raw.log').read_text().splitlines() if native else log
    errors=bounded.replay_runtime(backend,config,task,result,log,runtime[bounded.RUNTIME_KEY],
                                  release_waveform=waveform,worker_profile=worker_profile,lift_profile=lift_profile,
                                  fixed_pad_diagnostic=fixed_pad_diagnostic,pad_qualification=pad_qualification)
    errors+=bounded.replay_terminal(backend,task,raw)
    succeeded=result['final_state']=='SUCCESS'
    if receipt['return_code']!=(0 if succeeded else 1):
        errors.append('collector process and producer verdict differ')
    if succeeded:
        errors+=bounded.replay_hand(backend,task)
        shutdown=result.get('shutdown_health_verified' if native else 'strict_shutdown_verified')
        if shutdown is not True or metrics.get('final_state')!='SUCCESS':
            errors.append('physical validation or shutdown absent')
    release=None
    if native:
        runtime_hand=task.get('native_bounded_hand_runtime') or {}
        stores=[e for e in task['execution_events'] if e['event']=='controller_command' and e['stage']=='release gripper']
        if runtime_hand.get('hold_interruption') is not None:
            witness=verify_hold_interruption(task)
            if witness!=result.get('replayed_hand_hold_interruption'):
                errors.append('stored release refusal differs from independent replay')
            release=witness
        elif succeeded:
            hold=runtime_hand['holds'][-1]
            release=dict(hold_samples=len(hold['samples']),speed_peak_m_s=max(
                abs(v) for row in hold['samples'] for v in row['feedback_velocities_m_s']))
    else:
        stores=[e for e in task.get('gripper_command_history',[]) if e['stage']=='gripper_open'
                and e['points'][0]['effort']==[-3.,-3.]]
        if succeeded:
            hold=[e for e in task['hand_effort_runtime']['events'] if e['kind']=='terminal_hold'][-1]
            release=dict(hold_samples=len(hold['records']),speed_peak_m_s=max(
                abs(v) for row in hold['records'] for v in row['snapshot']['feedback_velocities_m_s']))
    if stores:
        goal,=stores
        expected=effort.command(goal['points'][0]['positions'],.035,-3.,
            previous_reference=goal['points'][0]['positions'],quintic_release=waveform==effort.QUINTIC_RELEASE)
        if any(goal[key]!=value for key,value in expected.items()):
            errors.append('actual release derivative/effort waveform differs')
    elif succeeded:
        errors.append('actual release waveform was not recorded')
    return dict(backend=backend,waveform=waveform,physical_success=succeeded,integrity_errors=errors,release=release,
        reason=task.get('reason',task.get('failure_reason')),release_action_recorded=bool(stores),
        metrics={k:metrics.get(k) for k in ('lift_delta_m','place_error_m','final_tilt_deg')},
        evidence_sha256=inventory(directory)),task.get('start_scene_admission')


def checkpoint(path,value):
    if path.exists():
        if read(path)!=value:raise ValueError('study checkpoint changed: '+path.name)
    else:
        atomic(path,value)


def collect_once(out,name,command,tag,pause):
    destination=out/name
    log=out/(name+'.log')
    evidence=out/(name+'-supervision.json')
    if evidence.exists():
        receipt=read(evidence)
    else:
        if log.exists() or destination.exists():
            raise ValueError('attempt lacks a completed supervisor receipt: '+name)
        if pause():raise ValueError('study interrupted before '+name)
        print('Starting '+name,flush=True)
        receipt=run_collector(command,ROOT,destination,log,tag,pause)
        atomic(evidence,receipt)
    if (receipt['cancelled'] or receipt['cleanup']['forced'] or receipt['cleanup']['remaining']
            or not receipt['producer_result_present'] or not log.is_file() or not (destination/'result.json').is_file()):
        raise ValueError('unproven collector exit; study stopped at '+name)
    return receipt


def main():
    import fcntl
    from panda_manipulation.experiment_process import owned_processes
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--controller-clock-profile',type=Path)
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    out=args.output_dir.resolve()
    if not out.is_relative_to(ROOT/'artifacts/runs') or out.exists()!=args.resume:
        raise ValueError('use a fresh artifacts/runs directory or explicitly resume an existing study')
    if args.resume==(args.controller_clock_profile is not None):
        raise ValueError('supply the clock only when declaring a fresh study')
    clock=args.controller_clock_profile
    if args.resume:clock=Path(read(out/'plan.json')['runtime'][bounded.RUNTIME_KEY]['profile_path'])
    runtime=runtime_identity(clock)
    if runtime['dirty']:raise ValueError('freeze the study source first')
    source=out/'source'
    capture=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
             '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    jobs={name:task_command(backend,waveform,out/name,source/'snapshot.json',runtime)
          for name,backend,waveform in CASES}
    plan=dict(policy='positive_y_release_waveform_study_v1',runtime=runtime,scene=SCENE,source=capture,
              tasks=[dict(case=name,backend=backend,waveform=waveform,command=jobs[name])
                     for name,backend,waveform in CASES],formal_slots=0,retries=0)
    if not args.resume:out.mkdir(parents=True,exist_ok=False)
    checkpoint(out/'plan.json',plan)
    tag=digest(plan)
    rows=[];paired=[];first=None
    with (out/'writer.lock').open('a') as lock,ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if owned_processes(tag):raise ValueError('study descendants still running')
        def pause():
            if signals.mode:
                return dict(mode='cancel',reason=signals.reason)

        receipt=collect_once(out,'source',capture,tag,pause)
        if receipt['return_code']!=0 or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('fresh controlled input failed; no task dispatched')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        snapshot=load_snapshot(source/'snapshot.json')
        for name,backend,waveform in CASES:
            receipt=collect_once(out,name,jobs[name],tag,pause)
            row,start=replay(out/name,backend,waveform,runtime,snapshot,receipt)
            rows.append(dict(row,case=name))
            if start is None:paired.append('missing measured initial scene in '+name)
            elif first is None:first=start
            else:paired+=paired_admission_errors(first,start)
            print(name+': '+str(row['physical_success'])+' '+str(row['reason']),flush=True)
            checkpoint(out/(name+'-readback.json'),rows[-1])
        checkpoint(out/'result.json',dict(snapshot_id=snapshot['snapshot_id'],formal_slots=0,
            paired_admission_errors=paired,tasks=rows))
    return int(bool(paired or any(row['integrity_errors'] for row in rows)))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
