#!/usr/bin/env python3
"""One same-source negative-Y task with an owned, passive SDK clock witness."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.audit_contact_publication_gap import replay as gap_replay
from diagnostics.gazebo_step_witness.report import accepted_windows,align,load
from diagnostics.gazebo_step_witness.smoke import SERVICE,SDK,attach
from diagnostics.run_render_adapter_probe import RENDER_VARS,renderer_workers
from diagnostics.run_release_waveform_study import collect_once,replay
from diagnostics.sdk_cpu_partition import TerminalLog
from run_bounded_hand_obstacle import runtime_identity
from run_fixed_regression import read,verify_source
from panda_manipulation import bounded_obstacle_qualification as bounded,execution_profiles as profiles,regression_scene
from panda_manipulation.controlled_target_snapshot import load_snapshot
from panda_manipulation.experiment_process import ownership_scope,owned_processes,visibility_proof,PauseSignals
from panda_manipulation.resumable_experiment import atomic,digest

SCENE='obstacle.negative_y_barrier.01'
MISSING_TERMINAL='task_terminal_unavailable'


def file_hash(path):
    return sha256(path.read_bytes()).hexdigest()


def sdk_environment(tag):
    candidates=[]
    for ident in owned_processes(tag):
        proc=Path('/proc')/str(ident['pid'])
        try:
            if (proc/'exe').resolve(strict=True)!=SDK.resolve(strict=True):continue
            entries=(proc/'environ').read_bytes().split(b'\0')
        except (FileNotFoundError,ProcessLookupError):
            continue
        partitions=[os.fsdecode(v.split(b'=',1)[1]) for v in entries if v.startswith(b'GZ_PARTITION=')]
        if len(partitions)!=1 or not re.fullmatch(r'panda_benchmark_[1-9]\d*_1',partitions[0]):
            raise ValueError('owned SDK lacks the isolated diagnostic partition')
        candidates.append((ident,partitions[0]))
    if len(candidates)>1:raise ValueError('more than one owned Gazebo SDK')
    return candidates[0] if candidates else None


def command(out,snapshot,runtime,worker_profile='stock'):
    argv=regression_scene.command('python',SCENE,out,snapshot,sys.executable)
    argv=profiles.command(argv,'python',profiles.FULL_RESET)
    argv+=['--placement-goal-xy',*map(str,bounded.registry.parent.PLACEMENT_XY)]
    argv=bounded.quintic_registry.task_command(argv,'python',runtime=runtime)
    if worker_profile!='stock':argv+=['--sdk-render-worker-profile',worker_profile]
    return argv


def assess_task_timing(lanes,result,row,*,monotonic_trace):
    task=result.get('pipeline_result') or {}
    events=task.get('arm_timing_events')
    if task.get('final_state') not in ('SUCCESS','FAILED') or not isinstance(events,list):
        row['physical_success']=False
        row['integrity_errors'].append('task lacks a terminal with sealed arm timing events')
        timeout=next((x for x in result.get('errors',[]) if x.startswith('trial timed out ')),None)
        if timeout and not row.get('reason'):row['reason']=timeout
        return MISSING_TERMINAL,None,None
    refusal=next((e['late_held_dispatch']['contact_refusal'] for e in events
                  if (e.get('late_held_dispatch') or {}).get('contact_refusal')),None)
    clock=(align(lanes,gap_replay(result),monotonic_diagnostic=monotonic_trace)
           if refusal and refusal['kind']=='monotonic_receipt' else None)
    windows=accepted_windows(lanes,task,include_dds=not monotonic_trace) if row['physical_success'] else None
    return clock['first_observed_gap'] if clock else 'receipt_gap_not_reproduced',clock,windows


def capture_task(out,argv,snapshot,runtime,plugin,plugin_sha,tag,stop,worker_profile,*,pad_qualification=False,
                 sdk_monitor=None,monotonic_trace=False):
    out.mkdir(parents=True,exist_ok=True)
    trace=out/'sdk-steps.csv'
    terminal=TerminalLog(out/'python/trial_001.log') if sdk_monitor is not None else None
    armed=raster=None
    last_query=0.

    def observe_startup():
        nonlocal armed,last_query,raster
        requested=stop()
        if requested:return requested
        now=time.monotonic()
        if (armed and raster and sdk_monitor is None) or now-last_query<.5:return None
        last_query=now
        if armed and raster:
            if terminal.observe() is not None:return None
            try:state=Path(f'/proc/{armed["sdk"]["pid"]}/stat').read_text().rsplit(')',1)[1].split()[0]
            except (FileNotFoundError,ProcessLookupError):return None
            if state not in ('Z','X'):sdk_monitor.observe(armed['sdk'])
            return None
        selected=sdk_environment(tag)
        if selected is None:return None
        ident,partition=selected
        if armed is None:
            environment=dict(os.environ,GZ_PARTITION=partition)
            services=subprocess.run(['gz','service','-l'],env=environment,capture_output=True,text=True,timeout=5)
            if services.returncode or SERVICE not in services.stdout.splitlines():return None
            if sdk_environment(tag)!=selected or file_hash(plugin)!=plugin_sha:
                raise ValueError('owned SDK or diagnostic plugin changed before registration')
            attach(plugin,trace,environment)
            armed=dict(sdk=ident,partition=partition,registered_by_service=True)
            atomic(out/'sdk-registration.json',armed)
            print('Witness registered on owned SDK pid '+str(ident['pid']),flush=True)
        if raster is None:
            if ident!=armed['sdk']:raise ValueError('SDK changed after registration')
            workers=renderer_workers(ident['pid'])
            if not workers:return None
            raw=(Path('/proc')/str(ident['pid'])/'environ').read_bytes().split(b'\0')
            setting=[v.decode() for v in raw if v.startswith(b'LP_NUM_THREADS=')]
            if worker_profile=='llvmpipe_workers_8':
                if setting!=['LP_NUM_THREADS=8'] or set(workers)!={f'llvmpipe-{n}' for n in range(8)}:
                    raise ValueError('actual SDK did not use the isolated eight-worker prefix')
            elif setting or len(workers)<=8:
                raise ValueError('expected unrestricted llvmpipe control')
            for process in owned_processes(tag):
                if process['pid']==ident['pid']:continue
                try:environ=(Path('/proc')/str(process['pid'])/'environ').read_bytes().split(b'\0')
                except (FileNotFoundError,ProcessLookupError):continue
                if any(value.startswith(b'LP_NUM_THREADS=') for value in environ):
                    raise ValueError('SDK raster setting leaked to a different process')
            raster=dict(worker_profile=worker_profile,actual_names=workers,sdk=ident,environment=setting)
            if sdk_monitor is not None:sdk_monitor.observe(ident)
            atomic(out/'raster-workers.json',raster)
        return None

    receipt=collect_once(out,'python',argv,tag,observe_startup)
    if not armed or not raster or file_hash(plugin)!=plugin_sha:
        raise ValueError('did not verify owned SDK, worker setting and unchanged observer')
    lanes,summary=load(trace,armed['sdk']['pid'],monotonic_diagnostic=monotonic_trace)
    scope=dict(fixed_pad_diagnostic=True,pad_qualification=True) if pad_qualification else {}
    row,start=replay(out/'python','python',bounded.QUINTIC_RELEASE,runtime,snapshot,receipt,
                     worker_profile=worker_profile,**scope)
    result=read(out/'python/result.json')
    observed=(((result.get('selected_sensor_runtime') or {}).get('observed_sdk') or {}).get('identity') or {})
    if any(observed.get(k)!=armed['sdk'][k] for k in ('pid','start_ticks')):
        row['integrity_errors'].append('witness and controller capture lack matching SDK identity evidence')
    conclusion,clock_comparison,windows=assess_task_timing(lanes,result,row,monotonic_trace=monotonic_trace)
    case=dict(conclusion=conclusion,comparison=clock_comparison,task=row,worker_profile=worker_profile,
        observed_llvmpipe_workers=len(raster['actual_names']),accepted=windows,raw_trace=summary,
        trace_sha256=file_hash(trace),formal_slots=0)
    if sdk_monitor is not None and conclusion!=MISSING_TERMINAL:
        case['sdk_affinity']=sdk_monitor.finish(result['pipeline_result'],terminal.observe())
    atomic(out/'diagnostic.json',case)
    print(worker_profile+': '+conclusion+'; physical task '+str(row['physical_success']),flush=True)
    return case,start,lanes if monotonic_trace else lanes['world_step']


def common_horizon(streams):
    # Compare equal simulated exposure, excluding the first ten simulated seconds.
    lo=max(10_000_000_000,*(min(stream) for stream in streams))
    hi=min(max(stream) for stream in streams)
    if hi-lo<5_000_000_000:
        raise ValueError('paired executions did not share enough post-startup simulation time')
    counts=[]
    for stream in streams:
        rows=[entry for stamp,entry in stream.items() if lo<=stamp<=hi]
        gaps=sorted(b[1]-a[1] for a,b in zip(rows,rows[1:]))
        if not gaps:raise ValueError('empty common SDK time interval')
        counts.append(dict(intervals=len(gaps),over_50ms=sum(g>50_000_000 for g in gaps),
            p99_ms=gaps[(len(gaps)-1)*99//100]/1e6,max_ms=gaps[-1]/1e6))
    return dict(begin_sim_ns=lo,end_sim_ns=hi,profiles=counts)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller-clock-profile',type=Path,required=True)
    p.add_argument('--plugin',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--worker-comparison',action='store_true',
                   help='one stock and one fixed eight-worker pick, from the same snapshot')
    a=p.parse_args()
    out=a.output_dir.resolve();plugin=a.plugin.resolve(strict=True)
    root=ROOT/'artifacts/runs'
    if not out.is_relative_to(root) or not plugin.is_relative_to(root) or plugin.name!='libpanda_step_witness.so':
        raise ValueError('use a fresh private run and a separate witness build')
    runtime=runtime_identity(a.controller_clock_profile)
    if runtime['dirty']:raise ValueError('commit the diagnostic source first')
    if any(key in os.environ for key in RENDER_VARS):
        raise ValueError('clear inherited render overrides before declaring the comparison')
    source=out/'source'
    source_argv=[sys.executable,'scripts/capture_controlled_rgbd_snapshot.py','--output-dir',str(source),
                 '--regression-scene',SCENE,'--sensor-implementation','serialized','--sensor-binding','absolute_sdf']
    modes=('stock','llvmpipe_workers_8') if a.worker_comparison else ('stock',)
    dirs=[out/mode if a.worker_comparison else out for mode in modes]
    jobs=[command(location/'python',source/'snapshot.json',runtime,mode) for mode,location in zip(modes,dirs)]
    plan=dict(policy='negative_y_owned_worker_comparison_v1' if a.worker_comparison else 'single_negative_y_native_clock_witness_v1',
        scene=SCENE,runtime=runtime,plugin_path=str(plugin),plugin_sha256=file_hash(plugin),
        source=source_argv,task_commands=dict(zip(modes,jobs)),
        formal_slots=0,retries=0,safety_limits_unchanged=True)
    out.mkdir(parents=True,exist_ok=False)
    atomic(out/'plan.json',plan)
    tag=digest(plan)
    with ownership_scope(visibility_proof(None)),PauseSignals() as signals:
        def stop():
            if signals.mode:return dict(mode='cancel',reason=signals.reason)
        source_receipt=collect_once(out,'source',source_argv,tag,stop)
        if source_receipt['return_code'] or read(source/'result.json')['final_state']!='SUCCESS':
            raise ValueError('source acquisition failed; no task dispatched')
        verify_source(read(source/'source_manifest.json'),read(source/'experiment_config.json'),runtime['source_commit'])
        snapshot=load_snapshot(source/'snapshot.json')

        results=[capture_task(location,argv,snapshot,runtime,plugin,plan['plugin_sha256'],tag,stop,mode)
                 for mode,location,argv in zip(modes,dirs,jobs)]
    errors=[e for row,_,_ in results for e in row['task']['integrity_errors']]
    if a.worker_comparison:
        from panda_manipulation.start_scene_admission import paired_admission_errors
        errors+=paired_admission_errors(results[0][1],results[1][1])
        comparison=common_horizon([stream for _,_,stream in results])
        atomic(out/'paired-diagnostic.json',dict(cases=[row for row,_,_ in results],snapshot_id=snapshot['snapshot_id'],
            comparison=comparison,integrity_errors=errors,formal_slots=0))
        print(comparison,flush=True)
    return int(bool(errors))


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(2)
