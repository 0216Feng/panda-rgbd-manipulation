#!/usr/bin/env python3
"""One isolated A/B/A test of depth subscription demand; no robot or controller commands."""
import argparse
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]

from diagnostics.gazebo_step_witness.report import load
from diagnostics.gazebo_step_witness.smoke import SDK,SERVICE,attach,request
from diagnostics.run_render_adapter_probe import RENDER_VARS,TOPICS,camera_rates,digest,renderer,renderer_workers,stop_children
from panda_manipulation.resumable_experiment import atomic,read
from panda_manipulation.sensor_runtime import SENSOR_LIBRARY_PATTERN,runtime_file_errors,verify_selected_sensor


PHASES=('rgbd_before','rgb_only','rgbd_after')
PHASE_S=42.
WARMUP_NS=5_000_000_000
STEP_NS=1_000_000
LIMIT_NS=50_000_000
MIN_EXPOSURE=20_000


def phase_summary(lanes,marks):
    if [m['phase'] for m in marks]!=list(PHASES) or not all(
            m['end_ns']-m['start_ns']>=WARMUP_NS for m in marks) or any(
                a['end_ns']>b['start_ns'] for a,b in zip(marks,marks[1:])):
        raise ValueError('nonoverlapping render-demand phases required')
    step=list(lanes['world_step'].items());contact=lanes['gazebo_contact_receipt']
    segments=[]
    for mark in marks:
        lower=mark['start_ns']+WARMUP_NS;upper=mark['end_ns']
        rows=[(a,b,y[1]-x[1]) for ((a,x),(b,y)) in zip(step,step[1:])
              if lower<=x[1]<y[1]<=upper]
        segments.append(rows)
    count=min(map(len,segments))
    if count<MIN_EXPOSURE:raise ValueError('insufficient matched simulation exposure')
    scored=[]
    for mark,rows in zip(marks,segments,strict=True):
        longest=0;depth_boundary=0;common=0;gaps=[]
        for a,b,gap in rows[:count]:
            if b-a!=STEP_NS or a not in contact or b not in contact or contact[b][0]!=contact[a][0]+1:
                raise ValueError('world/contact evidence not aligned on exact physics steps')
            gaps.append(gap)
            if gap>LIMIT_NS and contact[b][1]-contact[a][1]>LIMIT_NS:
                common+=1
                if b//STEP_NS%100 in (1,2,3,4,5):depth_boundary+=1
            longest=max(longest,gap)
        ordered=sorted(gaps)
        scored.append(dict(phase=mark['phase'],intervals=count,steps_over_50ms=sum(g>LIMIT_NS for g in gaps),
            coincident_contact_gaps=common,coincident_depth_period_gaps=depth_boundary,
            maximum_step_ms=longest/1e6,p99_step_ms=ordered[(len(gaps)-1)*99//100]/1e6))
    a,b,c=[r['coincident_contact_gaps'] for r in scored]
    if min(a,c)<5:conclusion='inconclusive_insufficient_baseline_events'
    elif 2*b<=min(a,c):conclusion='depth_demand_associated_with_more_stalls_in_this_fixture'
    else:conclusion='preregistered_depth_demand_reduction_not_observed'
    return dict(matched_steps_per_phase=count,phases=scored,conclusion=conclusion)


def loaded_sensor(pid,selection):
    paths=set()
    for line in Path(f'/proc/{pid}/maps').read_text().splitlines():
        fields=line.split(None,5)
        if len(fields)!=6:continue
        p=Path(fields[-1].removesuffix(' (deleted)'))
        if SENSOR_LIBRARY_PATTERN.fullmatch(p.name):
            if fields[-1].endswith(' (deleted)'):raise ValueError('deleted sensor mapping')
            paths.add(p.resolve(strict=True))
    return verify_selected_sensor(paths,selection)


def run(out,world,plugin,runtime):
    trace=out/'native.csv';children=[];marks=[]
    with TemporaryDirectory(prefix='panda-render-demand-',dir='/tmp') as home, ExitStack() as files:
        env={k:v for k,v in os.environ.items() if k not in RENDER_VARS}
        env.update(LP_NUM_THREADS='8',HOME=home,GZ_PARTITION='panda_render_demand_'+uuid.uuid4().hex,
                   ROS_DOMAIN_ID=str(100+uuid.uuid4().int%100),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')

        def spawn(argv,name):
            log=files.enter_context((out/name).open('x'))
            p=subprocess.Popen(argv,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            children.append(p)
            return p

        def watch(seconds,*expected):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                if any(p.poll() is not None for p in expected):raise ValueError('owned SDK or active camera receiver exited')
                time.sleep(.1)

        sdk=spawn([str(SDK),'--ros-args','-p','world_sdf_file:='+str(world)],'sdk.log')
        ogre=Path(home)/'.gz/rendering/ogre2.log'
        try:
            rgb=spawn(['gz','topic','-f','-t',TOPICS[0]],'rgb-all.log')
            depth=spawn(['gz','topic','-f','-t',TOPICS[1]],'depth-before.log')
            deadline=time.monotonic()+25
            while time.monotonic()<deadline:
                watch(.05,sdk,rgb,depth)
                seen=subprocess.run(['gz','service','-l'],env=env,capture_output=True,text=True,timeout=4)
                if seen.returncode==0 and SERVICE in seen.stdout.splitlines() and ogre.is_file() and 'GL_RENDERER' in ogre.read_text(errors='replace'):break
            else:raise ValueError('owned Gazebo renderer or witness service did not initialize')
            actual_renderer=renderer(ogre.read_text(errors='replace'))
            workers=renderer_workers(sdk.pid)
            if 'llvmpipe' not in actual_renderer or workers!={f'llvmpipe-{i}':1 for i in range(8)}:
                raise ValueError('could not verify the unchanged eight-worker software renderer')
            selected=loaded_sensor(sdk.pid,runtime['selected_sensor'])
            attach(plugin,trace,env)
            for phase in PHASES:
                if phase=='rgb_only':
                    stop_children([depth])
                    if depth.poll() is None:raise ValueError('depth demand still active')
                elif phase=='rgbd_after':depth=spawn(['gz','topic','-f','-t',TOPICS[1]],'depth-after.log')
                start=time.monotonic_ns()
                watch(PHASE_S,sdk,rgb,*([depth] if phase!='rgb_only' else []))
                marks.append(dict(phase=phase,start_ns=start,end_ns=time.monotonic_ns(),
                    rgb_receiver_pid=rgb.pid,depth_receiver_pid=None if phase=='rgb_only' else depth.pid))
                print('Finished '+phase+' exposure',flush=True)
            atomic(out/'phases.json',marks)
            if not trace.is_file() or trace.stat().st_size!=0:raise ValueError('witness missing or wrote during physics')
            request('/server_control','ServerControl','stop: true',env)
            if sdk.wait(timeout=15)!=0:raise ValueError('owned SDK did not exit cleanly')
        finally:
            stop_children(reversed(children))
            if ogre.is_file():(out/'ogre2.log').write_bytes(ogre.read_bytes())
    if 'PANDA_STEP_WITNESS finalized=1' not in (out/'sdk.log').read_text():raise ValueError('witness did not close')
    lanes,trace_summary=load(trace,sdk.pid,monotonic_diagnostic=True)
    subscriptions={name:camera_rates((out/name).read_text()) for name in ('rgb-all.log','depth-before.log','depth-after.log')}
    if not all(subscriptions.values()):raise ValueError('both full-demand phases must actually deliver the required streams')
    return dict(phase_summary(lanes,marks),trace=trace_summary,renderer=actual_renderer,workers=workers,
        sensor=selected,delivery_rate_samples=subscriptions,clean_exit=True,formal_slots=0,commands_sent=0,
        scope='no robot; tests subscriber demand and downstream work together, not renderer causality or release reliability')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference',type=Path,required=True);p.add_argument('--plugin',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    a=p.parse_args();root=ROOT/'artifacts/runs'
    ref=a.reference.resolve();plugin=a.plugin.resolve(strict=True);out=a.output_dir.resolve()
    if out.exists() or out==root or not all(x.is_relative_to(root) for x in (ref,plugin,out)) or plugin.name!='libpanda_step_witness.so':
        raise ValueError('use the private failed-candidate witness and a fresh private output')
    previous=read(ref/'plan.json')
    if previous['policy']!='single_pad_contact_clock_witness_v1' or previous['plugin_sha256']!=digest(plugin):
        raise ValueError('require the matching previously built passive witness')
    runtime=previous['runtime']['selected_sensor_runtime']
    if runtime_file_errors(runtime) or runtime['sdk_sha256']!=digest(SDK):raise ValueError('pinned SDK or sensor implementation changed')
    world=ref/'probe/python/world.sdf';snapshot=read(ref/'source/snapshot.json')
    if digest(world)!=snapshot['body']['world_sha256']:raise ValueError('prior witness world changed')
    out.mkdir(parents=True,exist_ok=False)
    plan=dict(policy='same_sdk_depth_demand_aba_v1',reference_sha256=digest(ref/'plan.json'),world_sha256=digest(world),
              plugin_sha256=digest(plugin),runtime=runtime,phases=list(PHASES),wall_seconds_per_phase=PHASE_S,
              workers=8,commands_sent=0,formal_slots=0)
    atomic(out/'plan.json',plan)
    with (root/'normal_release_family.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        result=run(out,world,plugin,runtime)
    if (digest(world)!=plan['world_sha256'] or digest(plugin)!=plan['plugin_sha256'] or runtime_file_errors(runtime)):
        raise ValueError('world, witness or runtime changed while observing')
    atomic(out/'result.json',result)
    print(json.dumps(result,indent=2))
    return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError,subprocess.SubprocessError) as error:
        print('REFUSED:',error,file=sys.stderr);raise SystemExit(2)
