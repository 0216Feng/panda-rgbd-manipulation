#!/usr/bin/env python3
"""Compare actual SDK renderers without starting a controller or altering the world."""
import argparse
from collections import Counter
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import uuid

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/panda_manipulation')]
from diagnostics.gazebo_step_witness.report import load
from diagnostics.gazebo_step_witness.smoke import SDK,SERVICE,attach,request
from panda_manipulation.sensor_runtime import SENSOR_LIBRARY_PATTERN,prepare_capture_sensor,verify_selected_sensor

WORLD=ROOT/'src/panda_manipulation/worlds/panda_table.sdf'
MODES={
    'stock':{},
    'd3d12_nvidia':{'GALLIUM_DRIVER':'d3d12','MESA_D3D12_DEFAULT_ADAPTER_NAME':'NVIDIA'},
    'llvmpipe_workers_8':{'LP_NUM_THREADS':'8'},
}
COMPARISONS={'adapter':('stock','d3d12_nvidia'),'workers':('stock','llvmpipe_workers_8')}
RENDER_VARS=('GALLIUM_DRIVER','MESA_D3D12_DEFAULT_ADAPTER_NAME','MESA_LOADER_DRIVER_OVERRIDE',
             'LIBGL_ALWAYS_SOFTWARE','LIBGL_ALWAYS_INDIRECT','LP_NUM_THREADS')
TOPICS=('/camera/image_raw','/depth_camera/points')


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def renderer(text):
    matches=re.findall(r'GL_RENDERER\s*=\s*([^\r\n]+)',text)
    if not matches or len(set(matches))!=1:raise ValueError('one effective Ogre renderer is required')
    return matches[0].strip()


def camera_rates(text):
    return [float(v) for v in re.findall(r'^average rate:\s+([0-9]+(?:\.[0-9]+)?)\s*$',text,re.MULTILINE)
            if float(v)>0.]


def renderer_workers(pid):
    names=[]
    for entry in Path(f'/proc/{pid}/task').iterdir():
        try:name=(entry/'comm').read_text().strip()
        except FileNotFoundError:continue
        if re.fullmatch(r'llvmpipe-\d+',name):names.append(name)
    return dict(sorted(Counter(names).items()))


def stop_children(children):
    for child in children:
        if child.poll() is None:
            os.killpg(child.pid,signal.SIGTERM)
        try:child.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid,signal.SIGKILL)
            child.wait(timeout=4)


def sample_trace(path,pid):
    lanes,info=load(path,pid)
    steps=list(lanes['world_step'].items())
    cutoff=steps[0][0]+1_000_000_000
    intervals=[b[1][1]-a[1][1] for a,b in zip(steps,steps[1:]) if a[0]>=cutoff]
    if len(intervals)<2000:raise ValueError('insufficient post-warmup simulation steps')
    intervals.sort()
    return dict(info,after_first_sim_second=len(intervals),
                step_max_ms=intervals[-1]/1e6,step_p99_ms=intervals[(len(intervals)-1)*99//100]/1e6,
                steps_over_50ms=sum(v>50_000_000 for v in intervals))


def run_case(out,plugin,mode,world,sensor):
    out.mkdir(exist_ok=False)
    trace=out/'native.csv'
    result=dict(mode=mode,scope='render fixture, zero manipulation',settings=MODES[mode],errors=[])
    streams=[]
    with TemporaryDirectory(prefix='panda-render-probe-',dir='/tmp') as home:
        env={k:v for k,v in os.environ.items() if k not in RENDER_VARS}
        env.update(MODES[mode],HOME=home,GZ_PARTITION='panda_render_'+uuid.uuid4().hex,
                   ROS_DOMAIN_ID=str(100+uuid.uuid4().int%100))
        with (out/'sdk.log').open('x') as log:
            sdk=subprocess.Popen([str(SDK),'--ros-args','-p','world_sdf_file:='+str(world)],
                    env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                for i,topic in enumerate(TOPICS):
                    f=(out/f'camera-{i}.log').open('x')
                    streams.append((subprocess.Popen(['gz','topic','-f','-t',topic],env=env,
                        stdout=f,stderr=subprocess.STDOUT,start_new_session=True),f))
                end=time.monotonic()+20
                trace_log=Path(home)/'.gz/rendering/ogre2.log'
                while time.monotonic()<end:
                    if sdk.poll() is not None:raise ValueError('SDK exited during render initialization')
                    listed=subprocess.run(['gz','service','-l'],env=env,capture_output=True,text=True,timeout=4)
                    if (listed.returncode==0 and SERVICE in listed.stdout.splitlines() and trace_log.is_file()
                            and 'GL_RENDERER' in trace_log.read_text(errors='replace')):break
                else:raise ValueError('owned GPU/context did not initialize')
                result['renderer']=renderer(trace_log.read_text(errors='replace'))
                if mode=='d3d12_nvidia' and not ('D3D12' in result['renderer'] and 'NVIDIA' in result['renderer']):
                    raise ValueError('explicit GPU selection did not produce NVIDIA D3D12')
                if 'llvmpipe' in result['renderer']:
                    result['worker_names']=renderer_workers(sdk.pid)
                if mode=='llvmpipe_workers_8' and set(result.get('worker_names', {}))!={f'llvmpipe-{i}' for i in range(8)}:
                    raise ValueError('actual SDK raster worker indices do not match the fixed eight-worker profile')
                paths=set()
                for line in Path(f'/proc/{sdk.pid}/maps').read_text().splitlines():
                    fields=line.split(None,5)
                    if len(fields)==6 and SENSOR_LIBRARY_PATTERN.fullmatch(Path(fields[5].removesuffix(' (deleted)')).name):
                        if fields[5].endswith(' (deleted)'):raise ValueError('SDK mapped a deleted sensor library')
                        paths.add(Path(fields[5]).resolve(strict=True))
                result['loaded_sensor']=verify_selected_sensor(paths,sensor['selected_sensor'])
                attach(plugin,trace,env)
                deadline=time.monotonic()+12
                while sdk.poll() is None and time.monotonic()<deadline:time.sleep(.1)
                if sdk.poll() is not None or not trace.is_file() or trace.stat().st_size!=0:
                    raise ValueError('native witness missing, not live or wrote during physics')
                request('/server_control','ServerControl','stop: true',env)
                code=sdk.wait(timeout=15)
                if code:raise ValueError('fixture shutdown not clean: '+str(code))
                result['steps']=sample_trace(trace,sdk.pid)
                result['strict_exit']=True
            except (OSError,ValueError,subprocess.SubprocessError) as error:
                result['errors'].append(str(error))
            finally:
                stop_children([p for p,_ in streams]+[sdk])
                result['sdk_exit_code']=sdk.returncode
                for _,f in streams:f.close()
                trace_log=Path(home)/'.gz/rendering/ogre2.log'
                if trace_log.is_file():(out/'ogre2.log').write_bytes(trace_log.read_bytes())
        result['camera_rate_samples']={
            topic: camera_rates((out/f'camera-{i}.log').read_text(errors='replace'))
            for i,topic in enumerate(TOPICS)}
        if not all(result['camera_rate_samples'].values()):
            result['errors'].append('camera frequency receipts missing')
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plugin',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--comparison',choices=COMPARISONS,default='adapter')
    a=p.parse_args();out=a.output_dir.resolve();plugin=a.plugin.resolve(strict=True)
    root=ROOT/'artifacts/runs'
    if not out.is_relative_to(root) or not plugin.is_relative_to(root) or plugin.name!='libpanda_step_witness.so':
        raise ValueError('use a private run and pinned witness file')
    out.mkdir(parents=True,exist_ok=False)
    world,world_binding,_,sensor=prepare_capture_sensor(ROOT,WORLD.read_bytes(),'serialized','absolute_sdf')
    materialized=out/'world.sdf'
    materialized.write_bytes(world)
    plan=dict(policy='owned_sdk_render_adapter_probe_v1',source_world=str(WORLD),base_world_sha256=digest(WORLD),
              world_sha256=digest(materialized),world_binding=world_binding,sensor_runtime=sensor,
              plugin_sha256=digest(plugin),sdk_sha256=digest(SDK),
              modes={name:MODES[name] for name in COMPARISONS[a.comparison]},formal_slots=0)
    (out/'plan.json').write_text(json.dumps(plan,indent=2)+'\n')
    rows=[]
    for mode in plan['modes']:
        row=run_case(out/mode,plugin,mode,materialized,sensor)
        rows.append(row)
        print(json.dumps(row),flush=True)
    if (digest(WORLD)!=plan['base_world_sha256'] or digest(materialized)!=plan['world_sha256']
            or digest(plugin)!=plan['plugin_sha256'] or digest(SDK)!=plan['sdk_sha256']):
        raise ValueError('probe world or plugin changed')
    (out/'result.json').write_text(json.dumps(dict(cases=rows,formal_slots=0),indent=2)+'\n')
    return int(any(row['errors'] for row in rows))


if __name__=='__main__':raise SystemExit(main())
