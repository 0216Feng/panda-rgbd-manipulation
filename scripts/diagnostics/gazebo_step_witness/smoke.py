"""Load the observer once into an owned contact-only Gazebo SDK fixture."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

if __package__:
    from .report import load
else:
    from report import load

ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
SDK=Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver')
SERVICE='/world/panda_table/entity/system/add'


def request(service,input_type,payload,environment):
    result=subprocess.run(['gz','service','-s',service,'--reqtype','gz.msgs.'+input_type,
        '--reptype','gz.msgs.Boolean','--timeout','3000','--req',payload],
        env=environment,capture_output=True,text=True,timeout=5)
    if result.returncode or result.stdout.strip()!='data: true':
        raise ValueError('owned service request was not acknowledged: '+service)


def attach(plugin,trace,environment):
    setting=ET.Element('output');setting.text=str(trace)
    body='plugins: { filename: %s name: "panda_gazebo_diagnostics::StepWitness" innerxml: %s }' % (
        json.dumps(str(plugin)),json.dumps(ET.tostring(setting,encoding='unicode')))
    request(SERVICE,'EntityPlugin_V',body,environment)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plugin',type=Path,required=True);p.add_argument('--output-dir',type=Path,required=True)
    args=p.parse_args()
    root=ROOT/'artifacts/runs'
    plug=args.plugin.resolve(strict=True);out=args.output_dir.resolve()
    if (not out.is_relative_to(root) or not plug.is_relative_to(root)
            or plug.name!='libpanda_step_witness.so'):
        raise ValueError('use a private observer build and output directory')
    out.mkdir(parents=True,exist_ok=False)
    trace=out/'trace.csv'
    env=dict(os.environ,GZ_PARTITION='panda_step_fixture_'+uuid.uuid4().hex,
             ROS_DOMAIN_ID=str(100+uuid.uuid4().int%100))
    with (out/'sdk.log').open('x') as log:
        sdk=subprocess.Popen([str(SDK),'--ros-args','-p','world_sdf_file:='+str(HERE/'fixture.sdf')],
                             env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            end=time.monotonic()+20
            while time.monotonic()<end:
                if sdk.poll() is not None:raise ValueError('SDK exited before observer load')
                services=subprocess.run(['gz','service','-l'],env=env,capture_output=True,text=True,timeout=4)
                if services.returncode==0 and SERVICE in services.stdout.splitlines():break
            else:raise ValueError('owned SDK did not advertise system registration')
            attach(plug,trace,env)
            end=time.monotonic()+5
            while not trace.exists() and sdk.poll() is None and time.monotonic()<end:time.sleep(.03)
            if not trace.is_file():raise ValueError('observer did not arm')
            time.sleep(1.0)
            if trace.stat().st_size:raise ValueError('observer wrote during active physics')
            request('/server_control','ServerControl','stop: true',env)
            if sdk.wait(timeout=15)!=0:raise ValueError('owned SDK did not exit cleanly')
        finally:
            if sdk.poll() is None:
                os.killpg(sdk.pid,signal.SIGTERM)
                try:sdk.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(sdk.pid,signal.SIGKILL)
                    sdk.wait(timeout=5)
    lanes,summary=load(trace,sdk.pid)
    common=len(set(lanes['world_step'])&lanes['gazebo_contact_receipt'].keys())
    if common<100 or 'PANDA_STEP_WITNESS finalized=1' not in (out/'sdk.log').read_text():
        raise ValueError('fixture did not capture enough exact matched Gazebo stamps and clean closure')
    print(json.dumps(dict(summary,exact_sim_time_matches=common,no_write_during_physics=True,
                          commands_sent_to_controllers=0,formal_slots=0),indent=2))


if __name__=='__main__':main()
