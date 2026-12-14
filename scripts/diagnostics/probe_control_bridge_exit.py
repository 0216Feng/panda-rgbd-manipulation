#!/usr/bin/env python3
"""Observe one owned, non-motion control bridge exit under GDB."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/panda_manipulation')]

from diagnostics.gazebo_step_witness.smoke import SDK, request
from panda_manipulation.resumable_experiment import atomic, read
from panda_manipulation.rgbd_bridge_partition import partition
from run_gazebo_physics_benchmark import isolated_trial_environment

POLICY = 'no_robot_control_bridge_exit_witness_v1'
BRIDGE = Path('/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge')
SEGV_STACK = ('python gdb.events.stop.connect(lambda e: gdb.execute("thread apply all bt") '
              'if isinstance(e, gdb.SignalEvent) and e.stop_signal == "SIGSEGV" else None)')


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def child_identity(parent, candidate, exe, partition_value):
    """GDB can put its inferior in a different process group, but not another session."""
    proc = Path('/proc') / str(candidate)
    stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    if (stat[0] not in ('Z','X') and int(stat[1]) == parent and int(stat[3]) == parent
            and (proc / 'exe').resolve(strict=True) == exe.resolve()
            and os.fsencode('GZ_PARTITION=' + partition_value) in (proc / 'environ').read_bytes().split(b'\0')):
        return dict(pid=candidate, parent=parent, session=int(stat[3]), group=int(stat[2]), start_ticks=int(stat[19]))


def find_inferior(debugger, partition_value):
    tasks = Path(f'/proc/{debugger.pid}/task')
    pids = {int(pid) for thread in tasks.iterdir() for pid in (thread / 'children').read_text().split()}
    choices = []
    for pid in pids:
        try:
            identity = child_identity(debugger.pid, pid, BRIDGE, partition_value)
        except (FileNotFoundError, ProcessLookupError):
            continue
        if identity is not None:
            choices.append(identity)
    if len(choices) != 1:
        raise ValueError('one live owned bridge inferior required')
    return choices[0]


def stop_owned(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGTERM)
        try:
            child.wait(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait(timeout=6)


def main():
    import yaml
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Pose
    from ros_gz_interfaces.msg import Contacts
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import qos_profile_sensor_data

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    private = ROOT / 'artifacts/runs'
    ref, out = args.reference.resolve(strict=True), args.output_dir.resolve()
    if not ref.is_relative_to(private) or out.parent != private or out.exists():
        parser.error('use a sealed private capture and a new private output')
    old, config = read(ref / 'result.json'), read(ref / 'experiment_config.json')
    world = ref / 'world.sdf'
    if (old['physical_row']['final_state'] != 'SUCCESS'
            or old['strict_shutdown_verified'] is not False or digest(world) != config['world_sha256']):
        raise ValueError('reference does not bind a physically complete task with a failing teardown')
    for line in (ref / 'trial_001.log').read_text().splitlines():
        if 'process has died' in line and 'exit code -11' in line and '-r __node:=gazebo_bridge ' in line:
            break
    else:
        raise ValueError('reference lacks the installed control-bridge SIGSEGV')
    installed = Path(get_package_share_directory('panda_manipulation')) / 'config/gazebo_bridge.yaml'
    control, _, proof = partition(installed.read_bytes())
    if proof != config['rgbd_bridge_partition'] or shutil.which('gdb') is None:
        raise ValueError('installed bridge partition or GDB preflight differs')
    out.mkdir()
    (out / 'control.yaml').write_text(yaml.safe_dump(control, sort_keys=False))
    env = isolated_trial_environment(1)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for key in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        env.pop(key,None)
    for key in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION'):
        os.environ[key] = env[key]
    plan = dict(policy=POLICY, scope='non-motion fixture, debugger changes timing', formal_slots=0,
                reference_sha256=digest(ref / 'result.json'), raw_log_sha256=digest(ref / 'trial_001.log'),
                bridge_sha256=digest(BRIDGE), sdk_sha256=digest(SDK), world_sha256=digest(world),
                control_sha256=digest(out / 'control.yaml'), retained_routes=proof, maximum_attempts=1)
    atomic(out / 'plan.json', plan)
    children = []
    debugger = inferior = None
    rclpy.init()
    node = rclpy.create_node('private_control_bridge_exit_observer')
    counts = {name: 0 for name in ('clock','pose','contact')}
    def count(name):
        def observed(_message):
            counts[name] += 1
        return observed
    for name, topic, msg in (('clock','/clock',Clock),('pose','/gazebo/target_pose',Pose),
                             ('contact','/gazebo/target_cube/contacts',Contacts)):
        node.create_subscription(msg, topic, count(name), qos_profile_sensor_data)
    try:
        with (out/'sdk.log').open('x') as native, (out/'gdb.log').open('x') as debug:
            sdk = subprocess.Popen([str(SDK),'--ros-args','-p',f'world_sdf_file:={world}'],
                stdout=native,stderr=subprocess.STDOUT,start_new_session=True,env=env)
            children.append(sdk)
            debugger = subprocess.Popen(['gdb','-nx','-batch','--return-child-result',
                '-ex','set debuginfod enabled off','-ex','set pagination off',
                '-ex','set startup-with-shell off',
                '-ex','handle SIGINT nostop noprint pass','-ex',SEGV_STACK,'-ex','run',
                '--args',str(BRIDGE),'--ros-args','-r','__node:=gazebo_bridge','-p',f'config_file:={out/"control.yaml"}'],
                stdout=debug,stderr=subprocess.STDOUT,start_new_session=True,env=env)
            children.append(debugger)
            deadline = time.monotonic()+28
            while time.monotonic()<deadline and sdk.poll() is None and debugger.poll() is None:
                rclpy.spin_once(node, timeout_sec=.05)
                if min(counts.values())>=5:
                    break
            if min(counts.values())<5:
                raise ValueError('clock, object pose and contact traffic not proved before teardown')
            inferior = find_inferior(debugger,env['GZ_PARTITION'])
            atomic(out/'inferior.json',inferior)
            request('/server_control','ServerControl','stop: true',env)
            if sdk.wait(timeout=15)!=0:
                raise ValueError('original SDK Stop did not exit cleanly')
            if debugger.poll() is None:
                if child_identity(debugger.pid,inferior['pid'],BRIDGE,env['GZ_PARTITION']) != inferior:
                    raise ValueError('bridge ownership changed before SIGINT')
                os.kill(inferior['pid'],signal.SIGINT)
            code = debugger.wait(timeout=20)
        trace = (out/'gdb.log').read_text(errors='replace')
        verdict = ('sigsegv_observed_in_fixture' if 'received signal SIGSEGV' in trace else
                   'not_reproduced_in_non_motion_fixture' if code==0 else 'fixture_exit_unproven')
        atomic(out/'result.json',dict(policy=POLICY,conclusion=verdict,bridge_debugger_exit_code=code,
               live_messages=counts,sdk_clean_exit=True,gdb_log_sha256=digest(out/'gdb.log'),formal_slots=0))
        print(verdict,counts,code)
        return int(verdict=='fixture_exit_unproven')
    finally:
        if debugger is not None and debugger.poll() is None:
            try:
                current = find_inferior(debugger,env['GZ_PARTITION'])
                if inferior is None or current == inferior:
                    os.kill(current['pid'],signal.SIGTERM)
            except (FileNotFoundError,ProcessLookupError,ValueError):
                pass
        for child in reversed(children):
            stop_owned(child)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
