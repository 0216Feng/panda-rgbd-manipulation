"""Compare two cameras in a static world without any motion or action client."""
import argparse
import os
from pathlib import Path
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.controlled_target_snapshot import validate_snapshot
from panda_manipulation.sensor_runtime import read_owned_sdk_sensor

from audit_vertical import digest, read
from capture_controlled_rgbd_snapshot import source_initialization_complete, source_motion_errors
from compare_live_views import stamp
from run_gazebo_physics_benchmark import isolated_trial_environment
from side_rgbd_metric import SideMetric, derive_world


def run(capture, out):
    out = out.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a new runs directory')
    snapshot = read(capture/'snapshot.json')
    validate_snapshot(snapshot)
    result = read(capture/'result.json')
    source = capture/'world.sdf'
    if (not result['strict_shutdown_verified'] or result['final_state'] != 'SUCCESS'
            or snapshot['body']['world_sha256'] != digest(source)):
        raise ValueError('original capture was not admitted')
    prior = [snapshot['body']['selected_pose']['position'][k] for k in 'xyz']
    out.mkdir()
    mount = Path('src/panda_manipulation/urdf/panda_gz.urdf.xacro')
    derived, high = derive_world(source,out,mount,'elevated')
    world, top = derive_world(derived,out,mount,'near_top',filename='dual_camera_world.sdf',
                              receipt_name='near_top_binding.json',topic_root='/near_top_metric',
                              frame='near_top_metric_camera_frame')
    env = isolated_trial_environment(1)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for name in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):
        env.pop(name,None)
        os.environ.pop(name,None)
    os.environ.update({name:env[name] for name in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION')})
    rclpy.init()
    node = rclpy.create_node('static_camera_screen',parameter_overrides=[Parameter('use_sim_time',value=True)])
    live = {}
    node.create_subscription(PoseStamped,'/detected_object_pose',lambda m:live.update(pose=m),10)
    cameras = {'elevated':SideMetric(node,high), 'near_top':SideMetric(node,top)}
    cmd = ['ros2','launch','--noninteractive','panda_manipulation','capture_controlled_rgbd.launch.py',
           f'world:={world.resolve()}','observe_side_metric:=true','observe_near_top_metric:=true']
    atomic(out/'plan.json',dict(policy='static_side_depth_screen_v1',source=digest(source),world=digest(world),
        profile_bindings={'elevated':high,'near_top':top}, commands=False, qualification=False))
    path = out/'launch.log'
    errors = []
    health = {}
    process = None
    try:
        process = subprocess.Popen(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                   text=True,start_new_session=True)
        import threading
        def read_log():
            with path.open('x') as stream:
                for line in process.stdout:
                    stream.write(line)
                    stream.flush()
        reader = threading.Thread(target=read_log,daemon=True)
        reader.start()
        deadline = time.monotonic()+100.
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node,timeout_sec=.08)
            if (live.get('pose') is not None and all(c.latest is not None for c in cameras.values())
                    and path.exists() and source_initialization_complete(path.read_text())):
                break
        else:
            raise RuntimeError('static camera graph or streams not ready')
        from math import dist
        pose = live['pose']
        pos = [getattr(pose.pose.position,k) for k in 'xyz']
        if (pose.header.frame_id != 'panda_link0' or not 0 <= node.get_clock().now().nanoseconds-stamp(pose) <= 500000000
                or not dist(prior,pos) <= .002):
            raise ValueError('live RGB-D does not support the starting reference')
        atomic(out/'actual_sensor.json',read_owned_sdk_sensor(path,process.pid,env,result['sensor_runtime_before']))
        atomic(out/'reference.json',dict(position_m=pos, stamp_ns=stamp(pose),source='overhead_rgbd'))
        for key, camera in cameras.items():
            camera.capture(key,out,pos,inspect_uncropped=True)
    except (ValueError,RuntimeError,OSError,KeyError,TypeError) as error:
        errors.append(str(error))
    finally:
        if process:
            from run_mtc_gazebo_smoke import stop_gazebo_service, stop_owned_group
            from check_ros_graph_smoke import shutdown_report
            stop = stop_gazebo_service(env,path,process.pid)
            cleanup = stop_owned_group(process,15)
            reader.join(3.)
            text = path.read_text()
            health = shutdown_report(text,cleanup['graceful_launch_exit'])
            errors.extend(source_motion_errors(text))
            if (reader.is_alive() or cleanup['residual_owned_group'] or not stop['acknowledged']
                    or not stop['clean_exit_observed'] or not health['verified']):
                errors.append('strict static simulator shutdown did not pass')
            atomic(out/'cleanup.json',dict(cleanup=cleanup,gazebo_stop=stop,health=health))
        node.destroy_node()
        rclpy.try_shutdown()
    atomic(out/'result.json',dict(errors=errors, strict_shutdown=health.get('verified',False),
        commands=False, endpoint_visibility_verified=False, qualification=False))
    print(errors,flush=True)
    return int(bool(errors))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    raise SystemExit(run(args.capture,args.output))
