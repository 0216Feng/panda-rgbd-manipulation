"""Capture fresh stationary RGB, calibration and independent depth at fixed Y offsets."""
import argparse
from errno import ENODATA
from hashlib import sha256
from math import dist
import os
from pathlib import Path
import subprocess
import time
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from approach_rgbd_observation import Observations, stamp
from audit_overhead_reference import MOUNT, capture_row, digest, read
from capture_controlled_rgbd_snapshot import source_initialization_complete, source_motion_errors
from check_ros_graph_smoke import shutdown_report
from panda_manipulation.depth_obstacle_tracker import quaternion_rotation_matrix
from panda_manipulation.planning_world import collision_world_scene
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region, ray_plane_intersection
from panda_manipulation.sensor_runtime import read_owned_sdk_sensor
from run_gazebo_physics_benchmark import isolated_trial_environment
from run_mtc_gazebo_smoke import stop_gazebo_service, stop_owned_group


COHORTS = {
    'initial': {'negative': -.10, 'center': 0., 'positive': .10},
    'visibility_holdout': {'negative_outer': -.13, 'negative_inner': -.06,
                           'positive_inner': .06, 'positive_outer': .13},
}


def create_world(source, out, y):
    if y not in {position for cohort in COHORTS.values() for position in cohort.values()}:
        raise ValueError('target Y must be a predeclared sweep position')
    tree = ET.parse(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    pose, = tree.findall("./world/model[@name='target_cube']/pose")
    values = pose.text.split()
    values[1] = f'{y:.6f}'
    pose.text = ' '.join(values)
    with out.open('xb') as stream:
        tree.write(stream, encoding='utf-8')
    before, after = (collision_world_scene(path, MOUNT) for path in (source,out))
    target, = (box for box in before['boxes'] if box['id'] == 'target_cube')
    target['pose_xyz'][1] = y
    if before != after:
        raise ValueError('sweep changed another collision property')
    return target


def vector(obj, axes='xyz'):
    return [getattr(obj,k) for k in axes]


def translation_rotation(buffer, message):
    transform = buffer.lookup_transform('panda_link0', message.header.frame_id, Time()).transform
    return vector(transform.translation), quaternion_rotation_matrix(vector(transform.rotation,'xyzw'))


def write_png(path, image):
    ok, encoded = cv2.imencode('.png', image)
    if not ok:
        raise ValueError(f'cannot encode {path.name}')
    with path.open('xb') as stream:
        stream.write(encoded.tobytes())


class Capture:
    def __init__(self, node):
        self.node = node
        self.observations = Observations()
        self.rgb, self.depth = {}, {}
        self.calibration = self.truth = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,node)
        self.cv = CvBridge()
        for msg, topic, callback, qos in (
                (Image, '/camera/image_raw', lambda m: self.buffer(self.rgb,m), qos_profile_sensor_data),
                (PointCloud2, '/camera/depth/points', lambda m: self.buffer(self.depth,m), qos_profile_sensor_data),
                (CameraInfo, '/camera/camera_info', self.set_calibration, qos_profile_sensor_data),
                (Pose, '/gazebo/target_pose', self.set_truth, qos_profile_sensor_data),
                (PoseStamped, '/detected_object_pose', self.observations.pose, 10),
                (String, '/rgbd_target_detection', self.observations.diagnostic, 10)):
            node.create_subscription(msg,topic,callback,qos)

    @staticmethod
    def buffer(queue, message):
        queue[stamp(message)] = message
        if len(queue) > 32:
            queue.pop(min(queue))

    def set_calibration(self, message):
        self.calibration = message

    def set_truth(self, message):
        self.truth = message, time.monotonic()

    def sample(self, out, index, row, rgb, depth, base_world, nominal):
        lineage = row['detection']['input_lineage']
        info = self.calibration
        if info is None or self.truth is None:
            return None
        if (info.header.frame_id != rgb.header.frame_id or (info.width,info.height) != (rgb.width,rgb.height)
                or rgb.header.frame_id != lineage['rgb_frame'] or depth.header.frame_id != lineage['points_frame']):
            return None
        try:
            rgb_t, rgb_r = translation_rotation(self.tf,rgb)
            depth_t, depth_r = translation_rotation(self.tf,depth)
        except TransformException:
            return None
        if any(sha256(bytes(msg.data)).hexdigest() != lineage[key] for msg,key in
               ((rgb,'rgb_data_sha256'),(depth,'points_data_sha256'))):
            return None
        truth, received = self.truth
        truth_center = np.asarray(vector(truth.position)) - base_world
        q = vector(truth.orientation,'xyzw')
        if (time.monotonic()-received > .5 or dist(truth_center,nominal) > .002
                or np.linalg.norm(q[:3]) > .002 or abs(abs(q[3])-1.) > .002):
            return None
        rgb_array = self.cv.imgmsg_to_cv2(rgb,desired_encoding='bgr8')
        region, mask = largest_red_region(rgb_array)
        intrinsics = np.asarray(info.k).reshape((3,3))
        if region is None or not np.isfinite(intrinsics).all() or min(info.k[0],info.k[4]) <= 0:
            raise ValueError('invalid RGB region or live camera intrinsics')
        uv = (region.centroid_u,region.centroid_v)
        projected = ray_plane_intersection(uv,intrinsics,rgb_t,rgb_r,lineage['object_height_m'])
        fitted = [projected[0]+lineage['rgb_x_bias_m'],projected[1]+lineage['rgb_y_bias_m'],projected[2]]
        if dist(uv,row['detection']['pixel_centroid']) > 1e-8 or dist(fitted,row['detection']['rgb_seed_base']) > 1e-8:
            raise ValueError('received RGB projection does not replay the recorded seed')
        points = read_points_numpy(depth,field_names=['x','y','z'],skip_nans=True)
        base = points @ np.asarray(depth_r).T + depth_t
        base = base[np.isfinite(base).all(axis=1)]
        stem = f'sample_{index:02}'
        write_png(out/f'{stem}_rgb.png',rgb_array)
        write_png(out/f'{stem}_mask.png',mask)
        np.save(out/f'{stem}_base_depth.npy',base,allow_pickle=False)
        atomic(out/f'{stem}.json',dict(observation=row, camera_info=(
            dict(k=list(info.k), d=list(info.d), r=list(info.r), p=list(info.p),
                 frame=info.header.frame_id, stamp_ns=stamp(info), width=info.width, height=info.height,
                 distortion_model=info.distortion_model)),
            rgb_tf=dict(translation_m=rgb_t,rotation=np.asarray(rgb_r).tolist()),
            depth_tf=dict(translation_m=depth_t,rotation=np.asarray(depth_r).tolist()),
            gazebo_center_offline_m=truth_center.tolist(), gazebo_orientation_xyzw=q,
            artifacts={name:digest(out/name) for name in (f'{stem}_rgb.png',f'{stem}_mask.png',f'{stem}_base_depth.npy')},
            used_for_control=False))
        return True

    def collect(self, out, process, log, base_world, nominal):
        deadline = time.monotonic()+80.
        floor = None
        samples, used_rgb, used_depth = [], set(), set()
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node,timeout_sec=.07)
            now = self.node.get_clock().now().nanoseconds
            if floor is None:
                try:
                    ready = now > 0 and source_initialization_complete(log.read_text())
                except OSError as error:
                    if error.errno != ENODATA:
                        raise
                    ready = False
                if ready:
                    floor = now + 1_000_000_000
                continue
            for key in reversed(self.observations.poses):
                row = self.observations.paired(key)
                if row is None or not 0 <= now-key <= 500_000_000:
                    continue
                lineage = row['detection']['input_lineage']
                a, b = lineage['rgb_stamp_ns'], lineage['points_stamp_ns']
                if (min(a,b) <= floor or abs(a-b) > 100_000_000 or a in used_rgb or b in used_depth
                        or a not in self.rgb or b not in self.depth
                        or (samples and key <= samples[-1])):
                    continue
                if self.sample(out,len(samples),row,self.rgb[a],self.depth[b],base_world,nominal):
                    samples.append(key)
                    used_rgb.add(a)
                    used_depth.add(b)
                    break
            if len(samples) == 3:
                break
        return floor, samples


def run(capture, out, y, cohort):
    out = out.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a new runs directory')
    capture_row(capture,Path(MOUNT))
    runtime = read(capture/'result.json')['sensor_runtime_before']
    source = capture/'world.sdf'
    out.mkdir(parents=True)
    world = out/'world.sdf'
    target = create_world(source,world,y)
    base_world = collision_world_scene(world,MOUNT)['base_translation_world']
    atomic(out/'plan.json',dict(policy='static_rgb_projection_sweep_v1', source_sha256=digest(source),
        world_sha256=digest(world), nominal_target=target,
        planned_y_positions_m=list(COHORTS[cohort].values()), cohort=cohort,
        code_sha256=digest(Path(__file__)), commands=False, qualification=False))
    env = isolated_trial_environment(1)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for name in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):
        env.pop(name,None)
        os.environ.pop(name,None)
    os.environ.update({name:env[name] for name in ('ROS_DOMAIN_ID','ROS_AUTOMATIC_DISCOVERY_RANGE','GZ_PARTITION')})
    rclpy.init()
    node = rclpy.create_node('static_rgb_projection_screen',parameter_overrides=[Parameter('use_sim_time',value=True)])
    observations = Capture(node)
    log = out/'launch.log'
    errors, samples, floor, strict = [], [], None, False
    process = None
    try:
        with log.open('x') as stream:
            process = subprocess.Popen(['ros2','launch','--noninteractive','panda_manipulation',
                'capture_controlled_rgbd.launch.py',f'world:={world}'], env=env,stdout=stream,
                stderr=subprocess.STDOUT,start_new_session=True)
        floor, samples = observations.collect(out,process,log,np.asarray(base_world),target['pose_xyz'])
        if len(samples) != 3:
            errors.append(f'only {len(samples)} of 3 fresh bound observations')
        atomic(out/'actual_sensor.json',read_owned_sdk_sensor(log,process.pid,env,runtime))
    except (ValueError,RuntimeError,OSError,KeyError,TypeError) as error:
        errors.append(str(error))
    finally:
        if process:
            stop = stop_gazebo_service(env,log,process.pid)
            cleanup = stop_owned_group(process,15)
            payload = log.read_text()
            health = shutdown_report(payload,cleanup['graceful_launch_exit'])
            errors.extend(source_motion_errors(payload))
            strict = bool(stop['acknowledged'] and stop['clean_exit_observed'] and health['verified']
                          and not cleanup['residual_owned_group'])
            if not strict:
                errors.append('strict static simulator shutdown did not pass')
            atomic(out/'cleanup.json',dict(cleanup=cleanup,gazebo_stop=stop,health=health))
        node.destroy_node()
        rclpy.try_shutdown()
    atomic(out/'result.json',dict(errors=errors, strict_shutdown=strict, floor_ns=floor,
        sample_publication_ns=samples, commands=False, qualification=False))
    print(f'{y:+.3f} m: {len(samples)} observations, strict shutdown={strict}, errors={errors}',flush=True)
    return int(bool(errors))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--target-y',type=float,required=True)
    parser.add_argument('--cohort',choices=COHORTS,default='initial')
    args = parser.parse_args()
    if args.target_y not in COHORTS[args.cohort].values():
        parser.error('--target-y is not in the declared cohort')
    raise SystemExit(run(args.capture,args.output,args.target_y,args.cohort))
