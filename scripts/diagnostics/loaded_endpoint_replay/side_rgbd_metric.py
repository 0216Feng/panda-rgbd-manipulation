"""Read-only side point cloud and bounded upright-box face fit."""
from collections import deque
from hashlib import sha256
from math import atan2, hypot, isfinite
import time
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.qos import qos_profile_sensor_data
from panda_manipulation.geometry import quaternion_from_euler
from panda_manipulation.depth_obstacle_tracker import quaternion_rotation_matrix
from panda_manipulation.planning_world import collision_world_scene
from panda_manipulation.resumable_experiment import atomic

TOPIC = '/side_metric/points'
HALF = np.array([.025,.025,.04])
TOP_MOUNTS = {'elevated':(.99,.55,1.80), 'near_top':(.73,.30,1.82),
              'near_top_opposite':(.65,-.32,1.82), 'jaw_side':(.43,.70,1.09)}


def derive_world(path, out, mounting, profile='showcase', *, filename='side_metric_world.sdf',
                 receipt_name='side_world_binding.json', topic_root='/side_metric',
                 frame='side_metric_camera_frame'):
    tree = ET.fromstring(path.read_bytes(),parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    if profile in TOP_MOUNTS:
        world, = tree.findall('./world')
        model = ET.SubElement(world,'model',name=f'{profile}_side_metric_camera')
        ET.SubElement(model,'static').text = 'true'
        # Fixed experimental mount and aim; neither comes from observed simulator truth.
        xyz = TOP_MOUNTS[profile]
        aim = (.54,.10,.80)
        dx,dy,dz = (b-a for a,b in zip(xyz,aim))
        pose = [*xyz,0.,atan2(-dz,hypot(dx,dy)),atan2(dy,dx)]
        ET.SubElement(model,'pose').text = ' '.join(map(str,pose))
        link = ET.SubElement(model,'link',name='elevated_side_metric_link')
    elif profile == 'showcase':
        model, = tree.findall("./world/model[@name='showcase_camera']")
        link, = model.findall("./link[@name='showcase_camera_link']")
    else:
        raise ValueError('unknown side mount profile')
    if model.findtext('static') != 'true' or link.find('pose') is not None:
        raise ValueError('side metric sensor requires a fixed, unoffset camera link')
    pose = [float(x) for x in model.findtext('pose').split()]
    if len(pose) != 6 or not all(map(isfinite,pose)):
        raise ValueError('invalid side camera mount')
    sensor = ET.fromstring("""<sensor name="side_metric_rgbd" type="rgbd_camera">
      <always_on>true</always_on><update_rate>10</update_rate><visualize>false</visualize>
      <topic>/side_metric</topic><gz_frame_id>side_metric_camera_frame</gz_frame_id>
      <camera><horizontal_fov>1.10</horizontal_fov>
      <image><width>480</width><height>270</height><format>R8G8B8</format></image>
      <clip><near>0.1</near><far>3.0</far></clip>
      <depth_camera><clip><near>0.1</near><far>3.0</far></clip></depth_camera>
      </camera></sensor>""")
    link.append(sensor)
    sensor.find('topic').text = topic_root
    sensor.find('gz_frame_id').text = frame
    if profile in TOP_MOUNTS:
        sensor.find('./camera/horizontal_fov').text = '0.90'
        sensor.find('./camera/image/height').text = '360'
    if profile=='jaw_side':
        sensor.find('./camera/image/width').text='320'
        sensor.find('./camera/image/height').text='240'
    derived = out/filename
    derived.write_bytes(ET.tostring(tree,encoding='utf-8',xml_declaration=True))
    original = collision_world_scene(path,mounting)
    if collision_world_scene(derived,mounting) != original:
        raise ValueError('additional sensor changed collision geometry')
    xyz = [a-b for a,b in zip(pose[:3],original['base_translation_world'])]
    q = quaternion_from_euler(*pose[3:])
    receipt = dict(profile=profile, topic=topic_root+'/points', frame=frame,
        source_sha256=sha256(path.read_bytes()).hexdigest(),
        derived_sha256=sha256(derived.read_bytes()).hexdigest(), world_sensor_pose_xyzrpy=pose,
        camera_origin_base_m=xyz, camera_to_base_rotation=np.asarray(quaternion_rotation_matrix((q.x,q.y,q.z,q.w))).tolist(),
        collision_geometry_unchanged=True, used_for_control=False)
    atomic(out/receipt_name,receipt)
    return derived, receipt


def fit(points, reference, top_support=None, *, partial=False):
    """Use support on each near box face, not an occlusion-biased centroid."""
    if len(points) < 20:
        return dict(valid=False, reason='insufficient red depth samples')
    ref = np.asarray(reference)
    if top_support is not None:
        top_support = np.asarray(top_support)
        if (top_support.shape[1:] != (3,) or len(top_support) > 2000
                or not np.isfinite(top_support).all()):
            return dict(valid=False, reason='malformed top support')
        top_support = top_support[(abs(top_support[:,:2]-ref[:2]) <= .020).all(axis=1)
                                  & (abs(top_support[:,2]-ref[2]-HALF[2]) <= .008)]
        points = np.vstack((points,top_support))
    if points.shape[1:] != (3,) or len(points) > 2000 or not np.isfinite(points).all():
        return dict(valid=False, reason='malformed or oversized depth neighborhood')
    distances = ((points[:,None,:]-points[None,:,:])**2).sum(axis=2)
    normals = np.zeros((len(points),3))
    for i,row in enumerate(distances):
        support = points[row <= .015**2]
        if len(support) < 5:
            continue
        _, s, vectors = np.linalg.svd(support-support.mean(axis=0),full_matrices=False)
        if s[1] >= .001 and s[2] <= .14*s[1]:
            normals[i] = abs(vectors[-1])
    faces = []
    for axis in range(3):
        coordinate = points[:,axis]
        eligible = (abs(coordinate-(ref[axis]+HALF[axis])) <= .016) & (normals[:,axis] >= .94)
        if top_support is not None and axis != 2 and len(top_support):
            eligible[-len(top_support):] = False
        near = coordinate[eligible]
        if not len(near):
            if partial:
                continue
            return dict(valid=False, reason='missing face', missing_axis=axis, faces=faces)
        best = max(near,key=lambda x: np.count_nonzero(abs(near-x) <= .001))
        inliers = near[abs(near-best) <= .001]
        if len(inliers) < 5:
            if partial:
                continue
            return dict(valid=False, reason='insufficient plane support', missing_axis=axis, faces=faces)
        faces.append(dict(axis=axis, count=len(inliers), plane=float(np.median(inliers))))
    if len(faces) != 3:
        return dict(valid=False,reason='incomplete face support',faces=faces)
    center = [row['plane']-HALF[i] for i,row in enumerate(faces)]
    return dict(valid=True, faces=faces, center_m=center,
                reference_distance_m=float(np.linalg.norm(np.asarray(center)-ref)))


class SideMetric:
    def __init__(self,node,receipt,*,reliable=False):
        self.node,self.receipt = node,receipt
        self.latest = None
        self.arrivals = None
        qos = qos_profile_sensor_data
        if reliable:
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            qos = QoSProfile(depth=qos_profile_sensor_data.depth,reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(PointCloud2,receipt.get('topic',TOPIC),self.receive,qos)

    def receive(self,message):
        self.latest = message
        if self.arrivals is not None:
            self.arrivals.append((message,self.node.get_clock().now().nanoseconds,time.monotonic_ns()))

    def begin_recording(self):
        self.arrivals = deque(maxlen=8)

    def take_arrivals(self):
        rows = list(self.arrivals)
        self.arrivals.clear()
        return rows

    def select(self,msg,reference,*,inspect_uncropped=False):
        packed = next((f.name for f in msg.fields if f.name in ('rgb','rgba')),None)
        if packed is None or msg.header.frame_id != self.receipt.get('frame','side_metric_camera_frame'):
            raise ValueError('side metric cloud color or frame differs')
        records = point_cloud2.read_points(msg,field_names=['x','y','z',packed],skip_nans=False)
        rgb = np.asarray(records[packed]).view(np.uint32)
        r,g,b = (rgb>>16)&255,(rgb>>8)&255,rgb&255
        red = (r>75)&(r>1.45*g)&(r>1.45*b)
        rotation = np.array(self.receipt['camera_to_base_rotation']).T
        origin = self.receipt['camera_origin_base_m']
        local = np.column_stack([records[k][red] for k in 'xyz'])
        world = local[np.isfinite(local).all(axis=1)] @ rotation + origin
        nearby = world[(abs(world-reference) <= (.07,.07,.07)).all(axis=1)]
        top = all_colors = None
        if self.receipt['profile'] in TOP_MOUNTS or inspect_uncropped:
            xyz = np.column_stack([records[k] for k in 'xyz'])
            finite = np.isfinite(xyz).all(axis=1)
            if self.receipt['profile'] in TOP_MOUNTS:
                base = xyz[finite & ~red] @ rotation + origin
                top = base[(abs(base[:,:2]-np.asarray(reference)[:2]) <= .020).all(axis=1)
                           & (abs(base[:,2]-reference[2]-.04) <= .008)]
            if inspect_uncropped:
                base = xyz[finite] @ rotation + origin
                all_colors = base[(abs(base[:,:2]-np.asarray(reference)[:2]) <= .07).all(axis=1)]
        return nearby,top,all_colors

    def capture(self,stage,out,reference,*,inspect_uncropped=False, batch=None):
        now = lambda: self.node.get_clock().now().nanoseconds
        floor, deadline = now(), time.monotonic()+5.
        if batch is not None:
            floor, messages = batch
            messages = iter(messages)
        last, rows = floor, []
        while time.monotonic() < deadline and len(rows) < 8:
            if batch is None:
                rclpy.spin_once(self.node,timeout_sec=.04)
                msg = self.latest
            else:
                msg = next(messages,None)
                if msg is None:
                    break
            if msg is None:
                continue
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if not last < stamp or (batch is None and not 0 <= now()-stamp <= 500000000):
                continue
            last = stamp
            nearby,top,local_points = self.select(msg,reference,inspect_uncropped=inspect_uncropped)
            if top is not None:
                top_filename = f'{stage}_side_top_{len(rows)}.npy'
                np.save(out/top_filename,top,allow_pickle=False)
            filename = f'{stage}_side_points_{len(rows)}.npy'
            np.save(out/filename,nearby,allow_pickle=False)
            rows.append(dict(stamp_ns=stamp,frame=msg.header.frame_id, points=len(nearby),
                input_sha256=sha256(bytes(msg.data)).hexdigest(), selected_points=filename,
                selected_sha256=sha256((out/filename).read_bytes()).hexdigest(), fit=fit(nearby,reference,top)))
            if top is not None:
                rows[-1].update(top_points=top_filename,top_sha256=sha256((out/top_filename).read_bytes()).hexdigest())
            if inspect_uncropped:
                local_name = f'{stage}_all_colors_{len(rows)-1}.npy'
                np.save(out/local_name,local_points,allow_pickle=False)
                centered = local_points[(abs(local_points[:,:2]-np.asarray(reference)[:2]) <= .020).all(axis=1)]
                rows[-1].update(local_all_colors=local_name,
                    local_all_sha256=sha256((out/local_name).read_bytes()).hexdigest(),
                    local_count=len(local_points), central_count=len(centered),
                    central_z_quantiles_m=np.quantile(centered[:,2],[0.,.1,.5,.9,1.]).tolist() if len(centered) else [])
        atomic(out/f'{stage}_side_metric.json',dict(floor_ns=floor,reference_m=reference,rows=rows,
                    used_for_control=False,pose_admitted=False))
        return rows
