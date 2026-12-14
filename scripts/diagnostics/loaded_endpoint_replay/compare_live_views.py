"""Observe existing cameras without supplying a pose or any command."""
from hashlib import sha256
import time

import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region

from approach_rgbd_observation import stamp

TOPICS = {'overhead':'/camera/image_raw', 'side':'/showcase_camera/image_raw'}


def summarize(before, after):
    def per_view(view):
        ref, post = ([row['area_px'] for row in stage[view]] for stage in (before, after))
        if not ref or not post or min(ref) <= 0:
            return dict(comparable=False, baseline_frames=len(ref), endpoint_frames=len(post))
        from statistics import median
        a, b = median(ref), median(post)
        return dict(comparable=True, baseline_frames=len(ref), endpoint_frames=len(post),
                    baseline_median_px=a, endpoint_median_px=b, retained_ratio=b/a)
    return {view:per_view(view) for view in TOPICS}


class LiveViews:
    def __init__(self, node):
        self.node = node
        self.bridge = CvBridge()
        self.samples = {}
        self.received = {name:0 for name in TOPICS}
        for name, topic in TOPICS.items():
            node.create_subscription(Image,topic,lambda m,n=name:self.receive(n,m),qos_profile_sensor_data)

    def receive(self, name, message):
        self.received[name] += 1
        self.samples[name] = message

    def capture(self, stage, out):
        import cv2

        floor = self.node.get_clock().now().nanoseconds
        deadline = time.monotonic()+3.
        rows = {k:[] for k in TOPICS}
        frames = {}
        while min(map(len,rows.values())) < 8 and time.monotonic() < deadline:
            rclpy.spin_once(self.node,timeout_sec=.03)
            for name, message in list(self.samples.items()):
                captured = stamp(message)
                previous = rows[name]
                if captured <= floor or len(previous) == 8 or (previous and captured <= previous[-1]['stamp_ns']):
                    continue
                age = self.node.get_clock().now().nanoseconds-captured
                if not 0 <= age <= 500000000:
                    continue
                image = self.bridge.imgmsg_to_cv2(message,desired_encoding='bgr8')
                region,_ = largest_red_region(image)
                previous.append(dict(stamp_ns=captured, frame_id=message.header.frame_id,
                    area_px=region.area_px if region else 0., centroid_uv=(
                        [region.centroid_u,region.centroid_v] if region else None),
                    bounding_box=list(region.bounding_box) if region else None,
                    source_sha256=sha256(bytes(message.data)).hexdigest()))
                if name not in frames:
                    success, data = cv2.imencode('.png',image)
                    if not success:
                        raise ValueError('camera evidence encoding failed')
                    filename = f'{stage}_{name}.png'
                    payload = data.tobytes()
                    (out/filename).write_bytes(payload)
                    frames[name] = dict(file=filename, sha256=sha256(payload).hexdigest(), stamp_ns=captured)
        atomic(out/f'{stage}_views.json',dict(floor_ros_ns=floor, samples=rows, first_images=frames,
            received_totals=self.received.copy(),
            latest_stamps_ns={name:stamp(message) for name,message in self.samples.items()},
            view_topics=TOPICS, rgb_only=True, used_for_control=False))
        return rows
