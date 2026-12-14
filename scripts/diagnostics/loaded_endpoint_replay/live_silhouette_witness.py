"""Collect overhead evidence during the same stationary window as dual depth."""
from hashlib import sha256

import numpy as np
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from approach_rgbd_observation import stamp
from panda_manipulation.resumable_experiment import atomic
from sweep_rgb_projection import translation_rotation, write_png
from audit_overhead_reference import digest


class SilhouetteWitness:
    def __init__(self,node):
        self.latest = self.calibration = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,node)
        self.bridge = CvBridge()
        node.create_subscription(Image,'/camera/image_raw',self.on_rgb,qos_profile_sensor_data)
        node.create_subscription(CameraInfo,'/camera/camera_info',self.on_info,qos_profile_sensor_data)

    def on_rgb(self,message):
        self.latest = message

    def on_info(self,message):
        self.calibration = message

    def sample(self,floor,now,last):
        rgb,info = self.latest,self.calibration
        if rgb is None or info is None:
            return None
        if (min(stamp(rgb),stamp(info)) <= floor or stamp(rgb) <= last
                or not 0 <= now-stamp(rgb) <= 500_000_000
                or abs(stamp(rgb)-stamp(info)) > 100_000_000
                or info.header.frame_id != rgb.header.frame_id
                or (info.width,info.height) != (rgb.width,rgb.height)):
            return None
        try:
            translation,rotation = translation_rotation(self.buffer,rgb)
        except TransformException:
            return None
        return rgb,info,translation,np.asarray(rotation).tolist()

    def save(self,stage,out,floor,samples):
        rows = []
        for rgb,info,translation,rotation in samples:
            image = self.bridge.imgmsg_to_cv2(rgb,desired_encoding='bgr8')
            name = f'{stage}_overhead_{len(rows):02}.png'
            write_png(out/name,image)
            rows.append(dict(stamp_ns=stamp(rgb),camera_info_stamp_ns=stamp(info),
                frame=rgb.header.frame_id,width=rgb.width,height=rgb.height,
                k=list(info.k),d=list(info.d),translation_m=translation,rotation=rotation,
                source_sha256=sha256(bytes(rgb.data)).hexdigest(), file=name, sha256=digest(out/name)))
        atomic(out/f'{stage}_silhouette_witness.json',dict(floor_ns=floor,rows=rows,used_for_control=False))
