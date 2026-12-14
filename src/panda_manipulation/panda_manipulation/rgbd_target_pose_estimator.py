"""Estimate a markerless target pose by fusing RGB segmentation and depth points."""

from __future__ import annotations

import json
import hashlib
from dataclasses import dataclass
from math import isfinite, pi
from statistics import median
from typing import Iterable, List, Optional, Sequence, Tuple

from .aruco_pose_estimator import filtered_position
from .depth_obstacle_tracker import quaternion_rotation_matrix, transform_point
from .geometry import PoseSpec, Vector3, quaternion_from_euler
from .ros_helpers import require_ros2


Point3 = Tuple[float, float, float]


@dataclass(frozen=True)
class ColorRegion:
    centroid_u: float
    centroid_v: float
    area_px: float
    bounding_box: Tuple[int, int, int, int]
    fill_ratio: float


def largest_red_region(
    image_bgr: object,
    minimum_area_px: float = 80.0,
) -> Tuple[Optional[ColorRegion], object]:
    """Return the largest sufficiently saturated red image region and its mask."""
    import cv2
    import numpy as np

    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    lower_red = cv2.inRange(hsv, np.array((0, 85, 55)), np.array((14, 255, 255)))
    upper_red = cv2.inRange(hsv, np.array((166, 85, 55)), np.array((179, 255, 255)))
    mask = cv2.bitwise_or(lower_red, upper_red)
    kernel = np.ones((3, 3), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = [contour for contour in contours if cv2.contourArea(contour) >= minimum_area_px]
    if not candidates:
        return None, mask
    contour = max(candidates, key=cv2.contourArea)
    moments = cv2.moments(contour)
    if abs(moments["m00"]) < 1e-9:
        return None, mask
    x, y, width, height = cv2.boundingRect(contour)
    area = float(cv2.contourArea(contour))
    return (
        ColorRegion(
            centroid_u=float(moments["m10"] / moments["m00"]),
            centroid_v=float(moments["m01"] / moments["m00"]),
            area_px=area,
            bounding_box=(int(x), int(y), int(width), int(height)),
            fill_ratio=area / max(1.0, float(width * height)),
        ),
        mask,
    )


def ray_plane_intersection(
    pixel_uv: Sequence[float],
    camera_matrix: Sequence[Sequence[float]],
    translation: Sequence[float],
    rotation: Sequence[Sequence[float]],
    plane_z: float,
) -> Optional[Point3]:
    """Intersect an optical-camera pixel ray with a horizontal base-frame plane."""
    u, v = (float(value) for value in pixel_uv)
    fx = float(camera_matrix[0][0])
    fy = float(camera_matrix[1][1])
    cx = float(camera_matrix[0][2])
    cy = float(camera_matrix[1][2])
    if abs(fx) < 1e-9 or abs(fy) < 1e-9:
        return None
    ray = ((u - cx) / fx, (v - cy) / fy, 1.0)
    base_direction = tuple(
        sum(float(rotation[row][column]) * ray[column] for column in range(3))
        for row in range(3)
    )
    if abs(base_direction[2]) < 1e-9:
        return None
    distance = (float(plane_z) - float(translation[2])) / base_direction[2]
    if distance <= 0.0:
        return None
    return tuple(
        float(translation[index]) + distance * base_direction[index]
        for index in range(3)
    )


def refine_target_from_depth(
    points: Iterable[Point3],
    seed_xy: Sequence[float],
    search_radius_m: float,
    minimum_z_m: float,
    maximum_z_m: float,
    minimum_points: int,
) -> Optional[Tuple[Point3, int]]:
    """Refine a color-derived XY seed using nearby above-table depth returns."""
    selected = select_target_depth_points(
        points,
        seed_xy,
        search_radius_m,
        minimum_z_m,
        maximum_z_m,
    )
    if len(selected) < max(1, int(minimum_points)):
        return None
    center = tuple(float(median(point[index] for point in selected)) for index in range(3))
    return center, len(selected)


def usable_top_footprint(region, image_shape, camera_matrix, translation, rotation, top_center,
                         footprint_m, minimum_ratio):
    """Reject a fragment of the known upright target; never infer its hidden center."""
    if not 0.<minimum_ratio<=1. or len(footprint_m)!=2 or any(
            not isfinite(x) or x<=0. for x in footprint_m):
        raise ValueError('invalid RGB-D footprint visibility configuration')
    w,h = footprint_m
    projected = []
    for dx,dy in ((-w/2,-h/2),(w/2,-h/2),(w/2,h/2),(-w/2,h/2)):
        corner = (top_center[0]+dx,top_center[1]+dy,top_center[2])
        delta = tuple(x-y for x,y in zip(corner,translation,strict=True))
        x,y,z = (sum(rotation[i][j]*delta[i] for i in range(3)) for j in range(3))
        if not all(isfinite(v) for v in (x,y,z)) or z<=0.:
            return dict(accepted=False,reason='invalid_top_projection')
        projected.append((camera_matrix[0][0]*x/z+camera_matrix[0][2],
                          camera_matrix[1][1]*y/z+camera_matrix[1][2]))
    area = float(abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(projected,projected[1:]+projected[:1])))*.5)
    if not isfinite(area) or area<=0.:
        return dict(accepted=False,reason='invalid_top_projection')
    ratio = region.area_px/area
    height,width = image_shape[:2]
    x,y,bw,bh = region.bounding_box
    clipped = (min(x,y)<2 or x+bw>width-2 or y+bh>height-2
               or any(not 2<=u<=width-3 or not 2<=v<=height-3 for u,v in projected))
    return dict(accepted=bool(not clipped and isfinite(ratio) and ratio>=minimum_ratio),
        reason='footprint_at_image_border' if clipped else
            'red_top_area_below_minimum' if not isfinite(ratio) or ratio<minimum_ratio else 'visible_top_area',
        expected_top_area_px=area,observed_area_px=region.area_px,area_ratio=ratio,minimum_ratio=minimum_ratio)


def select_target_depth_points(
    points: Iterable[Point3],
    seed_xy: Sequence[float],
    search_radius_m: float,
    minimum_z_m: float,
    maximum_z_m: float,
) -> List[Point3]:
    """Select above-table depth points near an RGB-derived target seed."""
    radius_squared = max(0.001, float(search_radius_m)) ** 2
    return [
        point
        for point in points
        if minimum_z_m <= point[2] <= maximum_z_m
        and (point[0] - float(seed_xy[0])) ** 2
        + (point[1] - float(seed_xy[1])) ** 2
        <= radius_squared
    ]


def fuse_rgb_xy_with_depth_height(
    rgb_seed: Point3,
    depth_surface_center: Point3,
    object_height_m: float,
) -> Point3:
    """Use high-resolution RGB for XY and depth returns for object height."""
    return (
        float(rgb_seed[0]),
        float(rgb_seed[1]),
        max(0.0, float(depth_surface_center[2]) - 0.5 * float(object_height_m)),
    )


def admissible_pair(pair, previous, now_ns):
    return (all(type(s) is int and 0 < s <= now_ns and now_ns-s <= 500_000_000 for s in pair)
            and abs(pair[0]-pair[1]) < 50_000_000
            and all(s > last for s,last in zip(pair,previous,strict=True)))


def pending_pair_status(pair, previous, now_ns, receipt_age_s):
    if not 0<=receipt_age_s<=.5 or not all(s>last for s,last in zip(pair,previous,strict=True)):
        return 'drop'
    if admissible_pair(pair,previous,now_ns):return 'ready'
    if (min(pair)>0 and 0<max(pair)-now_ns<=40_000_000 and abs(pair[0]-pair[1])<50_000_000):
        return 'wait'
    return 'drop'


def main(args: List[str] | None = None) -> None:
    rclpy = require_ros2()
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header, String
    from tf2_ros import Buffer, TransformException, TransformListener

    class RgbdTargetPoseEstimator(Node):
        def __init__(self) -> None:
            super().__init__("rgbd_target_pose_estimator")
            self.declare_parameter("image_topic", "/camera/image_raw")
            self.declare_parameter("camera_info_topic", "/camera/camera_info")
            self.declare_parameter("points_topic", "/camera/depth/points")
            self.declare_parameter("base_frame", "panda_link0")
            self.declare_parameter("object_height_m", 0.08)
            self.declare_parameter("minimum_red_area_px", 80.0)
            self.declare_parameter("minimum_top_area_ratio", 0.0)
            self.declare_parameter("target_top_footprint_m", [0.05, 0.05])
            self.declare_parameter("depth_search_radius_m", 0.065)
            self.declare_parameter("depth_min_z_m", 0.02)
            self.declare_parameter("depth_max_z_m", 0.12)
            self.declare_parameter("minimum_depth_points", 3)
            self.declare_parameter("rgb_x_bias_m", 0.0)
            self.declare_parameter("rgb_y_bias_m", 0.0)
            self.declare_parameter("maximum_rgb_age_s", 0.75)
            self.declare_parameter("smoothing_alpha", 0.50)
            self.declare_parameter("max_pose_jump_m", 0.10)
            self.declare_parameter("publish_debug_image", True)

            self.base_frame = str(self.get_parameter("base_frame").value)
            self.object_height_m = float(self.get_parameter("object_height_m").value)
            self.minimum_red_area_px = float(self.get_parameter("minimum_red_area_px").value)
            self.minimum_top_area_ratio = float(self.get_parameter("minimum_top_area_ratio").value)
            self.top_footprint = list(self.get_parameter("target_top_footprint_m").value)
            if not 0.<=self.minimum_top_area_ratio<=1. or len(self.top_footprint)!=2 or any(
                    not isfinite(x) or x<=0. for x in self.top_footprint):
                raise ValueError("invalid RGB-D top footprint configuration")
            self.search_radius_m = float(self.get_parameter("depth_search_radius_m").value)
            self.depth_min_z_m = float(self.get_parameter("depth_min_z_m").value)
            self.depth_max_z_m = float(self.get_parameter("depth_max_z_m").value)
            self.minimum_depth_points = int(self.get_parameter("minimum_depth_points").value)
            self.rgb_x_bias_m = float(self.get_parameter("rgb_x_bias_m").value)
            self.rgb_y_bias_m = float(self.get_parameter("rgb_y_bias_m").value)
            self.maximum_rgb_age_ns = int(
                float(self.get_parameter("maximum_rgb_age_s").value) * 1_000_000_000
            )
            self.smoothing_alpha = float(self.get_parameter("smoothing_alpha").value)
            self.max_pose_jump_m = float(self.get_parameter("max_pose_jump_m").value)
            self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)

            self.camera_matrix: Optional[object] = None
            self.latest_seed: Optional[Point3] = None
            self.latest_region: Optional[ColorRegion] = None
            self.latest_visibility = None
            self.latest_rgb_stamp_ns = 0
            self.record_input_lineage = bool(self.declare_parameter('record_input_lineage', False).value)
            self.latest_rgb_sha256 = ''
            self.latest_rgb_frame = ''
            self.latest_points_stamp_ns = 0
            self.latest_points_sha256 = ''
            self.latest_points_frame = ''
            self.latest_pose_publication_stamp_ns = 0
            self.filtered_target_position: Optional[Vector3] = None
            self.bridge = None
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.pose_publisher = self.create_publisher(PoseStamped, "/detected_object_pose", 10)
            self.status_publisher = self.create_publisher(String, "/rgbd_target_detection", 10)
            self.debug_publisher = self.create_publisher(Image, "/rgbd_target/debug_image", 2)
            self.cluster_publisher = self.create_publisher(
                PointCloud2, "/rgbd_target/points", 2
            )
            self._init_cv_bridge()
            self.create_subscription(
                CameraInfo,
                str(self.get_parameter("camera_info_topic").value),
                self.on_camera_info,
                qos_profile_sensor_data,
            )
            image_topic = str(self.get_parameter("image_topic").value)
            points_topic = str(self.get_parameter("points_topic").value)
            if self.declare_parameter("pair_rgbd_acquisitions", False).value:
                from message_filters import ApproximateTimeSynchronizer, Subscriber
                self.last_pair = (0, 0)
                self.pending_rgbd = None
                self.create_timer(.015,self.drain_rgbd_pair)
                self.rgb_input = Subscriber(self, Image, image_topic, qos_profile_sensor_data)
                self.depth_input = Subscriber(self, PointCloud2, points_topic, qos_profile_sensor_data)
                self.rgbd_sync = ApproximateTimeSynchronizer(
                    [self.rgb_input, self.depth_input], queue_size=4, slop=.05
                )
                self.rgbd_sync.registerCallback(self.on_rgbd_pair)
            else:
                self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
                self.create_subscription(PointCloud2, points_topic, self.on_points, qos_profile_sensor_data)
            self.get_logger().info("Waiting for RGB, CameraInfo, depth points and camera TF.")

        def on_rgbd_pair(self, image: Image, points: PointCloud2) -> None:
            import time
            self.drain_rgbd_pair()
            pair = (self._stamp_ns(image.header.stamp), self._stamp_ns(points.header.stamp))
            self.pending_rgbd=(pair,time.monotonic(),image,points)
            self.drain_rgbd_pair()

        def drain_rgbd_pair(self) -> None:
            import time
            if self.pending_rgbd is None:return
            pair,received,image,points=self.pending_rgbd
            decision=pending_pair_status(pair,self.last_pair,self.get_clock().now().nanoseconds,time.monotonic()-received)
            if decision=='wait':return
            self.pending_rgbd=None
            if decision!='ready':return
            self.last_pair = pair
            self.on_image(image)
            if self.latest_rgb_stamp_ns == pair[0] and self.latest_seed is not None:
                self.on_points(points)

        def _init_cv_bridge(self) -> None:
            try:
                from cv_bridge import CvBridge

                self.bridge = CvBridge()
            except ImportError:
                self.publish_status("ERROR", "cv_bridge unavailable")

        def on_camera_info(self, message: CameraInfo) -> None:
            import numpy as np

            self.camera_matrix = np.array(message.k, dtype=float).reshape((3, 3))

        def on_image(self, message: Image) -> None:
            if self.bridge is None or self.camera_matrix is None:
                return
            import cv2

            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            region, mask = largest_red_region(image, self.minimum_red_area_px)
            self.latest_seed = None
            self.latest_region = region
            self.latest_visibility = None
            self.latest_rgb_stamp_ns = self._stamp_ns(message.header.stamp)
            if self.record_input_lineage:
                self.latest_rgb_sha256 = hashlib.sha256(bytes(message.data)).hexdigest()
                self.latest_rgb_frame = message.header.frame_id
            if region is None:
                if self.minimum_top_area_ratio:
                    self.filtered_target_position = None
                self.publish_status("NOT_FOUND", "no red target region")
                self.publish_debug(message, image, mask, None)
                return
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    message.header.frame_id,
                    Time.from_msg(message.header.stamp),
                )
            except TransformException:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.base_frame, message.header.frame_id, Time()
                    )
                except TransformException as error:
                    self.publish_status("TF_UNAVAILABLE", str(error))
                    return
            translation = (
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            )
            quaternion = (
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            )
            rotation = quaternion_rotation_matrix(quaternion)
            seed = ray_plane_intersection(
                (region.centroid_u, region.centroid_v),
                self.camera_matrix,
                translation,
                rotation,
                self.object_height_m,
            )
            if seed is None:
                self.publish_status("INVALID_RAY", "target ray does not intersect workspace plane")
                return
            if self.minimum_top_area_ratio:
                self.latest_visibility = usable_top_footprint(region,image.shape,self.camera_matrix,
                    translation,rotation,seed,self.top_footprint,self.minimum_top_area_ratio)
                if not self.latest_visibility['accepted']:
                    self.filtered_target_position = None
                    self.latest_pose_publication_stamp_ns = 0
                    self.latest_points_stamp_ns = 0
                    self.latest_points_sha256 = self.latest_points_frame = ''
                    self.publish_status("LOW_VISIBLE_AREA",self.latest_visibility['reason'])
                    self.publish_debug(message,image,mask,region)
                    return
            self.latest_seed = (
                seed[0] + self.rgb_x_bias_m,
                seed[1] + self.rgb_y_bias_m,
                seed[2],
            )
            self.publish_debug(message, image, mask, region)

        def on_points(self, message: PointCloud2) -> None:
            if self.latest_seed is None or self.latest_region is None:
                return
            points_stamp_ns = self._stamp_ns(message.header.stamp)
            if self.record_input_lineage:
                self.latest_points_stamp_ns = points_stamp_ns
                self.latest_points_sha256 = hashlib.sha256(bytes(message.data)).hexdigest()
                self.latest_points_frame = message.header.frame_id
            if (
                self.latest_rgb_stamp_ns > 0
                and points_stamp_ns > 0
                and abs(points_stamp_ns - self.latest_rgb_stamp_ns) > self.maximum_rgb_age_ns
            ):
                self.publish_status("STALE_RGB", "RGB segmentation is older than depth data")
                return
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    message.header.frame_id,
                    Time.from_msg(message.header.stamp),
                )
            except TransformException:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.base_frame, message.header.frame_id, Time()
                    )
                except TransformException as error:
                    self.publish_status("TF_UNAVAILABLE", str(error))
                    return
            translation = (
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            )
            quaternion = (
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            )
            rotation = quaternion_rotation_matrix(quaternion)
            raw = point_cloud2.read_points_numpy(
                message, field_names=["x", "y", "z"], skip_nans=True
            )
            transformed = [
                transform_point(
                    (float(row[0]), float(row[1]), float(row[2])),
                    translation,
                    rotation,
                )
                for row in raw
            ]
            selected_points = select_target_depth_points(
                transformed,
                self.latest_seed[:2],
                self.search_radius_m,
                self.depth_min_z_m,
                self.depth_max_z_m,
            )
            refined = refine_target_from_depth(
                selected_points,
                self.latest_seed[:2],
                self.search_radius_m * 2.0,
                self.depth_min_z_m,
                self.depth_max_z_m,
                self.minimum_depth_points,
            )
            if refined is None:
                self.publish_status(
                    "NO_DEPTH_CONFIRMATION",
                    "red region found but no matching above-table depth cluster",
                )
                return
            cluster_header = Header()
            cluster_header.stamp = message.header.stamp
            cluster_header.frame_id = self.base_frame
            self.cluster_publisher.publish(
                point_cloud2.create_cloud_xyz32(cluster_header, selected_points)
            )
            depth_center, depth_count = refined
            fused_center = fuse_rgb_xy_with_depth_height(
                self.latest_seed,
                depth_center,
                self.object_height_m,
            )
            measured = Vector3(*fused_center)
            filtered = filtered_position(
                self.filtered_target_position,
                measured,
                self.smoothing_alpha,
                self.max_pose_jump_m,
            )
            if filtered is None:
                self.publish_status("REJECTED_JUMP", "fused pose exceeded max_pose_jump_m")
                return
            self.filtered_target_position = filtered
            pose = PoseSpec(
                frame_id=self.base_frame,
                position=filtered,
                orientation=quaternion_from_euler(pi, 0.0, 0.0),
            )
            published_pose = self._to_pose_stamped(pose)
            self.latest_pose_publication_stamp_ns = self._stamp_ns(published_pose.header.stamp)
            self.pose_publisher.publish(published_pose)
            self.publish_status(
                "DETECTED",
                "RGB segmentation confirmed and refined by depth points",
                position=filtered,
                depth_points=depth_count,
                depth_surface_z=depth_center[2],
            )

        def publish_debug(
            self,
            source: Image,
            image: object,
            mask: object,
            region: Optional[ColorRegion],
        ) -> None:
            if not self.publish_debug_image or self.bridge is None:
                return
            import cv2
            import numpy as np

            overlay = image.copy()
            overlay[mask > 0] = (
                0.35 * overlay[mask > 0]
                + 0.65 * np.array((0, 255, 255), dtype=np.float32)
            ).astype("uint8")
            if region is not None:
                x, y, width, height = region.bounding_box
                cv2.rectangle(overlay, (x, y), (x + width, y + height), (30, 255, 30), 2)
                cv2.drawMarker(
                    overlay,
                    (int(region.centroid_u), int(region.centroid_v)),
                    (255, 255, 0),
                    cv2.MARKER_CROSS,
                    16,
                    2,
                )
                cv2.putText(
                    overlay,
                    f"markerless target area={region.area_px:.0f}px",
                    (max(4, x), max(22, y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (30, 255, 30),
                    2,
                )
            output = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
            output.header = source.header
            self.debug_publisher.publish(output)

        def publish_status(
            self,
            state: str,
            reason: str,
            position: Optional[Vector3] = None,
            depth_points: Optional[int] = None,
            depth_surface_z: Optional[float] = None,
        ) -> None:
            payload = {"state": state, "reason": reason, "source": "rgbd_markerless"}
            if self.record_input_lineage:
                payload['input_lineage'] = dict(policy='rgbd_pose_input_lineage_v1', base_frame=self.base_frame,
                    rgb_stamp_ns=self.latest_rgb_stamp_ns, points_stamp_ns=self.latest_points_stamp_ns,
                    pose_publication_stamp_ns=self.latest_pose_publication_stamp_ns,
                    rgb_data_sha256=self.latest_rgb_sha256, points_data_sha256=self.latest_points_sha256,
                    rgb_frame=self.latest_rgb_frame, points_frame=self.latest_points_frame,
                    rgb_x_bias_m=self.rgb_x_bias_m, rgb_y_bias_m=self.rgb_y_bias_m,
                    object_height_m=self.object_height_m, maximum_rgb_age_ns=self.maximum_rgb_age_ns,
                    pose_stamp_is_acquisition_stamp=False)
            if self.latest_region is not None:
                payload.update(
                    {
                        "pixel_centroid": [
                            self.latest_region.centroid_u,
                            self.latest_region.centroid_v,
                        ],
                        "segmentation_area_px": self.latest_region.area_px,
                        "segmentation_fill_ratio": self.latest_region.fill_ratio,
                    }
                )
            if self.latest_seed is not None:
                payload["rgb_seed_base"] = list(self.latest_seed)
            if self.latest_visibility is not None:
                payload["top_visibility"] = self.latest_visibility
            if position is not None:
                payload["position"] = position.as_dict()
            if depth_points is not None:
                payload["depth_points"] = depth_points
            if depth_surface_z is not None:
                payload["depth_surface_z_m"] = depth_surface_z
            message = String()
            message.data = json.dumps(payload, sort_keys=True)
            self.status_publisher.publish(message)

        def _to_pose_stamped(self, pose: PoseSpec) -> PoseStamped:
            message = PoseStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = pose.frame_id
            message.pose.position.x = pose.position.x
            message.pose.position.y = pose.position.y
            message.pose.position.z = pose.position.z
            message.pose.orientation.x = pose.orientation.x
            message.pose.orientation.y = pose.orientation.y
            message.pose.orientation.z = pose.orientation.z
            message.pose.orientation.w = pose.orientation.w
            return message

        @staticmethod
        def _stamp_ns(stamp: object) -> int:
            return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    rclpy.init(args=args)
    node = RgbdTargetPoseEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
