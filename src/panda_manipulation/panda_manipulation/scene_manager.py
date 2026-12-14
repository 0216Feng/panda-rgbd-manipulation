"""Publish a tabletop planning scene description for the manipulation demo."""

from __future__ import annotations

import json
import math
import time
import xml.etree.ElementTree as ET
from copy import deepcopy
from typing import Dict, List, Sequence

from .ros_helpers import require_ros2


STATIC_SCENE_READY = '/panda_static_scene_ready'


DEFAULT_SCENE: Dict[str, object] = {
    "frame_id": "panda_link0",
    "objects": [
        {
            "id": "table",
            "type": "box",
            "size": [0.9, 1.2, 0.05],
            "pose_xyz": [0.65, 0.0, -0.025],
        },
        {
            "id": "target_cube",
            "type": "box",
            "size": [0.05, 0.05, 0.08],
            "pose_xyz": [0.52, 0.0, 0.04],
        },
        {
            "id": "obstacle_block",
            "type": "box",
            "size": [0.12, 0.12, 0.18],
            "pose_xyz": [0.42, 0.30, 0.09],
        },
    ],
}


def configured_scene(
    obstacle_pose_xyz: Sequence[float],
    obstacle_size_xyz: Sequence[float],
) -> Dict[str, object]:
    scene = deepcopy(DEFAULT_SCENE)
    obstacle = next(
        scene_object
        for scene_object in scene["objects"]
        if scene_object["id"] == "obstacle_block"
    )
    obstacle["pose_xyz"] = [float(value) for value in obstacle_pose_xyz]
    obstacle["size"] = [float(value) for value in obstacle_size_xyz]
    return scene


def static_auxiliary_obstacle(world_path: str) -> List[Dict[str, object]]:
    """Import the parked auxiliary box for static benchmarks, in panda_link0."""
    model = ET.parse(world_path).getroot().find("./world/model[@name='dynamic_obstacle']")
    if model is None:
        return []
    if model.findtext("static", "false").strip() not in ("true", "1"):
        raise ValueError("auxiliary obstacle must be static for static scene import")
    links = model.findall("link")
    if len(links) != 1 or len(links[0].findall("collision")) != 1:
        raise ValueError("auxiliary obstacle requires one link and one box collision")
    collision = links[0].find("collision")
    size = [float(v) for v in collision.findtext("geometry/box/size", "").split()]
    if len(size) != 3 or not all(math.isfinite(v) and v > 0 for v in size):
        raise ValueError("auxiliary obstacle requires a finite positive box size")
    xyz = [0.0, 0.0, -0.72]
    for element in (model, links[0], collision):
        pose = element.find("pose")
        values = [float(v) for v in (pose.text if pose is not None else "0 0 0 0 0 0").split()]
        if (len(values) != 6 or not all(math.isfinite(v) for v in values)
                or any(abs(v) > 1e-9 for v in values[3:])
                or (pose is not None and pose.attrib)):
            raise ValueError("auxiliary obstacle requires axis-aligned, parent-relative poses")
        xyz = [a + b for a, b in zip(xyz, values[:3])]
    return [{"id": "static_auxiliary_obstacle", "type": "box", "size": size,
             "pose_xyz": xyz}]


def sdf_scene(world_path: str, mounting_xacro: str) -> Dict[str, object]:
    """Use the same static collision snapshot as the native MTC profile."""
    from .planning_world import collision_world_scene

    geometry = collision_world_scene(world_path, mounting_xacro)
    return {
        "frame_id": geometry["frame_id"],
        "objects": [dict(box, type="box") for box in geometry["boxes"]]
        + [dict(plane, type="plane") for plane in geometry["planes"]],
        "scene_geometry": geometry,
    }


def merge_mounting_contacts(matrix, contacts):
    """Preserve the existing ACM and grant only explicit mounting pairs."""
    from moveit_msgs.msg import AllowedCollisionEntry

    result = deepcopy(matrix)
    names = result.entry_names
    rows = result.entry_values
    if (
        len(set(names)) != len(names) or len(rows) != len(names)
        or len(result.default_entry_names) != len(result.default_entry_values)
        or len(set(result.default_entry_names)) != len(result.default_entry_names)
        or any(len(row.enabled) != len(names) for row in rows)
        or any(rows[i].enabled[j] != rows[j].enabled[i]
               for i in range(len(names)) for j in range(len(names)))
    ):
        raise ValueError("invalid existing allowed collision matrix")
    for contact in contacts:
        for name in (contact["object"], contact["link"]):
            if name not in names:
                names.append(name)
                for row in rows:
                    row.enabled.append(False)
                rows.append(AllowedCollisionEntry(enabled=[False] * len(names)))
        a, b = names.index(contact["object"]), names.index(contact["link"])
        rows[a].enabled[b] = rows[b].enabled[a] = True
    return result


def scene_message(scene: Dict[str, object], include_target: bool = False):
    """Encode box/plane poses without changing legacy collision geometry."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from shape_msgs.msg import Plane, SolidPrimitive

    message = PlanningScene()
    message.is_diff = True
    message.robot_state.is_diff = True
    for item in scene["objects"]:
        if item["id"] == "target_cube" and not include_target:
            continue
        obj = CollisionObject()
        obj.id = item["id"]
        obj.header.frame_id = scene["frame_id"]
        obj.operation = CollisionObject.ADD
        obj.pose.orientation.w = 1.0
        pose = Pose()
        pose.orientation.w = 1.0
        pose.position.x, pose.position.y, pose.position.z = item["pose_xyz"]
        if item["type"] == "box":
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [float(value) for value in item["size"]]
            obj.primitives = [primitive]
            obj.primitive_poses = [pose]
        elif item["type"] == "plane":
            plane = Plane()
            plane.coef = [float(value) for value in item["coefficients"]]
            obj.planes = [plane]
            obj.plane_poses = [pose]
        else:
            raise ValueError(f'unsupported scene shape: {item["type"]}')
        message.world.collision_objects.append(obj)
    return message


def unique_static_scene_authority(node):
    """Observe one MoveIt owner for both services; this is not RPC authentication."""
    owner = ("move_group", "/")
    expected = {
        "/apply_planning_scene": ["moveit_msgs/srv/ApplyPlanningScene"],
        "/get_planning_scene": ["moveit_msgs/srv/GetPlanningScene"],
    }
    if node.get_node_names_and_namespaces().count(owner) != 1:
        return False
    from rclpy.impl.implementation_singleton import rclpy_implementation as rcl

    try:
        services = dict(node.get_service_names_and_types_by_node(*owner))
    except rcl.NodeNameNonExistentError:
        return False
    return (
        all(services.get(name) == types and node.count_services(name) == 1
            for name, types in expected.items())
        and node.get_node_names_and_namespaces().count(owner) == 1
    )


class StaticSceneBootstrap:
    """Apply the guarded workcell once and verify it on the MoveIt authority."""

    RESPONSE_TIMEOUT_S = 2.0

    def __init__(self, scene, read_client, apply_client, deadline, *, unique_authority=None):
        self.scene = scene
        self.read_client = read_client
        self.apply_client = apply_client
        self.deadline = deadline
        self.phase = "baseline"
        self.future = None
        self.sent_at = None
        self.update = None
        self.unique_authority = unique_authority
        self.original_owner_unique = False
        self.unacknowledged_apply = None
        self.baseline_scene = None
        self.expected_scene = None
        self.apply_disposition = None

    def acknowledge(self, response):
        if response is None or not response.success:
            raise ValueError("MoveIt rejected the static scene application")
        self.apply_disposition = "acknowledged"
        self.phase = "readback"

    def poll(self, now):
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
        from .start_scene_admission import canonical_acm, static_objects

        if self.phase == "ready":
            return True
        writing = self.phase == "apply"
        client = self.apply_client if writing else self.read_client
        if now >= self.deadline:
            if self.future is not None and not self.future.done():
                client.remove_pending_request(self.future)
            if self.unacknowledged_apply is not None and not self.unacknowledged_apply.done():
                self.apply_client.remove_pending_request(self.unacknowledged_apply)
            raise TimeoutError(f"MoveIt scene readiness timed out during {self.phase}")
        if self.phase == "reconcile" and self.unacknowledged_apply.done():
            if self.future is not None and not self.future.done():
                self.read_client.remove_pending_request(self.future)
            self.future = None
            response = self.unacknowledged_apply.result()
            self.unacknowledged_apply = None
            self.acknowledge(response)
            return False
        if self.future is not None and not self.future.done():
            if now - self.sent_at < self.RESPONSE_TIMEOUT_S:
                return False
            if writing:
                # Keep the original reply eligible; resolve ambiguity with reads, never another write.
                self.unacknowledged_apply, self.future = self.future, None
                self.phase = "reconcile"
                return False
            client.remove_pending_request(self.future)
            self.future = None
        if self.future is None:
            if client.service_is_ready():
                request = ApplyPlanningScene.Request(scene=self.update) if writing else GetPlanningScene.Request()
                if writing:
                    self.original_owner_unique = self.unique_authority is not None and self.unique_authority()
                else:
                    request.components.components = 1023
                self.future = client.call_async(request)
                self.sent_at = now
            return False
        response = self.future.result()
        self.future = None
        if response is None:
            raise ValueError(f"MoveIt scene bootstrap returned no response in {self.phase}")
        if writing:
            self.acknowledge(response)
            return False
        active = response.scene
        geometry = self.scene["scene_geometry"]
        if (active.is_diff or active.robot_state.is_diff or not active.robot_model_name
                or active.robot_state.attached_collision_objects or active.world.octomap.octomap.data):
            raise ValueError("static bootstrap requires a full scene without attached objects or an octomap")
        has_geometry = bool(active.world.collision_objects)
        if has_geometry or self.phase == "readback":
            static_objects(active, geometry)
        shape_and_permissions = (active.robot_model_name, has_geometry, canonical_acm(active.allowed_collision_matrix))
        if self.phase == "baseline":
            self.update = scene_message(self.scene)
            self.update.allowed_collision_matrix = merge_mounting_contacts(
                active.allowed_collision_matrix, geometry["mounting_contacts"])
            self.baseline_scene = shape_and_permissions
            self.expected_scene = (active.robot_model_name, True, canonical_acm(self.update.allowed_collision_matrix))
            self.phase = "apply"
            return False
        if active.robot_model_name != self.baseline_scene[0]:
            raise ValueError("static scene readback uses another robot model")
        if self.phase == "reconcile" and shape_and_permissions == self.baseline_scene:
            return False
        if shape_and_permissions != self.expected_scene:
            raise ValueError("static scene mounting permissions did not read back after application")
        if self.phase == "reconcile":
            if not self.original_owner_unique or not self.unique_authority():
                raise ValueError("static scene apply reply is missing and MoveIt authority is ambiguous")
            self.apply_client.remove_pending_request(self.unacknowledged_apply)
            self.unacknowledged_apply = None
            self.apply_disposition = "readback_after_ack_timeout"
        self.phase = "ready"
        return True


def main(args: List[str] | None = None) -> None:
    rclpy = require_ros2()
    from rclpy.executors import ExternalShutdownException
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    class SceneManager(Node):
        def __init__(self) -> None:
            super().__init__("scene_manager")
            self.declare_parameter("publish_moveit_scene", True)
            self.declare_parameter("include_target_collision", False)
            self.declare_parameter("static_environment_world", "")
            self.declare_parameter("scene_profile", "simplified")
            self.declare_parameter("collision_world_path", "")
            self.declare_parameter("robot_mounting_xacro", "")
            self.declare_parameter("scene_readiness_timeout_s", 45.0)
            self.declare_parameter("guard_static_scene_bootstrap", False)
            self.declare_parameter("obstacle_x", 0.42)
            self.declare_parameter("obstacle_y", 0.30)
            self.declare_parameter("obstacle_z", 0.09)
            self.declare_parameter("obstacle_size_x", 0.12)
            self.declare_parameter("obstacle_size_y", 0.12)
            self.declare_parameter("obstacle_size_z", 0.18)
            self.publish_moveit_scene = bool(self.get_parameter("publish_moveit_scene").value)
            self.include_target_collision = bool(self.get_parameter("include_target_collision").value)
            guarded = bool(self.get_parameter("guard_static_scene_bootstrap").value)
            self.scene = configured_scene(
                [
                    self.get_parameter("obstacle_x").value,
                    self.get_parameter("obstacle_y").value,
                    self.get_parameter("obstacle_z").value,
                ],
                [
                    self.get_parameter("obstacle_size_x").value,
                    self.get_parameter("obstacle_size_y").value,
                    self.get_parameter("obstacle_size_z").value,
                ],
            )

            static_world = str(self.get_parameter("static_environment_world").value)
            profile = str(self.get_parameter("scene_profile").value)
            self.mounting_contacts = []
            self.mount_future = None
            self.mount_client = None
            timeout = float(self.get_parameter("scene_readiness_timeout_s").value)
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("scene readiness timeout must be finite/positive")
            self.mount_deadline = time.monotonic() + timeout
            if guarded and (profile != "gazebo_world" or not self.publish_moveit_scene or self.include_target_collision):
                raise ValueError("guarded static bootstrap requires the SDF world without the task target")
            if profile == "gazebo_world":
                from pathlib import Path

                collision_world = str(
                    self.get_parameter("collision_world_path").value
                )
                xacro = str(self.get_parameter("robot_mounting_xacro").value)
                if not collision_world or not xacro:
                    raise ValueError("exact scene requires world and mounting")
                if (static_world and Path(static_world).resolve()
                        != Path(collision_world).resolve()):
                    raise ValueError("conflicting static collision worlds")
                self.scene = sdf_scene(collision_world, xacro)
                self.mounting_contacts = self.scene["scene_geometry"][
                    "mounting_contacts"
                ]
                self.mount_client = self.create_client(
                    GetPlanningScene, "/get_planning_scene"
                )
            elif profile != "simplified":
                raise ValueError(f"unsupported scene profile: {profile}")
            elif static_world:
                self.scene["objects"].extend(static_auxiliary_obstacle(static_world))
            self.description_publisher = self.create_publisher(String, "/planning_scene_description", 10)
            self.planning_scene_publisher = self.create_publisher(PlanningScene, "/planning_scene", 10)
            self.bootstrap = None
            if guarded:
                apply_client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
                self.bootstrap = StaticSceneBootstrap(
                    self.scene, self.mount_client, apply_client, self.mount_deadline,
                    unique_authority=lambda: unique_static_scene_authority(self),
                )
                self.bootstrap_timer = self.create_timer(.1, self.poll_bootstrap)
            self.timer = self.create_timer(1.0, self.publish_scene)
            self.get_logger().info(
                "Scene manager publishing tabletop scene. "
                f"publish_moveit_scene={self.publish_moveit_scene}, "
                f"include_target_collision={self.include_target_collision}, guarded_bootstrap={guarded}"
            )

        def poll_bootstrap(self) -> None:
            if self.bootstrap.poll(time.monotonic()):
                self.bootstrap_timer.cancel()
                self.create_service(Trigger, STATIC_SCENE_READY, self.static_scene_ready)
                self.get_logger().info("Static scene and mounting permissions verified on the MoveIt authority")
                self.get_logger().info(f"Static scene apply disposition: {self.bootstrap.apply_disposition}")

        def static_scene_ready(self, request, response):
            response.success = True
            response.message = "startup static scene verified"
            return response

        def publish_scene(self) -> None:
            message = String()
            message.data = json.dumps(self.scene)
            self.description_publisher.publish(message)
            if self.publish_moveit_scene and self.bootstrap is None:
                scene = scene_message(self.scene, self.include_target_collision)
                if self.mounting_contacts:
                    if time.monotonic() >= self.mount_deadline:
                        raise TimeoutError("MoveIt scene mounting readiness timed out")
                    if self.mount_future is None:
                        if self.mount_client.service_is_ready():
                            request = GetPlanningScene.Request()
                            request.components.components = (
                                PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
                            )
                            self.mount_future = self.mount_client.call_async(
                                request
                            )
                        return
                    if not self.mount_future.done():
                        return
                    response = self.mount_future.result()
                    scene.allowed_collision_matrix = merge_mounting_contacts(
                        response.scene.allowed_collision_matrix,
                        self.mounting_contacts,
                    )
                    # Merge once; later diffs must not restore stale task ACMs.
                    self.mounting_contacts = []
                self.planning_scene_publisher.publish(scene)

    rclpy.init(args=args)
    node = SceneManager()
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
