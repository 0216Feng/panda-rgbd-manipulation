#!/usr/bin/env python3
"""Read back the auxiliary box from MoveIt without commanding robot motion."""

import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

from check_ros_graph_smoke import stop_launch


def exact_scene_readback(scene, expected):
    """Normalize actual MoveIt shapes and require narrow mount permission."""
    from panda_manipulation.planning_world import scene_geometry_matches

    expected_ids = {
        obj["id"] for key in ("boxes", "planes") for obj in expected[key]
    }
    objects = scene.world.collision_objects
    if (len(objects) != len(expected_ids)
            or {obj.id for obj in objects} != expected_ids):
        raise ValueError("world object ids/count do not match SDF")
    loaded = {obj.id: obj for obj in objects}
    actual = deepcopy(expected)
    for key in ("boxes", "planes"):
        for index, item in enumerate(expected[key]):
            obj = loaded[item["id"]]
            if obj.header.frame_id != "world" or obj.meshes:
                raise ValueError("expected world-mounted primitive geometry")
            shapes = obj.primitives if key == "boxes" else obj.planes
            poses = obj.primitive_poses if key == "boxes" else obj.plane_poses
            unused = obj.planes if key == "boxes" else obj.primitives
            if len(shapes) != 1 or len(poses) != 1 or unused:
                raise ValueError("loaded collision shape count differs")
            for rotation in (obj.pose.orientation, poses[0].orientation):
                values = (rotation.x, rotation.y, rotation.z, rotation.w)
                if (not all(math.isfinite(value) for value in values)
                        or any(abs(v) > 1e-8 for v in values[:3])
                        or abs(abs(rotation.w) - 1.0) > 1e-8):
                    raise ValueError("loaded collision rotation differs")
            point, origin = poses[0].position, obj.pose.position
            position = [point.x + origin.x, point.y + origin.y,
                        point.z + origin.z]
            actual[key][index]["pose_xyz"] = [
                a - b for a, b in zip(
                    position, expected["base_translation_world"])
            ]
            if key == "boxes":
                if shapes[0].type != shapes[0].BOX:
                    raise ValueError("loaded collision box type differs")
                actual[key][index]["size"] = [
                    float(value) for value in shapes[0].dimensions]
            else:
                actual[key][index]["coefficients"] = [
                    float(value) for value in shapes[0].coef]
    if not scene_geometry_matches(actual, expected):
        raise ValueError("loaded collision geometry differs from frozen SDF")
    matrix = scene.allowed_collision_matrix
    if (len(matrix.entry_values) != len(matrix.entry_names)
            or len(set(matrix.entry_names)) != len(matrix.entry_names)
            or any(len(row.enabled) != len(matrix.entry_names)
                   for row in matrix.entry_values)):
        raise ValueError("malformed readback collision matrix")
    for contact in expected["mounting_contacts"]:
        a = matrix.entry_names.index(contact["object"])
        b = matrix.entry_names.index(contact["link"])
        if not (matrix.entry_values[a].enabled[b]
                and matrix.entry_values[b].enabled[a]):
            raise ValueError("mounting contact permission missing")
        for index, name in enumerate(matrix.entry_names):
            if name != contact["link"] and (
                matrix.entry_values[a].enabled[index]
                or matrix.entry_values[index].enabled[a]
            ):
                raise ValueError("mounting permission is broader than one pair")
        if any(matrix.default_entry_values):
            raise ValueError("broad default collision permission is present")
    return actual


def service_call(executor, client, request, deadline):
    """Bound service discovery and completion by the trial wall deadline."""
    while not client.service_is_ready() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
    if not client.service_is_ready():
        raise RuntimeError("scene probe service unavailable")
    future = client.call_async(request)
    while not future.done() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
    if not future.done():
        raise RuntimeError("scene probe service timed out")
    return future.result()


def verify_exact_probes(node, executor, scene, expected, deadline, reference):
    """Check actual robot mounting, installed meshes and floor contacts."""
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    from moveit_msgs.srv import GetPositionFK, GetStateValidity
    from rcl_interfaces.srv import GetParameters
    from shape_msgs.msg import SolidPrimitive
    from panda_manipulation.planning_world import (
        planning_model_manifest, scene_geometry_matches,
    )

    fk = GetPositionFK.Request()
    fk.header.frame_id = "world"
    fk.fk_link_names = ["panda_link0"]
    fk.robot_state = scene.robot_state
    response = service_call(executor, node.create_client(
        GetPositionFK, "/compute_fk"), fk, deadline)
    if response.error_code.val != 1 or len(response.pose_stamped) != 1:
        raise ValueError("mounted robot FK unavailable")
    pose = response.pose_stamped[0].pose
    mounting_xyz = [pose.position.x, pose.position.y, pose.position.z]
    q = pose.orientation
    if (not scene_geometry_matches(mounting_xyz, expected["base_translation_world"])
            or not scene_geometry_matches([q.x, q.y, q.z, q.w], [0., 0., 0., 1.])):
        raise ValueError("actual robot mounting differs from SDF conversion")
    request = GetParameters.Request(names=["robot_description"])
    parameters = service_call(executor, node.create_client(
        GetParameters, "/move_group/get_parameters"), request, deadline)
    if len(parameters.values) != 1 or not parameters.values[0].string_value:
        raise ValueError("live MoveIt robot description unavailable")
    model = planning_model_manifest(
        {"robot_description": parameters.values[0].string_value},
        get_package_share_directory("moveit_resources_panda_description"),
    )
    model_match = None
    if reference is not None:
        model_match = all(model[key] == reference[key] for key in (
            "collision_urdf_sha256", "collision_mesh_files"))
        if not model_match:
            raise ValueError("live collision URDF/meshes differ from reference")
    observations = []
    client = node.create_client(GetStateValidity, "/check_state_validity")
    for plane in expected["planes"]:
        for distance in (-0.05, -0.005, 0.005, 0.05):
            request = GetStateValidity.Request()
            request.robot_state = deepcopy(scene.robot_state)
            request.robot_state.is_diff = True
            body = AttachedCollisionObject()
            body.link_name = "panda_link0"
            body.touch_links = ["panda_link0"]
            body.object.id = "diagnostic_ground_probe"
            body.object.header.frame_id = "panda_link0"
            body.object.operation = CollisionObject.ADD
            body.object.pose.orientation.w = 1.0
            shape = SolidPrimitive(type=SolidPrimitive.SPHERE,
                                   dimensions=[0.01])
            pose = Pose()
            pose.orientation.w = 1.0
            xyz = [a + distance * b for a, b in zip(
                plane["pose_xyz"], plane["coefficients"][:3])]
            pose.position.x, pose.position.y, pose.position.z = xyz
            body.object.primitives = [shape]
            body.object.primitive_poses = [pose]
            request.robot_state.attached_collision_objects.append(body)
            response = service_call(executor, client, request, deadline)
            contact = any({c.contact_body_1, c.contact_body_2} == {
                plane["id"], body.object.id} for c in response.contacts)
            observations.append({"plane": plane["id"], "distance_m": distance,
                                 "collision": contact})
            if contact != (abs(distance) < 0.01):
                raise ValueError("loaded floor collision probe differs")
    return {"robot_mounting_world": mounting_xyz,
            "live_collision_model": {key: model[key] for key in (
                "collision_urdf_sha256", "collision_mesh_files")},
            "reference_collision_model_match": model_match,
            "planning_configuration_compared": False,
            "plane_probes": observations, "all_probes_passed": True}


def verify_virtual_fingers(node, executor, deadline):
    """Exercise live whole-robot checks, including a blocked-finger control."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AttachedCollisionObject, RobotState
    from moveit_msgs.srv import GetPositionFK, GetStateValidity
    from shape_msgs.msg import SolidPrimitive
    from panda_manipulation.geometry import Quaternion, Vector3, rotate_vector
    from panda_manipulation.pick_plan_pipeline import (
        PANDA_ARM_JOINTS, PANDA_FINGER_JOINTS, virtual_gripper_samples,
    )

    names, samples = virtual_gripper_samples(
        PANDA_ARM_JOINTS + PANDA_FINGER_JOINTS,
        [0., -0.785, 0., -2.356, 0., 1.571, 0.785, 0.024, 0.024], 0.035,
    )
    client = node.create_client(GetStateValidity, "/check_state_validity")
    state = RobotState()
    state.is_diff = True
    state.joint_state.name = names
    for positions in samples:
        state.joint_state.position = positions
        request = GetStateValidity.Request(robot_state=deepcopy(state), group_name="")
        if not service_call(executor, client, request, deadline).valid:
            raise ValueError("unblocked explicit finger sweep was rejected")
    fk = GetPositionFK.Request()
    fk.header.frame_id = "world"
    fk.fk_link_names = ["panda_leftfinger"]
    fk.robot_state = deepcopy(state)
    response = service_call(executor, node.create_client(GetPositionFK, "/compute_fk"), fk, deadline)
    if response.error_code.val != 1 or len(response.pose_stamped) != 1:
        raise ValueError("explicit finger FK unavailable")
    pose = deepcopy(response.pose_stamped[0].pose)
    q = pose.orientation
    offset = rotate_vector(Vector3(0., 0., 0.03), Quaternion(q.x, q.y, q.z, q.w))
    for axis in ("x", "y", "z"):
        setattr(pose.position, axis, getattr(pose.position, axis) + getattr(offset, axis))
    body = AttachedCollisionObject()
    body.link_name = "panda_link0"
    body.touch_links = ["panda_link0"]
    body.object.id = "_virtual_gripper_probe"
    body.object.header.frame_id = "world"
    body.object.operation = body.object.ADD
    body.object.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.02])]
    body.object.primitive_poses = [pose]
    request = GetStateValidity.Request(robot_state=deepcopy(state), group_name="")
    request.robot_state.attached_collision_objects = [body]
    blocked = service_call(executor, client, request, deadline)
    contacts = [[item.contact_body_1, item.contact_body_2] for item in blocked.contacts]
    finger_contact = any(body.object.id in pair and
                         any(link in pair for link in ("panda_leftfinger", "panda_rightfinger"))
                         for pair in contacts)
    if blocked.valid or not finger_contact:
        raise ValueError(f"blocked finger negative control was not rejected: {contacts}")
    return {"execution_performed": False, "joint_names": names,
            "initial_positions": samples[0], "open_positions": samples[-1],
            "validated_unblocked_samples": len(samples), "max_finger_step_m": 0.001,
            "blocked_control_valid": False, "blocked_contacts": contacts,
            "probe_scope": "request_only_attached_sphere_no_scene_mutation"}


def remove_scene_probe(writer, executor, body, initial_acm, deadline):
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene

    cleanup = ApplyPlanningScene.Request()
    cleanup.scene.is_diff = cleanup.scene.robot_state.is_diff = True
    body.object.operation = CollisionObject.REMOVE
    cleanup.scene.robot_state.attached_collision_objects = [body]
    cleanup.scene.allowed_collision_matrix = initial_acm
    if not service_call(executor, writer, cleanup, deadline).success:
        raise RuntimeError("diagnostic attachment cleanup rejected")
    # MoveIt detaching a body reintroduces it into the world. Remove that copy too.
    world_cleanup = ApplyPlanningScene.Request()
    world_cleanup.scene.is_diff = True
    world_cleanup.scene.world.collision_objects = [CollisionObject(
        id=body.object.id, operation=CollisionObject.REMOVE)]
    if not service_call(executor, writer, world_cleanup, deadline).success:
        raise RuntimeError("diagnostic world-copy cleanup rejected")


def verify_trajectory_clearance(node, executor, deadline, expected):
    """Exercise native distance, including real two-sided plane/attached geometry."""
    from copy import deepcopy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from panda_manipulation_cpp.srv import EvaluateTrajectoryClearance
    from shape_msgs.msg import SolidPrimitive
    from trajectory_msgs.msg import JointTrajectoryPoint

    client = node.create_client(
        EvaluateTrajectoryClearance, "/evaluate_trajectory_clearance")
    request = EvaluateTrajectoryClearance.Request()
    request.group_name = ""
    trajectory = request.trajectory.joint_trajectory
    trajectory.joint_names = [f"panda_joint{i}" for i in range(1, 8)] + [
        "panda_finger_joint1", "panda_finger_joint2"]
    point = JointTrajectoryPoint()
    point.positions = [0., -0.785, 0., -2.356, 0., 1.571, 0.785, 0.035, 0.035]
    trajectory.points = [point]

    def evaluate(query=request):
        response = service_call(executor, client, query, min(deadline, time.monotonic() + 10))
        if not response.success:
            raise ValueError(f"native clearance probe failed: {response.message}")
        if not all(math.isfinite(value) for value in (
                response.minimum_clearance_m, response.unfiltered_minimum_clearance_m)):
            raise ValueError("native clearance probe returned nonfinite distances")
        if not all((response.robot_link, response.world_object,
                    response.unfiltered_robot_link, response.unfiltered_world_object)):
            raise ValueError("native clearance probe omitted the closest pair")
        return response

    response = evaluate()
    only_floor = deepcopy(request)
    only_floor.excluded_world_objects = [box["id"] for box in expected["boxes"]]
    floor = evaluate(only_floor)
    if floor.world_object != "ground_plane" or floor.minimum_clearance_m <= 0:
        raise ValueError("filtered plane-only clearance was not measured")

    reader = node.create_client(GetPlanningScene, "/get_planning_scene")
    writer = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    query = GetPlanningScene.Request()
    query.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                  | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
                                  | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
    initial = service_call(executor, reader, query, deadline).scene
    body = AttachedCollisionObject(link_name="panda_link0", touch_links=["panda_link0"])
    body.object.id = "_native_plane_distance_probe"
    if any(item.object.id == body.object.id for item in initial.robot_state.attached_collision_objects):
        raise ValueError("native distance probe already exists")
    body.object.header.frame_id = "world"
    body.object.operation = CollisionObject.ADD
    body.object.pose.orientation.w = 1.0
    body.object.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01])]
    pose = Pose()
    pose.orientation.w = 1.0
    pose.position.x, pose.position.y = 2., 2.
    body.object.primitive_poses = [pose]
    plane_cases = []
    try:
        for center in (-0.05, -0.005, 0.005, 0.05):
            body.object.primitive_poses[0].position.z = center
            mutation = ApplyPlanningScene.Request()
            mutation.scene.is_diff = mutation.scene.robot_state.is_diff = True
            mutation.scene.robot_state.attached_collision_objects = [deepcopy(body)]
            if not service_call(executor, writer, mutation, deadline).success:
                raise ValueError("native plane probe attachment rejected")
            target = abs(center) - 0.01
            settle = min(deadline, time.monotonic() + 10)
            while time.monotonic() < settle:
                observed = evaluate(only_floor)
                if (observed.robot_link == body.object.id
                        and observed.world_object == "ground_plane"
                        and abs(observed.minimum_clearance_m - target) < 1e-6):
                    break
                executor.spin_once(timeout_sec=0.1)
            else:
                raise ValueError("native plane/attached-body distance did not match geometry")
            plane_cases.append({"sphere_center_world_z_m": center,
                                "expected_clearance_m": target,
                                "minimum_clearance_m": observed.minimum_clearance_m,
                                "robot_body": observed.robot_link,
                                "world_object": observed.world_object})
    finally:
        remove_scene_probe(writer, executor, body, initial.allowed_collision_matrix, deadline)

    final = service_call(executor, reader, query, deadline).scene
    # Repeated scene publications refresh header timestamps without changing geometry.
    if exact_scene_readback(final, expected) != exact_scene_readback(initial, expected):
        raise ValueError("distance evaluation mutated scene geometry")
    if final.allowed_collision_matrix != initial.allowed_collision_matrix:
        raise ValueError("distance evaluation mutated scene permissions")
    if final.robot_state.attached_collision_objects != initial.robot_state.attached_collision_objects:
        raise ValueError("native plane probe was not completely removed")
    malformed = deepcopy(request)
    malformed.trajectory.joint_trajectory.joint_names[0] = "unknown_joint"
    rejected = service_call(executor, client, malformed, deadline)
    if rejected.success or "unknown or duplicate" not in rejected.message:
        raise ValueError("malformed joint query was not rejected")
    evaluate()
    return {
        "execution_performed": False,
        "joint_names": list(trajectory.joint_names),
        "positions": list(point.positions),
        "minimum_clearance_m": response.minimum_clearance_m,
        "unfiltered_minimum_clearance_m": response.unfiltered_minimum_clearance_m,
        "robot_link": response.robot_link, "world_object": response.world_object,
        "message": response.message,
        "plane_only_clearance_m": floor.minimum_clearance_m,
        "plane_cases": plane_cases, "malformed_request_rejected": True,
        "world_acm_attachments_preserved": True,
    }


def verify_scene_ownership(node, executor, deadline):
    """Keep task attachments and permissions across repeating scene diffs."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import (
        AttachedCollisionObject, CollisionObject, PlanningSceneComponents,
    )
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
    from shape_msgs.msg import SolidPrimitive
    from panda_manipulation.scene_manager import merge_mounting_contacts

    reader = node.create_client(GetPlanningScene, "/get_planning_scene")
    writer = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    query = GetPlanningScene.Request()
    query.components.components = (
        PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
    initial = service_call(executor, reader, query, deadline).scene
    object_id = "diagnostic_task_ownership_probe"
    if any(body.object.id == object_id for body in
           initial.robot_state.attached_collision_objects):
        raise ValueError("task ownership probe already exists")
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = True
    request.scene.robot_state.is_diff = True
    body = AttachedCollisionObject(link_name="panda_link0",
                                   touch_links=["panda_link0"])
    body.object.id = object_id
    body.object.header.frame_id = "panda_link0"
    body.object.operation = CollisionObject.ADD
    body.object.pose.orientation.w = 1.0
    body.object.primitives = [SolidPrimitive(
        type=SolidPrimitive.SPHERE, dimensions=[0.01])]
    pose = Pose()
    pose.orientation.w = 1.0
    pose.position.z = 0.25
    body.object.primitive_poses = [pose]
    request.scene.robot_state.attached_collision_objects = [body]
    request.scene.allowed_collision_matrix = merge_mounting_contacts(
        initial.allowed_collision_matrix,
        [{"object": object_id, "link": "panda_link1"}],
    )
    try:
        if not service_call(executor, writer, request, deadline).success:
            raise ValueError("task ownership attachment rejected")
        wait_until = time.monotonic() + 2.5
        if wait_until >= deadline:
            raise RuntimeError("insufficient time for repeating scene probe")
        while time.monotonic() < wait_until:
            executor.spin_once(timeout_sec=0.1)
        current = service_call(executor, reader, query, deadline).scene
        attached = any(item.object.id == object_id for item in
                       current.robot_state.attached_collision_objects)
        matrix = current.allowed_collision_matrix
        try:
            a = matrix.entry_names.index(object_id)
            b = matrix.entry_names.index("panda_link1")
            allowed = (matrix.entry_values[a].enabled[b]
                       and matrix.entry_values[b].enabled[a])
        except (ValueError, IndexError):
            allowed = False
        if not attached or not allowed:
            raise ValueError("repeating scene diffs erased task-owned state")
        return {"attached_body_preserved": True,
                "task_acm_preserved": True, "observation_wall_s": 2.5}
    finally:
        remove_scene_probe(writer, executor, body, initial.allowed_collision_matrix, deadline)


def verify_payload_diff(node, executor, expected):
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose

    def call(client, request):
        deadline = time.monotonic() + 15
        while not client.service_is_ready() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        if not client.service_is_ready():
            raise RuntimeError("payload probe service unavailable")
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        if not future.done():
            raise RuntimeError("payload probe service timed out")
        return future.result()

    apply_client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    validity_client = node.create_client(GetStateValidity, "/check_state_validity")
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = True
    request.scene.robot_state.is_diff = True
    payload = AttachedCollisionObject()
    payload.link_name = "panda_link0"
    payload.touch_links = ["panda_link0"]
    payload.object.header.frame_id = "panda_link0"
    payload.object.id = "diagnostic_payload_probe"
    payload.object.operation = CollisionObject.ADD
    shape = SolidPrimitive()
    shape.type = SolidPrimitive.BOX
    shape.dimensions = [0.06, 0.06, 0.06]
    pose = Pose()
    pose.orientation.w = 1.0
    pose.position.x, pose.position.y, pose.position.z = expected["pose_xyz"]
    payload.object.primitives = [shape]
    payload.object.primitive_poses = [pose]
    request.scene.robot_state.attached_collision_objects = [payload]
    if not call(apply_client, request).success:
        raise RuntimeError("test payload attachment rejected")
    observations = {}
    for is_diff in (True, False):
        check = GetStateValidity.Request()
        check.robot_state.is_diff = is_diff
        # A full state with no joints is rejected before attached-body handling.
        check.robot_state.joint_state.name = ["panda_joint1"]
        check.robot_state.joint_state.position = [0.0]
        response = call(validity_client, check)
        pairs = [[c.contact_body_1, c.contact_body_2] for c in response.contacts]
        observations[str(is_diff)] = {
            "valid": response.valid, "contacts": pairs,
            "payload_obstacle_contact": any(
                set(pair) == {"diagnostic_payload_probe", expected["id"]}
                for pair in pairs),
        }
    observations["passed"] = (
        observations["True"]["payload_obstacle_contact"]
        and not observations["False"]["payload_obstacle_contact"]
    )
    return observations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--check-payload-diff", action="store_true")
    parser.add_argument("--check-virtual-fingers", action="store_true")
    parser.add_argument("--check-clearance", action="store_true")
    parser.add_argument("--debug-clearance", action="store_true")
    parser.add_argument("--scene-profile", choices=("simplified", "gazebo_world"),
                        default="simplified")
    parser.add_argument("--reference-model-inputs", type=Path)
    parser.add_argument("--timeout-s", type=float, default=90)
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/runs/static_scene_check"))
    args = parser.parse_args()
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error("timeout must be finite and positive")
    exact = args.scene_profile == "gazebo_world"
    if args.reference_model_inputs and not exact:
        parser.error("model comparison requires gazebo_world profile")
    if exact and args.check_payload_diff:
        parser.error("payload-diff diagnostic uses the simplified profile")
    if args.check_virtual_fingers and not exact:
        parser.error("virtual finger control requires gazebo_world profile")
    if args.check_clearance and not exact:
        parser.error("clearance probe requires gazebo_world profile")
    if args.debug_clearance and not args.check_clearance:
        parser.error("debug-clearance requires check-clearance")
    if args.debug_clearance and shutil.which("gdb") is None:
        parser.error("debug-clearance requires locally installed gdb")
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from moveit_msgs.srv import GetPlanningScene
    from moveit_msgs.msg import PlanningSceneComponents
    from panda_manipulation.scene_manager import static_auxiliary_obstacle
    from panda_manipulation.planning_world import collision_world_scene
    from ament_index_python.packages import get_package_share_directory

    world = args.world.resolve(strict=True)
    if exact:
        expected = collision_world_scene(world, Path(get_package_share_directory(
            "panda_manipulation")) / "urdf/panda_gz.urdf.xacro")
    else:
        expected, = static_auxiliary_obstacle(str(world))
    reference = (json.loads(args.reference_model_inputs.read_text())
                 if args.reference_model_inputs else None)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    attempt = Path(tempfile.mkdtemp(prefix="attempt_", dir=args.output_dir)).resolve()
    from run_gazebo_physics_benchmark import benchmark_source_manifest

    manifest = benchmark_source_manifest()
    for path in (Path(__file__), Path(__file__).with_name("check_ros_graph_smoke.py")):
        manifest["files"][path.relative_to(Path(__file__).resolve().parents[1]).as_posix()] = (
            hashlib.sha256(path.read_bytes()).hexdigest())
    combined = hashlib.sha256()
    for path, digest in sorted(manifest["files"].items()):
        combined.update(path.encode() + b"\0" + digest.encode() + b"\n")
    manifest["sha256"] = combined.hexdigest()
    (attempt / "source_manifest.json").write_text(json.dumps(manifest, indent=2))
    domain = 200 + os.getpid() % 30
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node("static_scene_observer", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    client = node.create_client(GetPlanningScene, "/get_planning_scene")
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
               GZ_PARTITION=f"static_scene_{os.getpid()}", ROS_LOG_DIR=str(attempt / "ros_logs"))
    result = {"final_state": "FAILED", "physical_execution_verified": False,
              "scope": "moveit_scene_readback", "expected": expected,
              "reason": "scene readback timed out", "ros_domain_id": domain}
    result.update(scene_profile=args.scene_profile, source_sha256=manifest["sha256"],
                  world_sha256=hashlib.sha256(world.read_bytes()).hexdigest())
    process = None
    started = time.monotonic()
    try:
        with (attempt / "launch.log").open("w") as log:
            launch_prefix = ([
                "--launch-prefix", "gdb --batch -ex run -ex bt --args",
                "--launch-prefix-filter", "trajectory_clearance_server",
            ] if args.debug_clearance else [])
            process = subprocess.Popen(
                ["ros2", "launch", *launch_prefix, "--noninteractive",
                 "panda_manipulation", "moveit_gazebo.launch.py",
                 "gui:=false", "rviz:=false", "run_smoke_test:=false",
                 f"world:={world}", f"static_environment_world:={world}",
                 f"scene_profile:={args.scene_profile}",
                 f"include_target_collision:={str(exact).lower()}"],
                stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            future = None
            while time.monotonic() - started < args.timeout_s:
                executor.spin_once(timeout_sec=0.1)
                if process.poll() is not None:
                    result["reason"] = f"launch exited: {process.returncode}"
                    break
                if future is None and client.service_is_ready():
                    request = GetPlanningScene.Request()
                    request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                    if exact:
                        request.components.components |= (
                            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
                            | PlanningSceneComponents.ROBOT_STATE
                            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
                    future = client.call_async(request)
                if future is not None and future.done():
                    response = future.result()
                    future = None
                    if exact:
                        try:
                            observed = exact_scene_readback(response.scene, expected)
                        except (ValueError, IndexError) as exc:
                            result["reason"] = str(exc)
                            continue
                        result["observed_geometry"] = observed
                        result["probes"] = verify_exact_probes(
                            node, executor, response.scene, expected,
                            started + args.timeout_s, reference)
                        if args.check_virtual_fingers:
                            result["virtual_finger_probe"] = verify_virtual_fingers(
                                node, executor, started + args.timeout_s)
                        if args.check_clearance:
                            result["trajectory_clearance_probe"] = verify_trajectory_clearance(
                                node, executor, started + args.timeout_s, expected)
                        result["ownership_probe"] = verify_scene_ownership(
                            node, executor, started + args.timeout_s)
                        result.update(final_state="SUCCESS",
                                      reason="exact SDF geometry, mounting and floor verified")
                        break
                    for obj in response.scene.world.collision_objects:
                        if obj.id != expected["id"] or len(obj.primitives) != 1 or len(obj.primitive_poses) != 1:
                            continue
                        point = obj.primitive_poses[0].position
                        origin = obj.pose.position
                        rotations = [obj.pose.orientation, obj.primitive_poses[0].orientation]
                        axis_aligned = all(
                            abs(q.x) < 1e-6 and abs(q.y) < 1e-6 and abs(q.z) < 1e-6
                            and abs(abs(q.w) - 1.0) < 1e-6 for q in rotations
                        )
                        actual = {"frame": obj.header.frame_id,
                                  "size": list(obj.primitives[0].dimensions),
                                  "pose_xyz": [point.x + origin.x, point.y + origin.y, point.z + origin.z],
                                  "axis_aligned": axis_aligned,
                                  "primitive_type": obj.primitives[0].type}
                        result["observed"] = actual
                        expected_xyz = list(expected["pose_xyz"])
                        if actual["frame"] == "world":
                            expected_xyz[2] += 0.72
                        if (actual["frame"] in ("panda_link0", "world")
                                and axis_aligned and obj.primitives[0].type == obj.primitives[0].BOX
                                and all(abs(a-b) < 1e-6 for a,b in zip(actual["size"], expected["size"]))
                                and len(actual["size"]) == 3
                                and all(abs(a-b) < 1e-6 for a,b in zip(actual["pose_xyz"], expected_xyz))):
                            result.update(final_state="SUCCESS", reason="MoveIt contains expected auxiliary box")
                    if result["final_state"] == "SUCCESS":
                        if args.check_payload_diff:
                            probe = verify_payload_diff(node, executor, expected)
                            result["payload_diff_probe"] = probe
                            if not probe["passed"]:
                                result.update(final_state="FAILED", reason="payload diff semantics not verified")
                        break
    except Exception as exc:
        result["final_state"] = "FAILED"
        result["reason"] = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            if process is not None:
                stop_launch(process)
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
    result["elapsed_s"] = time.monotonic() - started
    (attempt / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    print(f"Artifacts: {attempt}", flush=True)
    return 0 if result["final_state"] == "SUCCESS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
