#!/usr/bin/env python3
"""Read back the dynamic collision box on a real, planning-only MoveIt graph."""
from __future__ import annotations

from contextlib import contextmanager
from hashlib import sha256
from math import dist, isfinite
from pathlib import Path
import argparse
import json
import os
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
BOX = "dynamic_obstacle_depth"
FRAME = "panda_link0"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def write(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, sort_keys=True, indent=2, allow_nan=False)
        stream.write("\n")


def base_translation(urdf):
    joints = [
        j
        for j in ET.fromstring(urdf).findall("joint")
        if j.find("child") is not None and j.find("child").get("link") == FRAME
    ]
    require(
        len(joints) == 1
        and joints[0].get("type") == "fixed"
        and joints[0].find("parent") is not None
        and joints[0].find("parent").get("link") == "world",
        "ambiguous or moving Panda base",
    )
    origin = joints[0].find("origin")
    require(
        origin is not None and [float(x) for x in origin.attrib["rpy"].split()] == [0.0, 0.0, 0.0],
        "expected an unrotated base",
    )
    values = [float(x) for x in origin.attrib["xyz"].split()]
    require(len(values) == 3 and all(isfinite(v) for v in values), "invalid base translation")
    return values


def geometry(item, translation):
    require(item.id == BOX and item.header.frame_id in (FRAME, "world"), "foreign scene object")
    require(
        len(item.primitives) == len(item.primitive_poses) == 1
        and item.primitives[0].type == item.primitives[0].BOX
        and not item.meshes
        and not item.planes,
        "expected a single box",
    )
    offsets = []
    for pose in (item.pose, item.primitive_poses[0]):
        q = pose.orientation
        require(
            all(isfinite(v) and abs(v) < 1e-8 for v in (q.x, q.y, q.z))
            and abs(abs(q.w) - 1.0) < 1e-8,
            "unexpected rotation",
        )
        offsets.append((pose.position.x, pose.position.y, pose.position.z))
    xyz = [a + b for a, b in zip(*offsets)]
    if item.header.frame_id == "world":
        xyz = [v - a for v, a in zip(xyz, translation)]
    size = list(item.primitives[0].dimensions)
    require(
        len(size) == 3
        and all(isfinite(v) and v > 0 for v in size)
        and all(isfinite(v) for v in xyz),
        "invalid geometry",
    )
    return dict(center=xyz, size=size, observed_frame=item.header.frame_id)


def compare(observed, prediction):
    require(
        prediction["state"] == "TRACKING"
        and prediction["cluster_points"] > 0
        and prediction["frame_id"] == FRAME,
        "missing independent cluster",
    )
    for key in ("center", "size"):
        values = prediction["predicted_" + key]
        require(
            len(values) == len(observed[key]) == 3 and dist(observed[key], values) < 1e-6,
            "scene mismatch: " + key,
        )


def state_id(fields):
    # Hash the complete ROS fields. CDR alignment bytes are not joint-state fields.
    return sha256(
        json.dumps(fields, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    ).hexdigest()


def validate_result(result):
    require(
        result["state"] == "PASS"
        and result["moveit_authority_verified"] is True
        and result["allow_trajectory_execution"] is False
        and result["synthetic_points"] is True
        and result["physical_credit"] == result["motion_commands"] == 0,
        "scene check scope changed",
    )
    require(result["exit_codes"] == {"move_group": 0, "tracker": 0}, "unclean process exit")
    records = result["scenes"]
    require(
        len(records) == 3 and [r["stage"] for r in records] == ["clear", "blocked", "moved"],
        "expected ordered controls",
    )
    require(
        len({r["joint_state_sha256"] for r in records}) == 1
        and len(records[0]["joint_state_sha256"]) == 64,
        "different joint states",
    )
    for r, valid in zip(records, [True, False, True]):
        require(r["valid"] is valid, "wrong state validity")
        if valid:
            require(not r["contacts"], "unexpected contact in valid state")
        else:
            require(
                bool(r["contacts"])
                and all(
                    len(pair) == 2
                    and BOX in pair
                    and any(name.startswith("panda_") for name in pair)
                    for pair in r["contacts"]
                ),
                "collision unrelated to tracked box",
            )
    require(records[0]["geometry"] is None, "initial scene already occupied")
    for row, y in zip(records[1:], [0.0, 0.42]):
        box = row["geometry"]
        require(
            box["observed_frame"] in (FRAME, "world")
            and dist(box["center"], [0.37, y, 0.15]) < 0.02
            and dist(box["size"], [0.12, 0.24, 0.30]) < 1e-6,
            "unexpected obstacle position or size",
        )


def verify_files(folder):
    read = lambda name: json.loads((folder / name).read_bytes())
    result = read("terminal.json")
    validate_result(result)
    require(read("exit.json") == result["exit_codes"], "exit mismatch")
    require(
        sha256((folder / "parameters.yaml").read_bytes()).hexdigest()
        == result["parameters_sha256"],
        "parameters changed",
    )
    require(read("no-cluster.json")["first"]["roi_points"] == 0, "missing empty sensor control")
    for row in result["scenes"]:
        require(row == read(row["stage"] + ".json"), "original control changed")
        require(
            row["joint_state_sha256"] == state_id(read(row["stage"] + "-robot.json")),
            "source robot state changed",
        )
        if row["geometry"]:
            compare(row["geometry"], read(row["stage"] + "-detection.json"))
    return result


@contextmanager
def start(command, directory, name, exits):
    with (directory / (name + ".log")).open("xb") as log:
        proc = subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                exits[name] = proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
                exits[name] = "forced"


def check(out, exits, *, extension=None):
    import yaml
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from moveit_configs_utils import MoveItConfigsBuilder
    from moveit_msgs.srv import GetPositionIK, GetPlanningScene, GetStateValidity
    from moveit_msgs.msg import PlanningSceneComponents
    from rclpy.serialization import serialize_message, deserialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    from std_msgs.msg import Header, String
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32

    py, cpp = (
        Path(get_package_prefix(p)).resolve()
        for p in ("panda_manipulation", "panda_manipulation_cpp")
    )
    require(
        py == ROOT / "install/panda_manipulation"
        and cpp == ROOT / "install/panda_manipulation_cpp",
        "foreign package prefix",
    )
    exe = cpp / "lib/panda_manipulation_cpp/move_group_lifecycle"
    model = py / "share/panda_manipulation/urdf/panda_gz.urdf.xacro"
    cfg = (
        MoveItConfigsBuilder("panda", package_name="moveit_resources_panda_moveit_config")
        .robot_description(file_path=str(model))
        .robot_description_semantic(file_path="config/panda.srdf")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
        .to_dict()
    )
    cfg.update(
        allow_trajectory_execution=False,
        use_sim_time=False,
        disable_capabilities="move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupMoveAction",
    )
    translation = base_translation(cfg["robot_description"])
    params = out / "parameters.yaml"
    params.write_text(yaml.safe_dump({"/move_group": {"ros__parameters": cfg}}), encoding="utf-8")
    ns = "/scene_probe_" + uuid.uuid4().hex
    rclpy.init(args=[])
    node = rclpy.create_node("scene_probe", namespace=ns)
    clients = {}
    for name, service in [
        ("compute_ik", GetPositionIK),
        ("get_planning_scene", GetPlanningScene),
        ("check_state_validity", GetStateValidity),
    ]:
        clients[name] = node.create_client(service, ns + "/" + name)
    points = node.create_publisher(PointCloud2, ns + "/points", 10)
    tracks = []
    empty = []

    def observe(msg):
        value = json.loads(msg.data)
        (empty if value.get("state") == "NO_CLUSTER" else tracks).append(value)

    node.create_subscription(String, ns + "/tracking", observe, 10)
    remap = [
        "-r",
        "/planning_scene:=" + ns + "/scene",
        "-r",
        "/joint_states:=" + ns + "/joints",
        "-r",
        "/tf:=" + ns + "/tf",
        "-r",
        "/tf_static:=" + ns + "/tf_static",
    ]
    services = [arg for name in clients for arg in ("-r", "/" + name + ":=" + ns + "/" + name)]
    move = [str(exe), "--ros-args", "--params-file", str(params), *remap, *services]
    tracker = [
        str(py / "lib/panda_manipulation/depth_obstacle_tracker"),
        "--ros-args",
        *remap,
        "-r",
        "/dynamic_obstacle_detection:=" + ns + "/tracking",
        "-r",
        "/dynamic_obstacle_pose:=" + ns + "/pose",
        "-r",
        "/trajectory_safety_event:=" + ns + "/idle",
        "-p",
        "points_topic:=" + ns + "/points",
        "-p",
        "collision_padding_m:=0.06",
        "-p",
        "publish_period_s:=0.05",
        "-p",
        "smoothing_alpha:=1.0",
    ]
    records = []
    try:
        with start(move, out, "move_group", exits) as server, start(
            tracker, out, "tracker", exits
        ) as camera:

            def spin(test, seconds, stage):
                expiry = time.monotonic() + seconds
                while not test():
                    require(
                        server.poll() is None and camera.poll() is None,
                        "observer exited at " + stage,
                    )
                    require(time.monotonic() < expiry, "timeout at " + stage)
                    rclpy.spin_once(node, timeout_sec=0.02)

            def call(name, request):
                require(node.count_services(ns + "/" + name) == 1, "ambiguous " + name)
                future = clients[name].call_async(request)
                spin(future.done, 3.0, name)
                return future.result()

            spin(
                lambda: all(c.service_is_ready() for c in clients.values())
                and points.get_subscription_count() == 1
                and node.count_publishers(ns + "/tracking") == 1
                and node.count_subscribers(ns + "/scene") >= 1,
                18.0,
                "discovery",
            )

            def read_box():
                req = GetPlanningScene.Request()
                req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                world = call("get_planning_scene", req).scene.world
                matches = [item for item in world.collision_objects if item.id == BOX]
                require(len(matches) <= 1, "duplicate obstacle")
                return geometry(matches[0], translation) if matches else None

            ik = GetPositionIK.Request()
            q = ik.ik_request
            q.group_name = "panda_arm"
            q.ik_link_name = "panda_hand"
            q.pose_stamped.header.frame_id = "world"
            t = q.pose_stamped.pose
            t.position.x = 0.37 + translation[0]
            t.position.y = translation[1]
            t.position.z = 0.22 + translation[2]
            t.orientation.x = 1.0
            q.robot_state.joint_state.name = [f"panda_joint{i}" for i in range(1, 8)]
            q.robot_state.joint_state.position = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
            q.robot_state.is_diff = True
            q.avoid_collisions = True
            q.timeout.sec = 1
            require(read_box() is None, "occupied before the probe")
            solution = call("compute_ik", ik)
            require(
                solution.error_code.val == 1,
                "no validated IK state: " + str(solution.error_code.val),
            )

            original = message_to_ordereddict(solution.solution)
            require(
                len(original["joint_state"]["position"]) >= 7
                and len(original["joint_state"]["name"])
                == len(original["joint_state"]["position"]),
                "missing IK joints",
            )

            def query(stage, box, expected):
                req = GetStateValidity.Request()
                req.robot_state = solution.solution
                req.group_name = "panda_arm"
                fields = message_to_ordereddict(req.robot_state)
                require(fields == original, "IK input drift before request")
                wire = serialize_message(req.robot_state.joint_state)
                require(
                    message_to_ordereddict(
                        deserialize_message(wire, type(req.robot_state.joint_state))
                    )
                    == fields["joint_state"],
                    "joint-state wire roundtrip differs",
                )
                write(out / (stage + "-robot.json"), fields)
                result = call("check_state_validity", req)
                require(
                    message_to_ordereddict(req.robot_state) == fields,
                    "request mutated during check",
                )
                contacts = [[c.contact_body_1, c.contact_body_2] for c in result.contacts]
                record = dict(
                    stage=stage,
                    geometry=box,
                    valid=result.valid,
                    contacts=contacts,
                    joint_state_sha256=state_id(fields),
                    serialized_joint_state_sha256=sha256(wire).hexdigest(),
                )
                records.append(record)
                write(out / (stage + ".json"), record)
                require(result.valid == expected, "wrong collision result at " + stage)
                if not expected:
                    require(
                        any(BOX in pair for pair in contacts),
                        "collision was not attributed to tracked box",
                    )

            query("clear", None, True)
            # Discovery can precede the first actual delivery. Require a measured negative
            # control before issuing either of the two single-shot obstacle observations.
            for attempt in range(1, 13):
                msg = create_cloud_xyz32(
                    Header(frame_id=FRAME, stamp=node.get_clock().now().to_msg()),
                    [(0.8, 0.0, 0.30)] * 120,
                )
                points.publish(msg)
                until = time.monotonic() + 0.15
                while time.monotonic() < until and not empty:
                    rclpy.spin_once(node, timeout_sec=0.01)
                if empty:
                    break
            require(
                empty and empty[0]["roi_points"] == 0 and not tracks and read_box() is None,
                "sensor negative control not observed or scene changed",
            )
            write(out / "no-cluster.json", dict(first=empty[0], sent=attempt))
            if extension is not None:

                def place_box(center):
                    # Duplicate each point for the installed stride-six tracker.
                    cloud = [
                        (center[0] + x * 0.005, center[1] + y * 0.005, 0.30)
                        for x in range(-9, 10)
                        for y in range(-9, 10)
                        for _ in range(6)
                    ]
                    before = len(tracks)
                    points.publish(
                        create_cloud_xyz32(
                            Header(frame_id=FRAME, stamp=node.get_clock().now().to_msg()), cloud
                        )
                    )
                    spin(lambda: len(tracks) > before, 3.0, "crossing observation")
                    until = time.monotonic() + 3
                    while time.monotonic() < until:
                        current = read_box()
                        if current and all(
                            abs(a - b) < 1e-5 for a, b in zip(current["center"], center)
                        ):
                            compare(current, tracks[-1])
                            return current
                        rclpy.spin_once(node, timeout_sec=0.02)
                    raise ValueError("latched obstacle never reached MoveIt")

                extension(call, ik, translation, place_box)

            for label, y in [("blocked", 0.0), ("moved", 0.42)]:
                before = len(tracks)
                cloud = [
                    (0.37 + 0.005 * x, y + 0.005 * j, 0.30)
                    for x in range(-9, 10)
                    for j in range(-9, 10)
                ]
                points.publish(
                    create_cloud_xyz32(
                        Header(frame_id=FRAME, stamp=node.get_clock().now().to_msg()), cloud
                    )
                )
                spin(lambda: len(tracks) > before, 3.0, label + " tracking")
                observed = tracks[-1]
                write(out / (label + "-detection.json"), observed)
                until = time.monotonic() + 3
                current = read_box()
                while not current or abs(current["center"][1] - y) > 0.02:
                    require(time.monotonic() < until, "scene did not adopt " + label)
                    rclpy.spin_once(node, timeout_sec=0.02)
                    current = read_box()
                compare(current, observed)
                query(label, current, label == "moved")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        write(out / "exit.json", exits)
    require(exits == {"move_group": 0, "tracker": 0}, "unclean process exit")
    return dict(
        state="PASS",
        scenes=records,
        moveit_authority_verified=True,
        allow_trajectory_execution=False,
        synthetic_points=True,
        move_group_sha256=sha256(exe.read_bytes()).hexdigest(),
        source_frame=FRAME,
        parameters_sha256=sha256(params.read_bytes()).hexdigest(),
        world_to_base_xyz=translation,
        negative_control_clouds=attempt,
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    out = cli.parse_args().output.resolve()
    if not out.is_relative_to(ROOT / "artifacts/runs") or out.exists():
        cli.error("choose a new directory under artifacts/runs/")
    out.mkdir(parents=True)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(out / "ros"))
    exits = {}
    try:
        result = check(out, exits)
        result.update(exit_codes=exits, physical_credit=0, motion_commands=0)
        validate_result(result)
    except Exception as error:
        result = dict(state="REFUSED", code=type(error).__name__, detail=str(error))
    result.update(exit_codes=exits, physical_credit=0, motion_commands=0)
    write(out / "terminal.json", result)
    print(json.dumps(result, sort_keys=True))
    return 0 if result["state"] == "PASS" else 2


if __name__ == "__main__":
    sys.exit(main())
