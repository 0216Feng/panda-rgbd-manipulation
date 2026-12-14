#!/usr/bin/env python3
"""Run installed observers on isolated synthetic topics. No Gazebo or controller process."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from check_dynamic_evidence import audit, events

ROOT = Path(__file__).resolve().parents[2]
TOPICS = (
    "/dynamic_obstacle_detection",
    "/gazebo/dynamic_obstacle_pose",
    "/dynamic_obstacle_perception_validation",
    "/joint_states",
    "/pick_demo_state",
    "/display_planned_path",
    "/trajectory_safety_event",
    "/dynamic_replan_request",
    "/check_state_validity",
    "/gazebo/target_pose",
    "/pick_plan_result",
    "/gazebo_pick_validation",
    "/camera/depth/points",
    "/planning_scene",
    "/dynamic_obstacle_pose",
    "/dynamic_obstacle_motion",
    "/world/panda_table/set_pose",
    "/tf",
    "/tf_static",
)
OBSERVERS = {
    "depth_obstacle_tracker": ["publish_period_s:=0.05", "collision_padding_m:=0.06"],
    "dynamic_obstacle_controller": ["auto_start:=false", "trigger_step:=never_armed"],
    "trajectory_safety_monitor": ["scene_settle_s:=0.05"],
    "dynamic_obstacle_perception_validator": [
        "required_samples:=8",
        "minimum_tracking_span_m:=0.08",
        "skip_initial_tracking_samples:=5",
    ],
    "gazebo_pick_validator": ["settle_time_s:=0.2"],
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def write(path, payload):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")


def verify_observations(out):
    """Cross-check subscriber records against the installed nodes' stdout."""

    def read(name):
        return json.loads((out / name).read_bytes())

    states = read("exit.json")
    require(
        set(states) == set(OBSERVERS) and all(type(x) is int and x == 0 for x in states.values()),
        "unclean observer shutdown",
    )
    data = read("observations.json")
    scene_log = read("scene-observations.json")
    tracks = scene_log["detections"]
    scenes = scene_log["updates"]
    require(len(scenes) == len(tracks) == 14, "expected 13 cloud updates plus one latch")
    for i, (track, scene) in enumerate(zip(tracks, scenes)):
        require(
            track["predicted_center"] == scene["center"]
            and track["predicted_size"] == scene["size"]
            and track["state"] == "TRACKING",
            "planning scene mismatch",
        )
        require(
            (i < 13 and track["cluster_points"] > 0 and track["source_frame"] == "panda_link0")
            or (
                i == 13 and track["cluster_points"] == 0 and track["source_frame"] == "hazard_latch"
            ),
            "latch cannot replace measured data",
        )
    names = [
        "trajectory_safety_monitor",
        "dynamic_obstacle_perception_validator",
        "gazebo_pick_validator",
    ]
    raw = b"".join((out / (n + ".log")).read_bytes() + b"\n" for n in names)
    source, alerts = events(raw.decode().splitlines())
    require(
        len(alerts) == 1
        and alerts[0] == data[names[0]]
        and source["perception"] == data[names[1]]
        and source["placement"] == data[names[2]],
        "published records differ from observer logs",
    )
    require(
        tracks[12] == alerts[0]["obstacle"] and tracks[13]["center"] == tracks[12]["center"],
        "hazard does not refer to the last measured cluster",
    )
    raw += ("[gazebo_pick_pipeline]: " + json.dumps(data["gazebo_pick_pipeline"]) + "\n").encode()
    replay = audit(raw, samples=8, min_span=0.08, skip=5)
    require(replay["state"] == "CONSISTENT", "raw event replay failed")
    return replay


def run(out):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory, PlanningScene, CollisionObject
    from moveit_msgs.msg import ContactInformation
    from moveit_msgs.srv import GetStateValidity
    from sensor_msgs.msg import JointState, PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import String, Header
    from trajectory_msgs.msg import JointTrajectoryPoint

    prefix = Path(get_package_prefix("panda_manipulation")).resolve()
    require(prefix == ROOT / "install/panda_manipulation", "source the local isolated build")
    route = "/probe_" + uuid.uuid4().hex
    remaps = [a for name in TOPICS for a in ("-r", name + ":=" + route + name)]
    children, results, exits, queries = {}, {}, {}, []
    tracks, scenes = [], []
    rclpy.init(args=[])
    node = rclpy.create_node("dynamic_observer_probe", namespace=route)
    deadline = time.monotonic() + 30

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            require(time.monotonic() < deadline, "timeout waiting for " + str(sorted(results)))
            require(all(c.poll() is None for c in children.values()), "observer exited early")
            rclpy.spin_once(node, timeout_sec=0.01)

    def wait(test):
        while not test():
            spin(0.02)

    def validity(request, response):
        require(request.group_name == "panda_arm", "unexpected planning group")
        queries.append(list(request.robot_state.joint_state.position))
        response.valid = len(queries) == 1
        if not response.valid:
            response.contacts = [
                ContactInformation(
                    contact_body_1="panda_link6", contact_body_2="dynamic_obstacle_depth"
                )
            ]
        return response

    def pose(x, y, z):
        msg = Pose()
        msg.position.x, msg.position.y, msg.position.z = x, y, z
        msg.orientation.w = 1.0
        return msg

    def received(key, message):
        require(key not in results, "duplicate result " + key)
        results[key] = json.loads(message.data)

    def on_scene(message):
        require(message.is_diff and len(message.world.collision_objects) == 1, "unexpected scene")
        box = message.world.collision_objects[0]
        require(
            box.id == "dynamic_obstacle_depth"
            and box.header.frame_id == "panda_link0"
            and box.operation == CollisionObject.ADD
            and len(box.primitives) == len(box.primitive_poses) == 1,
            "wrong collision object",
        )
        p = box.primitive_poses[0].position
        scenes.append(dict(center=[p.x, p.y, p.z], size=list(box.primitives[0].dimensions)))

    def check_observation(index):
        track, scene = tracks[index], scenes[index]
        require(
            track["state"] == "TRACKING"
            and track["predicted_center"] == scene["center"]
            and track["predicted_size"] == scene["size"],
            "scene and detection mismatch",
        )

    try:
        node.create_service(GetStateValidity, route + "/check_state_validity", validity)
        node.create_subscription(PlanningScene, route + "/planning_scene", on_scene, 10)
        node.create_subscription(
            String,
            route + "/dynamic_obstacle_detection",
            lambda m: tracks.append(json.loads(m.data)),
            10,
        )
        topics = {
            "trajectory_safety_monitor": "/trajectory_safety_event",
            "dynamic_obstacle_perception_validator": "/dynamic_obstacle_perception_validation",
            "gazebo_pick_validator": "/gazebo_pick_validation",
            "request": "/dynamic_replan_request",
        }
        for key, topic in topics.items():
            node.create_subscription(String, route + topic, lambda msg, k=key: received(k, msg), 10)
        types = {
            "/joint_states": JointState,
            "/display_planned_path": DisplayTrajectory,
            "/gazebo/dynamic_obstacle_pose": Pose,
            "/gazebo/target_pose": Pose,
            "/pick_plan_result": String,
            "/pick_demo_state": String,
            "/camera/depth/points": PointCloud2,
        }
        pubs = {k: node.create_publisher(t, route + k, 10) for k, t in types.items()}
        for name, params in OBSERVERS.items():
            command = [str(prefix / "lib/panda_manipulation" / name), "--ros-args", *remaps]
            command += [a for p in params for a in ("-p", p)]
            with (out / (name + ".log")).open("xb") as log:
                children[name] = subprocess.Popen(
                    command,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
        wait(
            lambda: all(p.get_subscription_count() >= 1 for p in pubs.values())
            and all(node.count_publishers(route + t) == 1 for t in topics.values())
            and node.count_subscribers(route + "/dynamic_obstacle_detection") == 3
            and node.count_subscribers(route + "/trajectory_safety_event") == 3
            and node.count_publishers(route + "/planning_scene") == 1
        )
        spin(0.3)
        for i in range(13):
            y = -0.2 + i * 0.015
            pubs["/gazebo/dynamic_obstacle_pose"].publish(pose(0.37, y, 0.87))
            spin(0.04)
            points = [
                (0.37 + 0.005 * x, y + 0.005 * dy, 0.30)
                for x in range(-9, 10)
                for dy in range(-9, 10)
            ]
            header = Header(frame_id="panda_link0", stamp=node.get_clock().now().to_msg())
            pubs["/camera/depth/points"].publish(create_cloud_xyz32(header, points))
            wait(lambda: len(scenes) > i and len(tracks) > i)
            check_observation(i)
            require(tracks[i]["cluster_points"] > 0, "no measured cluster")
        wait(lambda: "dynamic_obstacle_perception_validator" in results)
        names = ["panda_joint" + str(i) for i in range(1, 8)]
        pubs["/joint_states"].publish(JointState(name=names, position=[0.0] * 7))
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = names
        for i in range(3):
            point = JointTrajectoryPoint(positions=[i * 0.01] * 7)
            point.time_from_start.nanosec = i * 200000000
            traj.joint_trajectory.points.append(point)
        from panda_manipulation.shared_arm_timing import trajectory_digest

        binding = dict(goal_uuid=[42] * 16, trajectory_sha256=trajectory_digest(traj))
        pubs["/display_planned_path"].publish(DisplayTrajectory(trajectory=[traj]))
        spin(0.1)
        pubs["/pick_demo_state"].publish(
            String(
                data=json.dumps(dict(step="ompl_to_pre_grasp", mode="executing", execution=binding))
            )
        )
        wait(lambda: "request" in results and "trajectory_safety_monitor" in results)
        event = results.pop("request")
        require(event["execution"] == binding, "invalidation belongs to another execution")
        require(
            event == results["trajectory_safety_monitor"]
            and event["trajectory_index"] == 1
            and event["collision_contacts"] == [["panda_link6", "dynamic_obstacle_depth"]]
            and queries == [[0.0] * 7, [0.01] * 7],
            "invalidation does not match the two validity checks",
        )
        wait(lambda: len(scenes) >= 14 and len(tracks) >= 14)
        check_observation(13)
        require(
            tracks[13]["source_frame"] == "hazard_latch"
            and tracks[13]["cluster_points"] == 0
            and tracks[13]["center"] == event["obstacle"]["center"] == tracks[12]["center"],
            "latched position changed or invalidation used stale geometry",
        )
        write(out / "scene-observations.json", dict(detections=tracks, updates=scenes))
        # Inject only the absent pipeline result. No action server and no motion requests.
        ns = time.monotonic_ns()
        entry = dict(
            event,
            received_time_ns=ns,
            cancel_response_time_ns=ns + 10000000,
            cancel_ack_latency_s=0.01,
            cancel_accepted=True,
            replan_started_time_ns=ns + 200000000,
            replan_trigger_latency_s=0.2,
        )
        pipeline = dict(
            final_state="SUCCESS", dynamic_replan_count=1, dynamic_replan_events=[entry]
        )
        for xyz in [(0.52, 0.0, 0.76), (0.52, 0.0, 0.88), (0.45, -0.16, 0.76)]:
            pubs["/gazebo/target_pose"].publish(pose(*xyz))
            spin(0.10)
        pubs["/pick_plan_result"].publish(String(data=json.dumps(pipeline)))
        wait(lambda: "gazebo_pick_validator" in results)
        results["gazebo_pick_pipeline"] = pipeline
        spin(0.1)
    finally:
        for c in children.values():
            if c.poll() is None:
                c.send_signal(signal.SIGINT)
        for name, c in children.items():
            try:
                exits[name] = c.wait(timeout=8)
            except subprocess.TimeoutExpired:
                c.kill()
                c.wait(timeout=4)
                exits[name] = "forced"
        node.destroy_node()
        rclpy.try_shutdown()
        write(out / "exit.json", exits)
    write(out / "observations.json", results)
    observer_replay = verify_observations(out)
    ordered = [
        "trajectory_safety_monitor",
        "dynamic_obstacle_perception_validator",
        "gazebo_pick_pipeline",
        "gazebo_pick_validator",
    ]

    def encode():
        return "".join(
            f"[{k}]: {json.dumps(results[k],allow_nan=False)}\n" for k in ordered
        ).encode()

    raw = encode()
    with (out / "synthetic.log").open("xb") as f:
        f.write(raw)
    ok = audit(raw, samples=8, min_span=0.08, skip=5)
    del entry["cancel_accepted"]
    with (out / "missing-cancel.log").open("xb") as f:
        f.write(encode())
    rejected = audit(encode(), samples=8, min_span=0.08, skip=5)
    require(
        ok["state"] == "CONSISTENT" and rejected["code"] == "CANCEL_UNCONFIRMED",
        "unexpected replay",
    )
    return dict(
        state="PASS",
        synthetic_inputs=True,
        installed_observers=exits,
        queries=len(queries),
        point_clouds=13,
        scene_updates=len(scenes),
        latch_verified=True,
        validity_service_simulated=True,
        moveit_authority_verified=False,
        pipeline_result_injected=True,
        real_cancellation_observed=False,
        motion_commands=0,
        physical_credit=0,
        replay=ok,
        observer_replay=observer_replay,
        negative_control=rejected,
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--output", type=Path)
    choice.add_argument("--replay", type=Path)
    args = parser.parse_args()
    if args.replay:
        try:
            out = args.replay.resolve(strict=True)
            record = json.loads((out / "terminal.json").read_bytes())
            require(
                record["state"] == "PASS"
                and record["synthetic_inputs"] is True
                and record["motion_commands"] == record["physical_credit"] == 0
                and record["script_sha256"]
                == hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "source or terminal changed",
            )
            require(record["observer_replay"] == verify_observations(out), "raw replay changed")
            for field, name in [
                ("replay", "synthetic.log"),
                ("negative_control", "missing-cancel.log"),
            ]:
                expected = audit((out / name).read_bytes(), samples=8, min_span=0.08, skip=5)
                require(record[field] == expected, "control evidence changed")
            print(json.dumps(dict(state="REPLAY_VERIFIED", scene_updates=14, physical_credit=0)))
            return 0
        except (ValueError, TypeError, KeyError, OSError, IndexError) as exc:
            print("REFUSED:", exc, file=sys.stderr)
            return 2
    out = args.output.resolve()
    if not out.is_relative_to(ROOT / "artifacts/runs") or out.exists():
        parser.error("use a fresh directory under artifacts/runs/")
    out.mkdir(parents=True)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(out / "ros"))
    try:
        result = run(out)
    except Exception as exc:
        result = dict(
            state="REFUSED",
            error=type(exc).__name__,
            reason=str(exc),
            motion_commands=0,
            physical_credit=0,
        )
    write(out / "terminal.json", result)
    print(json.dumps(result, sort_keys=True))
    return 0 if result["state"] == "PASS" else 2


if __name__ == "__main__":
    sys.exit(main())
