#!/usr/bin/env python3
"""Compare the same open-hand IK endpoints in recorded latched obstacle scenes."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from math import cos, radians, sin, dist
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.check_dynamic_evidence import events
from diagnostics.probe_moveit_scene import ROOT, BOX, check, require, write, validate_result


def latched(path):
    data = path.read_bytes()
    lines = data.decode().splitlines()
    _, alerts = events(lines)
    require(len(alerts) == 1, "expected one hazard")
    event = alerts[0]
    obstacle = event["obstacle"]
    center = obstacle["center"]
    require(
        event["event"] == "trajectory_invalidated"
        and obstacle["frame_id"] == "panda_link0"
        and obstacle["size"] == [0.12, 0.12, 0.30]
        and center[2] == 0.15
        and sum("Latched dynamic obstacle at " + str(tuple(center)) in line for line in lines) == 1,
        "unverified latch point",
    )
    return dict(
        center=center, log_sha256=sha256(data).hexdigest(), lead_s=event["collision_lead_time_s"]
    )


def compare_poses(inputs, call, ik, translation, place_box):
    from moveit_msgs.srv import GetStateValidity

    rows = []
    for angle in (0, 90, -90, 180):
        for stage, height in (("pre_grasp", 0.235), ("midpoint", 0.195), ("grasp", 0.155)):
            req = deepcopy(ik)
            q = req.ik_request
            pose = q.pose_stamped.pose
            pose.position.x = translation[0] + 0.52
            pose.position.y = translation[1]
            pose.position.z = translation[2] + height
            pose.orientation.x = cos(radians(angle) / 2)
            pose.orientation.y = sin(radians(angle) / 2)
            q.avoid_collisions = True
            answer = call("compute_ik", req)
            require(answer.error_code.val == 1, "missing IK " + stage + " yaw " + str(angle))
            state = answer.solution
            names = list(state.joint_state.name)
            for finger in ["panda_finger_joint1", "panda_finger_joint2"]:
                if finger not in names:
                    state.joint_state.name.append(finger)
                    state.joint_state.position.append(0.04)
                else:
                    state.joint_state.position[names.index(finger)] = 0.04
            req = GetStateValidity.Request()
            req.robot_state = state
            req.group_name = "panda_arm"
            rows.append(
                (
                    req,
                    dict(
                        stage=stage,
                        yaw_deg=angle,
                        hand_z=height,
                        joints=dict(zip(state.joint_state.name, state.joint_state.position)),
                        samples=[],
                    ),
                )
            )

    def query(label):
        for request, row in rows:
            result = call("check_state_validity", request)
            pairs = [[c.contact_body_1, c.contact_body_2] for c in result.contacts]
            require(result.valid or any(BOX in pair for pair in pairs), "unrelated contact")
            row["samples"].append(dict(scene=label, valid=result.valid, contacts=pairs))

    query("clear")
    for index, obstacle in enumerate(inputs):
        center = obstacle["center"]
        geometry = place_box(center)
        require(
            dist(geometry["center"], center) < 1e-5
            and dist(geometry["size"], [0.12, 0.24, 0.30]) < 1e-6,
            "latched obstacle differs",
        )
        obstacle["readback"] = geometry
        query(str(index))
    require(all(row["samples"][0]["valid"] for _, row in rows), "control invalid")
    return dict(
        inputs=inputs,
        poses=[row for _, row in rows],
        scope="fixed nominal grasp, one IK branch per pose, no motion",
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("logs", type=Path, nargs="+")
    args = cli.parse_args()
    folder = args.output.resolve()
    require(folder.is_relative_to(ROOT / "artifacts/runs"), "use a private run directory")
    inputs = [latched(p) for p in args.logs]
    folder.mkdir(parents=True)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_LOG_DIR=str(folder / "ros"))
    exits = {}

    def extension(*args):
        write(folder / "comparison.json", compare_poses(inputs, *args))

    try:
        result = check(folder, exits, extension=extension)
        result.update(exit_codes=exits, physical_credit=0, motion_commands=0)
        validate_result(result)
        rows = json.loads((folder / "comparison.json").read_bytes())["poses"]
        for row in rows:
            print(
                row["yaw_deg"],
                row["stage"],
                ["valid" if x["valid"] else x["contacts"][0] for x in row["samples"]],
            )
    except Exception as error:
        write(folder / "terminal.json", dict(state="REFUSED", error=str(error), exits=exits))
        raise
    write(folder / "terminal.json", result)


if __name__ == "__main__":
    main()
