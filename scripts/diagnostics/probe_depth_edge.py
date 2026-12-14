#!/usr/bin/env python3
"""Compare stationary obstacle measurements at the image boundary without a robot."""
import argparse
from base64 import b64decode
import fcntl
import json
import os
from pathlib import Path
from statistics import mean
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.probe_crossing_shutdown import probe, validate_cloud, stream_stamps
from run_dynamic_series import digest, read, require, write
from panda_manipulation.depth_obstacle_tracker import (
    obstacle_cluster_center,
    select_obstacle_cluster,
)

POSITIONS = (
    -0.55,
    -0.53,
    -0.51,
    -0.49,
    -0.47,
    -0.45,
    -0.43,
    -0.41,
    -0.39,
    -0.37,
    -0.35,
    -0.24,
    0.24,
    0.35,
    0.39,
    0.43,
    0.47,
    0.51,
    0.53,
    0.55,
)
PLAN = dict(policy="camera_edge_static_v1", positions=list(POSITIONS), motion_commands=0)
HOLDOUT = dict(
    policy="camera_edge_holdout_v2",
    frames=3,
    score_frame=1,
    positions=[
        sign * y for y in (0.52, 0.50, 0.48, 0.46, 0.44, 0.42, 0.40, 0.32) for sign in (-1, 1)
    ],
    motion_commands=0,
    required_detections=16,
    maximum_absolute_y_mm=10.0,
)


def template_at(template, y):
    root = ET.fromstring(template)
    pose = root.find("world/model[@name='dynamic_obstacle']/pose")
    values = pose.text.split()
    require(values == ["0.37", "-0.24", "0.87", "0", "0", "0"], "unexpected reference pose")
    values[1] = str(y)
    pose.text = " ".join(values)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def points(blob):
    msg = json.loads(blob)
    require(validate_cloud(blob) > 0, "zero cloud timestamp")
    require(
        (msg["pointStep"], msg["rowStep"]) == (24, 3840)
        and [(item["name"], item.get("offset", 0), item["datatype"]) for item in msg["field"][:3]]
        == [("x", 0, "FLOAT32"), ("y", 4, "FLOAT32"), ("z", 8, "FLOAT32")]
        and msg.get("isBigendian", False) is False,
        "unexpected cloud layout",
    )
    xyz = np.frombuffer(b64decode(msg["data"], validate=True), dtype="<f4").reshape(-1, 6)[:, :3]
    # Same stride and static (0.65,0,0.93), pitch pi/2 transform as the installed tracker.
    sampled = xyz[~np.isnan(xyz).any(axis=1)][::6]
    return [(0.65 + float(z), float(y), 0.93 - float(x)) for x, y, z in sampled]


def measure(blob, y):
    cloud = points(blob)
    lo = (0.25, -0.55, 0.21)
    hi = (0.49, 0.55, 0.38)
    result = select_obstacle_cluster(cloud, lo, hi, 0.12, minimum_points=10)
    estimate = obstacle_cluster_center(
        cloud, lo, hi, 0.12, minimum_points=10, use_visible_side=True
    )
    if result is None:
        require(estimate is None, "invented cluster")
        return dict(y=y, detected=False)
    center, cluster = result
    count = len(cluster)
    require(estimate and estimate[1] == count and estimate[0][0] == center[0], "selection changed")
    candidate = estimate[0][1]
    near = (max if center[1] < 0 else min)(p[1] for p in cluster)
    face = [p for p in cluster if abs(p[1] - near) <= 0.001]
    return dict(
        y=y,
        detected=True,
        count=count,
        center=list(center[:2]),
        corrected_y=candidate,
        error_y_mm=(center[1] - y) * 1000,
        face_points=len(face),
        depth_span=max(p[2] for p in face) - min(p[2] for p in face),
        face_error_y_mm=(candidate - y) * 1000,
    )


def review(folder):
    plan = read(folder / "plan.json")
    require(plan in (PLAN, HOLDOUT), "different probe plan")
    rows = []
    for n, y in enumerate(plan["positions"], 1):
        base = folder / f"case-{n:02d}"
        receipt = read(base / "verified.json")
        require(
            receipt["shutdown_verified"] is True
            and all(digest(base / name) == value for name, value in receipt["artifacts"].items()),
            "missing or changed static measurement",
        )
        if plan == HOLDOUT:
            raw = (base / "stream.jsonl").read_bytes()
            require(
                stream_stamps(raw, 3) == receipt["observed_stamps_ns"]
                and raw.splitlines(keepends=True)[0] == (base / "cloud.json").read_bytes(),
                "first cloud or stream timestamps differ",
            )
        pose = ET.parse(base / "launch.sdf").find("world/model[@name='dynamic_obstacle']/pose")
        require(
            list(map(float, pose.text.split())) == [0.37, y, 0.87, 0.0, 0.0, 0.0],
            "wrong obstacle pose",
        )
        row = measure((base / "cloud.json").read_bytes(), y)
        rows.append(dict(row, cloud_sha256=receipt["artifacts"]["cloud.json"]))
    detected = [r for r in rows if r["detected"]]
    metrics = {}
    for field in ("error_y_mm", "face_error_y_mm"):
        values = [abs(r[field]) for r in detected]
        metrics[field] = dict(
            mean_absolute=mean(values) if values else None, peak_absolute=max(values, default=None)
        )
    status = "EXPLORATORY"
    if plan == HOLDOUT:
        ok = (
            len(detected) == plan["required_detections"]
            and metrics["face_error_y_mm"]["peak_absolute"] <= plan["maximum_absolute_y_mm"]
            and metrics["face_error_y_mm"]["mean_absolute"] < metrics["error_y_mm"]["mean_absolute"]
        )
        status = "PASS" if ok else "REFUSED"
    return dict(
        cases=rows,
        detected=len(detected),
        planned=len(rows),
        motion_commands=0,
        metrics=metrics,
        status=status,
        plan_sha256=digest(folder / "plan.json"),
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--lock", type=Path)
    cli.add_argument("--collect", action="store_true")
    cli.add_argument("--holdout", action="store_true")
    args = cli.parse_args()
    plan = HOLDOUT if args.holdout else PLAN
    path = args.directory.resolve()
    if args.collect:
        require(
            args.lock and os.geteuid() != 0 and path.is_relative_to(Path.cwd() / "artifacts/runs"),
            "use a new local directory, a shared lock and a regular user",
        )
        with args.lock.open("a+b") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            path.mkdir(parents=True)
            write(path / "plan.json", plan)
            for n, y in enumerate(plan["positions"], 1):
                try:
                    probe(
                        path / f"case-{n:02d}",
                        n,
                        template_transform=lambda raw: template_at(raw, y),
                        frames=plan.get("frames", 1),
                    )
                except Exception as exc:
                    write(path / "refused.json", dict(case=n, reason=str(exc)))
                    raise
            write(path / "summary.json", review(path))
    result = review(path)
    if args.holdout:
        require(read(path / "plan.json") == HOLDOUT, "wrong holdout")
    if (path / "summary.json").exists():
        require(read(path / "summary.json") == result, "summary differs from replay")
    print(json.dumps(result, sort_keys=True, allow_nan=False))
    return 2 if result["status"] == "REFUSED" else 0


if __name__ == "__main__":
    sys.exit(main())
