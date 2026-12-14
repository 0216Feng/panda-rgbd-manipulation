"""Validate camera axes, stride, labels and integrity without running Gazebo."""

from base64 import b64encode
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics import probe_depth_edge as edge


def synthetic(rows):
    xyz = np.zeros((160 * 120, 6), dtype="<f4")
    for n, (x, y, z) in enumerate(rows):
        xyz[6 * n, :3] = [0.93 - z, y, x - 0.65]
    fields = [dict(name=name, offset=4 * i, datatype="FLOAT32") for i, name in enumerate("xyz")]
    return dict(
        header=dict(stamp=dict(nsec=1)),
        width=160,
        height=120,
        pointStep=24,
        rowStep=3840,
        field=fields,
        data=b64encode(xyz.tobytes()).decode(),
    )


def test_template_changes_only_ground_truth_position():
    template = (ROOT / "src/panda_manipulation/worlds/panda_table.sdf").read_bytes()
    for y in edge.POSITIONS:
        root = ET.fromstring(edge.template_at(template, y))
        box = root.find("world/model[@name='dynamic_obstacle']/pose")
        assert float(box.text.split()[1]) == y
        box.text = "0.37 -0.24 0.87 0 0 0"
        assert ET.tostring(root) == ET.tostring(ET.fromstring(template))


def test_partial_face_and_unseen_obstacles_are_separate():
    rows = [(x, -0.44, z) for x in np.linspace(0.32, 0.42, 11) for z in (0.22, 0.24)]
    blob = json.dumps(synthetic(rows))
    data = edge.measure(blob, -0.5)
    assert data["error_y_mm"] == pytest.approx(60.0, abs=0.001)
    assert data["face_error_y_mm"] == pytest.approx(0.0, abs=0.001)
    assert data["count"] == data["face_points"] == len(rows)
    assert data["depth_span"] == pytest.approx(0.02, abs=1e-6)
    assert edge.measure(json.dumps(synthetic([])), -0.55) == dict(y=-0.55, detected=False)


@pytest.mark.parametrize("damage", ["packed", "axes", "time", "short", "endian", "width"])
def test_bad_camera_input_is_refused(damage):
    cloud = synthetic([])
    if damage == "packed":
        cloud["pointStep"] = 16
    if damage == "axes":
        cloud["field"][1]["name"] = "z"
    if damage == "time":
        cloud["header"]["stamp"] = {}
    if damage == "short":
        cloud["data"] = cloud["data"][:-4]
    if damage == "endian":
        cloud["isBigendian"] = True
    if damage == "width":
        cloud["width"] = 80
    with pytest.raises(ValueError):
        edge.points(json.dumps(cloud))


@pytest.mark.parametrize("kind", ["flat", "short", "thin", "central", "full", "sparse", "outlier"])
def test_no_extrapolation_without_a_clipped_vertical_face(kind):
    from panda_manipulation.depth_obstacle_tracker import visible_side_center_y

    face = [(0.31 + i * 0.01, -0.41, z) for i in range(11) for z in (0.23, 0.26)]
    if kind == "flat":
        face = [(x, y, 0.26) for x, y, _ in face]
    if kind == "short":
        face = face[:8]
    if kind == "thin":
        face = [(0.36, y, z) for _, y, z in face]
    if kind == "central":
        face = [(x, y + 0.41, z) for x, y, z in face]
    if kind == "full":
        face.append((0.36, -0.53, 0.26))
    if kind == "sparse":
        face = face[:4] + [(x, -0.43, z) for x, _, z in face[4:]]
    if kind == "outlier":
        face.append((0.36, -0.398, 0.24))
    assert visible_side_center_y(face, 0.12) is None


@pytest.mark.parametrize("sign", [-1, 1])
def test_inference_follows_selected_cluster_and_camera_direction(sign):
    from panda_manipulation.depth_obstacle_tracker import obstacle_cluster_center

    cloud = [(0.32 + i * 0.01, sign * 0.43, z) for i in range(11) for z in (0.23, 0.26)]
    cloud += [(0.47, sign * 0.33, 0.27)] * 2
    args = (cloud, (0.25, -0.55, 0.21), (0.49, 0.55, 0.38), 0.12)
    base, n = obstacle_cluster_center(*args)
    adjusted, m = obstacle_cluster_center(*args, use_visible_side=True)
    assert n == m == 22
    assert base[1] == pytest.approx(sign * 0.43)
    assert adjusted == pytest.approx((base[0], sign * 0.49, base[2]))


def test_holdout_uses_new_balanced_positions():
    positions = edge.HOLDOUT["positions"]
    assert len(set(positions)) == 16
    assert set(positions).isdisjoint(edge.POSITIONS)
    assert set(positions) == {-y for y in positions}


@pytest.mark.parametrize("stamps", [(1, 2, 3), (1, 1, 3), (2, 1, 3), (0, 2, 3), (1, 2)])
def test_holdout_requires_three_advancing_frames(stamps):
    messages = []
    cloud = synthetic([])
    for stamp in stamps:
        cloud["header"]["stamp"]["nsec"] = stamp
        messages.append(json.dumps(cloud).encode())
    stream = b"\n".join(messages) + b"\n"
    if stamps == (1, 2, 3):
        assert edge.stream_stamps(stream, 3) == [1, 2, 3]
    else:
        with pytest.raises(ValueError):
            edge.stream_stamps(stream, 3)
