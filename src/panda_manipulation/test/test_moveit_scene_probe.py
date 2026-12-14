"""Readback must change for a fixed robot state and only for the expected box."""

from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts/diagnostics"))
from probe_moveit_scene import BOX, FRAME, base_translation, compare, geometry, validate_result


def pose(x, y, z):
    return NS(position=NS(x=x, y=y, z=z), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))


def test_model_based_world_conversion():
    urdf = '<robot><joint type="fixed"><parent link="world"/><child link="panda_link0"/><origin xyz="0 0 0.72" rpy="0 0 0"/></joint></robot>'
    t = base_translation(urdf)
    item = NS(
        id=BOX,
        header=NS(frame_id="world"),
        pose=pose(0.37, 0.0, 0.72),
        primitive_poses=[pose(0.0, 0.0, 0.15)],
        primitives=[NS(type=1, BOX=1, dimensions=[0.12, 0.24, 0.30])],
        meshes=[],
        planes=[],
    )
    obs = geometry(item, t)
    expected = dict(
        state="TRACKING",
        cluster_points=19,
        frame_id=FRAME,
        predicted_size=[0.12, 0.24, 0.30],
        predicted_center=[0.37, 0.0, 0.15],
    )
    compare(obs, expected)
    with pytest.raises(ValueError):
        compare(obs, dict(expected, cluster_points=0))
    with pytest.raises(ValueError):
        compare(obs, dict(expected, predicted_center=[0.37, 0.42, 0.15]))
    with pytest.raises(ValueError):
        base_translation(urdf.replace("fixed", "floating"))
    with pytest.raises(ValueError):
        base_translation(urdf.replace('0 0 0"', '0 1 0"'))
    item.header.frame_id = "unknown"
    with pytest.raises(ValueError):
        geometry(item, t)


def fixture():
    def row(name, valid, y=None):
        box = (
            None
            if y is None
            else dict(center=[0.37, y, 0.15], size=[0.12, 0.24, 0.30], observed_frame="world")
        )
        return dict(
            stage=name,
            valid=valid,
            contacts=[] if valid else [["panda_hand", BOX]],
            geometry=box,
            joint_state_sha256="a" * 64,
        )

    return dict(
        state="PASS",
        moveit_authority_verified=True,
        allow_trajectory_execution=False,
        synthetic_points=True,
        physical_credit=0,
        motion_commands=0,
        exit_codes=dict(move_group=0, tracker=0),
        scenes=[row("clear", True), row("blocked", False, 0.0), row("moved", True, 0.42)],
    )


@pytest.mark.parametrize(
    "fault",
    [
        "wrong_id",
        "false_clear",
        "false_block",
        "moved_state",
        "yaw",
        "entry_order",
        "wrong_shape",
        "old_position",
        "missing_exit",
        "missing_stage",
        "unexpected_goal",
        "execution",
        "credit",
    ],
)
def test_scene_rejects_unrelated_collision_or_missing_control(fault):
    value = fixture()
    validate_result(value)
    rows = value["scenes"]
    if fault == "wrong_id":
        rows[1]["contacts"] = [["panda_hand", "table"]]
    if fault == "false_clear":
        rows[1]["valid"] = True
    if fault == "false_block":
        rows[2]["valid"] = False
    if fault == "moved_state":
        rows[2]["joint_state_sha256"] = "b" * 64
    if fault == "yaw":
        rows[1]["geometry"]["observed_frame"] = "unverified"
    if fault == "entry_order":
        rows.reverse()
    if fault == "wrong_shape":
        rows[1]["geometry"]["size"][1] = 0.12
    if fault == "old_position":
        rows[2]["geometry"]["center"][1] = 0.0
    if fault == "missing_exit":
        del value["exit_codes"]["tracker"]
    if fault == "missing_stage":
        rows.pop()
    if fault == "unexpected_goal":
        value["motion_commands"] = 1
    if fault == "execution":
        value["allow_trajectory_execution"] = True
    if fault == "credit":
        value["physical_credit"] = 1
    with pytest.raises(ValueError):
        validate_result(value)


def test_robot_state_identity_preserves_values_and_joint_order():
    from probe_moveit_scene import state_id

    joints = dict(name=["a", "b"], position=[0.0, 0.1])
    state = dict(joint_state=joints, is_diff=False)
    assert state_id(state) == state_id(dict(is_diff=False, joint_state=joints))
    assert state_id(state) != state_id(
        dict(state, joint_state=dict(joints, position=[0.0, 0.100001]))
    )
    assert state_id(state) != state_id(dict(state, joint_state=dict(joints, name=["b", "a"])))
    with pytest.raises(ValueError):
        state_id(dict(state, joint_state=dict(joints, position=[0.0, float("nan")])))
