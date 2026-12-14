"""The joint-only fast path must retain the original canonical JSON and refusal semantics."""

from hashlib import sha256
import json
import math

import pytest

from unittest.mock import patch

from panda_manipulation import shared_arm_timing as timing


pytest.importorskip('moveit_msgs.msg')
from moveit_msgs.msg import RobotTrajectory
from rosidl_runtime_py.convert import message_to_ordereddict
from trajectory_msgs.msg import JointTrajectoryPoint, MultiDOFJointTrajectoryPoint


def canonical(fields):
    return json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def original(trajectory):
    return canonical(message_to_ordereddict(trajectory))


def sample(size):
    m = RobotTrajectory()
    m.joint_trajectory.header.stamp.sec = -2
    m.joint_trajectory.header.stamp.nanosec = 4
    m.joint_trajectory.header.frame_id = 'panda\\line\n"\u4e2d"'
    m.joint_trajectory.joint_names = ['j1', 'j2']
    m.multi_dof_joint_trajectory.header.frame_id = 'world'
    m.multi_dof_joint_trajectory.header.stamp.sec = 7
    m.multi_dof_joint_trajectory.joint_names = ['unused_parent']
    for i in range(size):
        p = JointTrajectoryPoint()
        p.positions = [-0.0, 0.1 + i]
        p.velocities = [0., 3.1e-22]
        p.accelerations = [i * -1.0, -1.0e61]
        p.effort = [1., -2.] if i % 3 == 0 else []
        p.time_from_start.sec = i // 50
        p.time_from_start.nanosec = i % 50 * 20_000_000
        m.joint_trajectory.points.append(p)
    return m


@pytest.mark.parametrize('size', [0, 1, 2, 87, 132])
def test_generated_joint_only_bytes_match(size):
    m = sample(size)
    data = timing._joint_trajectory_data(m)
    assert data is not None
    assert canonical(data) == original(m)
    assert timing.trajectory_digest(m) == sha256(original(m)).hexdigest()


@pytest.mark.parametrize('mutate', [
    lambda m: m.joint_trajectory.points[0].positions.__setitem__(0, 0.0),
    lambda m: m.joint_trajectory.points[0].velocities.__setitem__(1, -0.001),
    lambda m: m.joint_trajectory.points[0].accelerations.__setitem__(1, -1.0e60),
    lambda m: m.joint_trajectory.points[0].effort.__setitem__(0, 0.01),
    lambda m: setattr(m.joint_trajectory.points[0].time_from_start, 'nanosec', 1),
    lambda m: setattr(m.joint_trajectory.header, 'frame_id', 'other'),
    lambda m: setattr(m.joint_trajectory.header.stamp, 'sec', 42),
    lambda m: m.joint_trajectory.joint_names.reverse(),
    lambda m: setattr(m.multi_dof_joint_trajectory.header.stamp, 'sec', 9),
    lambda m: m.multi_dof_joint_trajectory.joint_names.append('another_parent'),
])
def test_hash_is_recomputed_and_covers_mutation(mutate):
    m = sample(3)
    before = timing.trajectory_digest(m)
    mutate(m)
    after = timing.trajectory_digest(m)
    assert after == sha256(original(m)).hexdigest()
    assert before != after


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_nonfinite_values_still_refuse(value):
    m = sample(1)
    m.joint_trajectory.points[0].positions[0] = value
    with pytest.raises(ValueError):
        original(m)
    with pytest.raises(ValueError):
        timing.trajectory_digest(m)


def test_multi_dof_and_unknown_layout_keep_generic_encoding():
    m = sample(1)
    assert timing._joint_trajectory_data(m.joint_trajectory) is None
    m.multi_dof_joint_trajectory.points = [MultiDOFJointTrajectoryPoint()]
    assert timing._joint_trajectory_data(m) is None
    assert timing.trajectory_digest(m) == sha256(original(m)).hexdigest()
    m.multi_dof_joint_trajectory.points.clear()
    with patch.object(timing, '_joint_digest_types', return_value=None):
        assert timing._joint_trajectory_data(m) is None
        assert timing.trajectory_digest(m) == sha256(original(m)).hexdigest()
