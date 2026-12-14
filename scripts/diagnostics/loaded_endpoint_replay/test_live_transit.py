from types import SimpleNamespace

import pytest
from moveit_msgs.msg import CollisionObject, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from check_live_transit import ARM, build_goal, validated_path


def test_live_request_is_plan_only_with_explicit_measured_start_and_target():
    start = [0.] * 7 + [.035] * 2
    names = list(ARM) + ['panda_finger_joint1', 'panda_finger_joint2']
    admitted = {'joint_state': {'names': names, 'positions': start}}
    obj = CollisionObject(id='target_cube')
    goal = build_goal(admitted, [.1]*7, obj)
    assert goal.planning_options.plan_only and not goal.planning_options.replan
    assert list(goal.request.start_state.joint_state.position) == start
    assert goal.request.start_state.joint_state.name == names
    assert goal.planning_options.planning_scene_diff.world.collision_objects == [obj]
    assert all(item.tolerance_below == item.tolerance_above == .0005
               for item in goal.request.goal_constraints[0].joint_constraints)


@pytest.mark.parametrize('fault', (None, 'start', 'end', 'timestamp'))
def test_plan_response_must_bind_start_goal_and_monotonic_time(fault):
    trajectory = RobotTrajectory()
    path = trajectory.joint_trajectory
    path.joint_names = list(ARM)
    a = JointTrajectoryPoint(positions=[.02 if fault == 'start' else 0.]*7)
    b = JointTrajectoryPoint(positions=[.12 if fault == 'end' else .1]*7)
    b.time_from_start.sec = 0 if fault == 'timestamp' else 1
    path.points = [a,b]
    response = SimpleNamespace(status=4, result=SimpleNamespace(
        error_code=SimpleNamespace(val=1), planned_trajectory=trajectory))
    if fault:
        with pytest.raises(ValueError,match='fresh start'):
            validated_path(response,[0.]*7,[.1]*7)
    else:
        assert validated_path(response,[0.]*7,[.1]*7)['plan_passed']
