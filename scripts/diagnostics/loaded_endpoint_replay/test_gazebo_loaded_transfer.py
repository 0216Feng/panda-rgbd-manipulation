from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from panda_manipulation.ik_consistency import ARM

from gazebo_loaded_transfer import route_options, set_payload_center, transfer_duration, transfer_matches
from audit_transfer_attitude import check_trace, startup_acceleration
from gazebo_loaded_transfer import attitude_sample
from math import cos, sin
import pytest


def test_loaded_transfer_cannot_pass_after_drop_slip_or_tilt():
    hand = [-.04,-.4,.15]
    assert transfer_matches(hand,[-.039,-.399,.149],.0005,.01,5)
    assert not transfer_matches(hand,[0.,0.,-.03],.0005,0.,5)
    assert not transfer_matches(hand,hand,.0005,.09,5)
    assert not transfer_matches(hand,hand,.0005,0.,2)
    assert not transfer_matches(hand,hand,.003,0.,5)


def test_measured_payload_center_replaces_legacy_primitive_offset():
    def pose(z):
        return dict(position=dict(x=0.,y=0.,z=z),orientation=dict(x=0.,y=0.,z=0.,w=1.))
    obj = CollisionObject(primitive_poses=[Pose()])
    obj.primitive_poses[0].position.z = .115
    set_payload_center(obj,pose(.2),pose(.07))
    assert abs(obj.pose.position.z+.13)<1e-9
    assert obj.primitive_poses[0].position.z==0.
    assert obj.primitive_poses[0].orientation.w==1.


def test_outer_route_preserves_goal_and_lifts_before_translating():
    start = Pose()
    start.position.x,start.position.y,start.position.z = .54,.1,.18
    start.orientation.w = 1.
    routes = dict(route_options(start,dict(position=dict(x=.54,y=.1,z=.07)),[.5,-.3,.041],extended=True))
    assert set(routes)=={'straight','outer_0.65','outer_0.60','outer_0.70',
                         'raised_outer_0.21','raised_outer_0.24',
                         'beveled_outer_0.60','beveled_outer_0.65','beveled_outer_0.70'}
    for route in routes.values():
        assert route[0].position.x==.54 and route[0].position.y==.1
        assert route[0].position.z>=.33-1e-9
        assert route[-1].position.x==routes['straight'][-1].position.x
        assert route[-1].position.y==routes['straight'][-1].position.y
        assert route[-1].orientation==routes['straight'][-1].orientation


def test_duration_is_separate_from_a_valid_joint_path():
    trajectory = JointTrajectory(joint_names=list(ARM),points=[
        JointTrajectoryPoint(positions=[0.]*7),
        JointTrajectoryPoint(positions=[.01]*7,time_from_start=Duration(sec=33))])
    assert transfer_duration(trajectory)==33_000_000_000
    trajectory.points[-1].positions[0] = .2
    assert transfer_duration(trajectory) is None


def test_attitude_trace_refuses_to_delay_cancel_past_first_observed_violation():
    def pose(angle):
        return dict(position=dict(x=0.,y=0.,z=0.),
                    orientation=dict(x=sin(angle/2),y=0.,z=0.,w=cos(angle/2)))
    root = pose(0.)
    trace = dict(pose_reference=root,dispatch_wall_s=1.,
                 samples=[attitude_sample(root,pose(.04),1.01,100),
                          attitude_sample(root,pose(.10),1.02,200)],
                 cancel=dict(reason='object_rotation',sample_index=1))
    assert check_trace(trace)==1
    trace['samples'].append(attitude_sample(root,pose(.11),1.03,300))
    with pytest.raises(ValueError,match='first observed violation'):
        check_trace(trace)


def test_startup_acceleration_reports_only_first_300_ms():
    points = [
        dict(time_from_start=dict(sec=0,nanosec=300_000_000),accelerations=[-.04]*7),
        dict(time_from_start=dict(sec=0,nanosec=300_000_001),accelerations=[.2]*7),
    ]
    assert startup_acceleration(points)==.04
    with pytest.raises(ValueError,match='finite'):
        startup_acceleration([dict(points[0],accelerations=[float('nan')]*7)])
