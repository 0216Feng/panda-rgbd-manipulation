from copy import deepcopy

import numpy as np
import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from panda_manipulation import carry_time_law as law
from panda_manipulation.outside_time_law import checked_carry_slowdown


def fixture():
    trajectory=RobotTrajectory()
    trajectory.joint_trajectory.joint_names=law.ARM
    for i,ns in enumerate((0,20_000_001,40_000_002,52_301_238)):
        point=JointTrajectoryPoint(positions=[i*.01]*7,velocities=[.02 if i in (1,2) else 0.]*7,accelerations=[.1]*7)
        law.set_time(point,ns)
        trajectory.joint_trajectory.points.append(point)
    return trajectory


def test_checked_slowdown_has_one_rate_and_a_continuous_geometry_proof():
    original=fixture();saved=deepcopy(original)
    caps=np.array([[100.,1e4,1e8]]*7)
    slowed,proof=checked_carry_slowdown(original,caps,1.)
    assert original==saved and proof['scale']==1.1
    assert proof['final_ns']==round(1.1*law.time_ns(original.joint_trajectory.points[-1]))
    assert proof['control_position_bound_rad']<=1e-9
    assert slowed.joint_trajectory.points[-1].positions==original.joint_trajectory.points[-1].positions
    with pytest.raises(ValueError,match='remaining'):
        checked_carry_slowdown(original,caps,.055)
    with pytest.raises(ValueError,match='cannot bound'):
        checked_carry_slowdown(original,caps*.00001,1.)


def test_pair_preserves_waypoints_and_normalized_spline_inputs():
    original=fixture();before=deepcopy(original)
    first,second,record=law.build_pair(original)
    assert original==before
    assert record['maximum_reference_time_adjustment_ns']==2
    assert record['ratio']==[6,5] and not record['controller_requested']
    assert law.geometry_digest(first)==law.geometry_digest(second)==law.geometry_digest(original)
    assert law.time_ns(second.joint_trajectory.points[-1])*5==law.time_ns(first.joint_trajectory.points[-1])*6
    law.verify_pair(first,second)


def test_fixed_lift_preserves_nominal_spline_before_exact_six_fifths_change():
    from panda_manipulation.fixed_lift_time_study import schedules
    path=fixture();original=deepcopy(path)
    first,slow,proof=schedules(path)
    assert path==original and proof['reference_control_bound_rad']<=1e-9
    assert proof['ratio']==[6,5] and proof['slower_duration_ns']*5==proof['reference_duration_ns']*6
    assert law.geometry_digest(path)==law.geometry_digest(first)==law.geometry_digest(slow)
    law.verify_pair(first,slow)
    # A geometry bound is mandatory even when a candidate changes only timestamps.
    for point in path.joint_trajectory.points[1:3]:point.velocities=[100.]*7
    with pytest.raises(ValueError,match='changed the original spline geometry'):schedules(path)


def test_small_original_derivative_is_retained_without_claiming_a_stationary_robot():
    original=fixture();original.joint_trajectory.points[0].velocities[0]=-.00005625
    first,second,record=law.build_pair(original)
    assert list(first.joint_trajectory.points[0].velocities)==record['original_initial_velocity_rad_s']
    assert second.joint_trajectory.points[0].velocities[0]==pytest.approx(-.00005625*5/6)
    assert not record['measured_stationary_start_verified']


def test_flat_stretch_keeps_the_same_normalized_geometry_and_declared_ratio():
    original=fixture();before=deepcopy(original)
    first,slow,proof=law.build_pair(original,ratio=law.FLAT_STRETCH_RATIO)
    assert original==before and proof['ratio']==[21,20] and proof['maximum_reference_time_adjustment_ns']<=10
    assert law.geometry_digest(first)==law.geometry_digest(slow)==law.geometry_digest(original)
    assert law.time_ns(slow.joint_trajectory.points[-1])*20==law.time_ns(first.joint_trajectory.points[-1])*21
    law.verify_pair(first,slow,ratio=law.FLAT_STRETCH_RATIO)
    with pytest.raises(ValueError,match='undeclared'):
        law.build_pair(original,ratio=(22,20))


@pytest.mark.parametrize('fault',['pos','vel','acc','time','names','header'])
def test_pair_rejects_changes_other_than_the_exact_uniform_law(fault):
    first,second,_=law.build_pair(fixture())
    point=second.joint_trajectory.points[1]
    if fault=='pos':point.positions[0]+=.001
    elif fault=='vel':point.velocities[0]+=.001
    elif fault=='acc':point.accelerations[0]+=.001
    elif fault=='time':point.time_from_start.nanosec+=1
    elif fault=='names':second.joint_trajectory.joint_names[0]='wrong_joint'
    else:second.joint_trajectory.header.frame_id='world'
    with pytest.raises(ValueError):law.verify_pair(first,second)


@pytest.mark.parametrize('fault',['effort','missing_velocity','nan','moving_start','moving_end','nonmonotonic','deadline'])
def test_preview_refuses_unqualified_inputs(fault):
    original=fixture();points=original.joint_trajectory.points
    if fault=='effort':points[1].effort=[0.]*7
    elif fault=='missing_velocity':points[1].velocities=[]
    elif fault=='nan':points[1].accelerations[0]=float('nan')
    elif fault=='moving_start':points[0].velocities[0]=.02
    elif fault=='moving_end':points[-1].velocities[0]=.02
    elif fault=='nonmonotonic':points[2].time_from_start=points[1].time_from_start
    else:law.set_time(points[-1],51*law.NS_PER_SECOND)
    with pytest.raises(ValueError):law.build_pair(original)
