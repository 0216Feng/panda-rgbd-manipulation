from gazebo_lift_hold import grade
import pytest


def test_hold_requires_coverage_and_distinguishes_observed_rotation():
    rows = [dict(elapsed_ros_ns=i*100_000_000,rotation_rad=.02) for i in range(1,7)]
    assert grade(rows)['status']=='no_rotation_violation_observed'
    assert grade(rows[2:])['status']=='insufficient_observation'
    rows[2]['rotation_rad'] = .10
    assert grade(rows)['status']=='rotation_during_hold'
    assert grade(rows)['first_violation_elapsed_ns']==300_000_000


def test_rotation_trace_cannot_pass_without_ordered_feedback():
    with pytest.raises(ValueError,match='clock order'):
        grade([dict(elapsed_ros_ns=20,rotation_rad=.01),dict(elapsed_ros_ns=10,rotation_rad=.01)])
