import pytest
from geometry_msgs.msg import Pose

from plan_corrected_reference import corrected_waypoints


def pose(x, y=0.):
    value = Pose()
    value.position.x = x
    value.position.y = y
    value.orientation.w = 1.
    return value


def test_corrected_waypoints_preserve_the_endpoint_and_orientation():
    start,end = pose(.42),pose(.50,.004)
    path = corrected_waypoints(start,end)
    assert len(path)==80 and path[-1]==end
    assert path[0].position.x==pytest.approx(.421)
    assert all(p.orientation==end.orientation for p in path)


def test_wrong_length_or_rotated_endpoint_is_not_admitted():
    with pytest.raises(ValueError,match='length'):
        corrected_waypoints(pose(.42),pose(.52))
    end = pose(.50)
    end.orientation.w,end.orientation.x = 0.,1.
    with pytest.raises(ValueError,match='orientation'):
        corrected_waypoints(pose(.42),end)
