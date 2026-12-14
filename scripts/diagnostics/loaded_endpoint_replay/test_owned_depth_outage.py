import pytest

from owned_depth_outage import bridge_pid


def test_oblique_bridge_identity_cannot_match_other_bridges():
    start = '[INFO] [parameter_bridge-14]: process started with pid [506]\n'
    row = ('[parameter_bridge-14] [INFO] [123] [readonly_side_metric_bridge]: Creating GZ->ROS Bridge: '
           '[/side_metric/points (gz.msgs.PointCloudPacked) -> /side_metric/points (sensor_msgs/msg/PointCloud2)]\n')
    assert bridge_pid(start+row)==506
    with pytest.raises(ValueError,match='one isolated'):
        bridge_pid(start+row+row)
    with pytest.raises(ValueError,match='process identity'):
        bridge_pid(row+start.replace('-14','-15'))
