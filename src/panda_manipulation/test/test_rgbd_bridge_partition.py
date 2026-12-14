import json
from pathlib import Path

import pytest
import yaml

from panda_manipulation.rgbd_bridge_partition import CONTROL_REQUIRED, partition, verify_log


CONFIG=Path(__file__).resolve().parents[1]/'config/gazebo_bridge.yaml'


def test_partition_only_moves_bulk_topics_without_modifying_any_route():
    raw=CONFIG.read_bytes()
    control,rgbd,expected=partition(raw)
    routes=control+rgbd
    assert sorted(routes,key=lambda r:r['ros_topic_name'])==sorted(yaml.safe_load(raw),key=lambda r:r['ros_topic_name'])
    assert CONTROL_REQUIRED<=set(expected['control']) and len(expected['rgbd'])==3
    assert set(expected['control']).isdisjoint(expected['rgbd'])
    with pytest.raises(ValueError,match='duplicate'):
        partition(yaml.safe_dump(routes+[routes[0]]).encode())


def test_observer_requires_all_startup_routes_and_correct_partitions():
    control,rgbd,expected=partition(CONFIG.read_bytes())
    lines=['[INFO] [launch.user]: PANDA_GZ_BRIDGE_PARTITION '+json.dumps(expected)]
    for node,rows in [('gazebo_bridge',control),('gazebo_rgbd_bridge',rgbd)]:
        for row in rows:
            ros,gz=row['ros_topic_name'],row['gz_topic_name']
            origin,target=(gz,ros) if row['direction']=='GZ_TO_ROS' else (ros,gz)
            direction='GZ->ROS' if row['direction']=='GZ_TO_ROS' else 'ROS->GZ'
            lines.append(f'[{node}]: Creating {direction} Bridge: [{origin} (type) -> {target} (type)]')
    assert verify_log(lines,expected)['gazebo_rgbd_bridge']==expected['rgbd']
    with pytest.raises(ValueError,match='disjoint topic routes'):
        verify_log(lines[:-1],expected)
    lines[-1]=lines[-1].replace('gazebo_rgbd_bridge','gazebo_bridge')
    with pytest.raises(ValueError,match='disjoint topic routes'):
        verify_log(lines,expected)
