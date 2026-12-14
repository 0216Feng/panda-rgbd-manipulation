"""Separate bulk image/point-cloud transport without changing any bridge contract."""
from hashlib import sha256
import json
import re

import yaml

from .gazebo_stop_ack import CLIENT_SHA_KEY, SUPERVISOR_SHA_KEY

POLICY='gazebo_rgbd_process_partition_v1'
EXIT_RUNTIME_KEY='control_bridge_exit'
ORDERED_EXIT='sdk_then_control_bridge_then_owned_launch_v1'
ORDERED_ACQUISITION_EXIT='sdk_then_control_and_acquisition_bridges_then_owned_launch_v2'
ORDERED_RGBD_EXIT='sdk_then_all_split_bridges_then_owned_launch_v3'
ORDERED_WARMED_RGBD_EXIT='warmed_sdk_then_all_split_bridges_then_owned_launch_v4'
ORDERED_RECOVERY_RGBD_EXIT='fresh_worker_warmed_sdk_then_all_split_bridges_then_owned_launch_v5'
ORDERED_TYPED_RGBD_EXIT_POLICIES=(ORDERED_WARMED_RGBD_EXIT,ORDERED_RECOVERY_RGBD_EXIT)
ORDERED_SPLIT_EXIT_POLICIES=(ORDERED_RGBD_EXIT,*ORDERED_TYPED_RGBD_EXIT_POLICIES)
ORDERED_EXIT_POLICIES=(ORDERED_EXIT,ORDERED_ACQUISITION_EXIT,*ORDERED_SPLIT_EXIT_POLICIES)
EXIT_OPTION='--control-bridge-exit-policy'
BULK=frozenset(('/camera/image_raw','/camera/camera_info','/camera/depth/points'))
CONTROL_REQUIRED=frozenset(('/clock','/gazebo/target_pose','/gazebo/target_cube/contacts'))


def exit_runtime(runtime):
    if EXIT_RUNTIME_KEY not in runtime:
        return None
    value=runtime[EXIT_RUNTIME_KEY]
    if not isinstance(value,dict) or value.get('policy') not in ORDERED_EXIT_POLICIES:
        raise ValueError('unknown or malformed frozen control-bridge exit runtime')
    digests={'bridge_sha256'}
    if value['policy'] in ORDERED_TYPED_RGBD_EXIT_POLICIES:
        digests.add(CLIENT_SHA_KEY)
    if value['policy']==ORDERED_RECOVERY_RGBD_EXIT:
        digests.add(SUPERVISOR_SHA_KEY)
    if (set(value)!={'policy',*digests} or any(not isinstance(value[k],str)
            or not re.fullmatch('[0-9a-f]{64}',value[k]) for k in digests)):
        raise ValueError('unknown or malformed frozen control-bridge exit runtime')
    return value


def exit_args(runtime):
    value=exit_runtime(runtime)
    return [EXIT_OPTION,value['policy']] if value else []


def partition(raw):
    entries=yaml.safe_load(raw)
    if not isinstance(entries,list) or any(not isinstance(row,dict) or not isinstance(row.get('ros_topic_name'),str)
                                          for row in entries):
        raise ValueError('malformed Gazebo bridge configuration')
    topics=[row['ros_topic_name'] for row in entries]
    if len(set(topics))!=len(topics) or not (BULK|CONTROL_REQUIRED)<=set(topics):
        raise ValueError('missing or duplicate topics in bridge partition')
    control,bulk=([row for row in entries if (row['ros_topic_name'] in BULK)==is_bulk] for is_bulk in (False,True))
    if any(row.get('direction')!='GZ_TO_ROS' for row in bulk):
        raise ValueError('RGB-D partition must only carry simulated sensor output')
    return control,bulk,dict(policy=POLICY,source_sha256=sha256(raw).hexdigest(),
                             control=[r['ros_topic_name'] for r in control],rgbd=[r['ros_topic_name'] for r in bulk])


def verify_log(lines, expected):
    marker='PANDA_GZ_BRIDGE_PARTITION '
    manifests=[json.loads(line.split(marker,1)[1]) for line in lines if marker in line]
    if manifests!=[expected]:
        raise ValueError('launch bridge partition does not match the recorded configuration')
    actual={'gazebo_bridge':[],'gazebo_rgbd_bridge':[]}
    route=re.compile(r'\[(gazebo_(?:rgbd_)?bridge)\]: Creating (GZ->ROS|ROS->GZ) Bridge: \[([^ ]+) \([^)]+\) -> ([^ ]+) ')
    for line in lines:
        match=route.search(line)
        if match:
            node,direction,origin,target=match.groups()
            actual[node].append(target if direction=='GZ->ROS' else origin)
    if sorted(actual['gazebo_bridge'])!=sorted(expected['control']) or sorted(actual['gazebo_rgbd_bridge'])!=sorted(expected['rgbd']):
        raise ValueError('observed bridge processes did not start the declared disjoint topic routes')
    return actual
