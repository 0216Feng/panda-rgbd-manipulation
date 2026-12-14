"""One fixed simulator-only displacement after an already stopped approach."""
from copy import deepcopy
from math import dist, isfinite
import time

from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic


SHIFT_M = .006
TOLERANCE_M = .001
ENTITY = 'target_cube'
SERVICE = '/world/panda_table/set_pose'


def offset_pose(before):
    expected = deepcopy(before)
    expected['position']['y'] += SHIFT_M
    return expected


def position(pose):
    return [pose['position'][axis] for axis in 'xyz']


def shifted_as_requested(before, after):
    values = position(before)+position(after)+[
        pose['orientation'][axis] for pose in (before,after) for axis in 'xyzw']
    return (all(isfinite(x) for x in values)
            and dist(position(offset_pose(before)),position(after)) <= TOLERANCE_M
            and rotation_distance(before,after) <= .017453292519943295)


def displace(node, out, before, stationary, observe, send, *, on_first_verified=None):
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import SetEntityPose
    from rosidl_runtime_py.set_message import set_message_fields

    requested = offset_pose(before['pose'])
    request = SetEntityPose.Request(entity=Entity(name=ENTITY,type=Entity.MODEL))
    set_message_fields(request.pose,requested)
    atomic(out/'target_shift_request.json',dict(entity=ENTITY, service=SERVICE, pose=requested,
        before=before, stationary=stationary, simulation_only=True))
    if not send(node,SetEntityPose,SERVICE,request,5.).success:
        raise ValueError('simulator did not acknowledge the target shift')
    floor = time.monotonic()
    deadline = floor+4.
    verified = []
    while time.monotonic()<deadline and len(verified)<3:
        sample = observe(floor)
        floor = sample['received_monotonic_s']
        if shifted_as_requested(before['pose'],sample['pose']):
            verified.append(sample)
            if on_first_verified is not None:
                on_first_verified(sample)
                on_first_verified = None
        else:
            verified.clear()
    if len(verified)!=3:
        raise ValueError('simulator did not confirm the bounded target displacement')
    atomic(out/'target_shift_readback.json',dict(acknowledged=True, samples=verified,
        verified_ros_ns=node.get_clock().now().nanoseconds, used_for_control=False))
    return verified[-1]
