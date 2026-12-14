from copy import deepcopy

import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query

from check_standoff import object_pose, shifted_request


def endpoint():
    req = Query.Request()
    req.header.frame_id = 'panda_link0'
    req.phase, req.source_phase = 'ATTACHED_DESCENT', 'READY_WORLD'
    hand = Pose()
    hand.position.x, hand.position.z = .4, .2
    hand.orientation.y = hand.orientation.w = 2 ** -.5
    req.waypoints = [hand]
    obj = req.payload
    obj.id, obj.header.frame_id = 'target_cube', 'panda_hand'
    obj.pose.orientation.w = 1.
    primitive = Pose()
    primitive.position.z = .1
    primitive.orientation.w = 1.
    obj.primitive_poses = [primitive]
    req.start_state.attached_collision_objects = [
        AttachedCollisionObject(link_name='panda_hand', object=deepcopy(obj))]
    return req


@pytest.mark.parametrize('mm', [0, 4, 6, 8])
def test_depth_changes_hand_but_not_world_payload(mm):
    req = endpoint()
    old = deepcopy(req)
    value = shifted_request(req, mm)
    assert req == old
    assert value.waypoints[0].position.x == pytest.approx(.4 - mm/1000)
    assert value.payload.pose.position.z == pytest.approx(mm/1000)
    assert value.start_state.attached_collision_objects[0].object == value.payload
    assert object_pose(value).position.as_dict() == pytest.approx(object_pose(req).position.as_dict())


@pytest.mark.parametrize('fault', ['depth', 'phase', 'attachment'])
def test_refuses_undeclared_depth_or_ownership(fault):
    req = endpoint()
    mm = 4
    if fault == 'depth':
        mm = 3
    elif fault == 'phase':
        req.phase = 'READY_WORLD'
    else:
        req.start_state.attached_collision_objects[0].object.pose.position.z += .01
    with pytest.raises(ValueError):
        shifted_request(req, mm)
