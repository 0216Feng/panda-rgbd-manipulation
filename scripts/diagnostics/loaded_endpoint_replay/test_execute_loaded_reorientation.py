import pytest

from execute_loaded_reorientation import deviation, relative
from panda_manipulation.geometry import PoseSpec, Vector3, compose_pose, quaternion_from_euler


def test_world_rotation_does_not_imply_payload_slip():
    box = PoseSpec('panda_hand',Vector3(.01,.02,.1),quaternion_from_euler(0.,0.,.2))
    result = []
    for yaw in (0.,-2.35):
        hand = PoseSpec('panda_link0',Vector3(.5,-.3,.39),quaternion_from_euler(.1,.3,yaw))
        object_world = compose_pose(hand,box,'world').translated(0.,0.,.72)
        result.append(relative(hand.as_dict(),object_world.as_dict()))
    assert deviation(*result)==pytest.approx((0.,0.),abs=1e-7)
    result[1]['position']['z'] += .01
    assert deviation(*result)[0]==pytest.approx(.01)
