import pytest

from check_grasp_placement import place_hand
from panda_manipulation.geometry import PoseSpec, Vector3, compose_pose, quaternion_from_euler, relative_pose
from replay_loaded_descent import PLACE


@pytest.mark.parametrize('yaw', [-135, -45, 45, 135])
def test_place_hand_preserves_grasp_and_fixed_object_center(yaw):
    box = PoseSpec('panda_link0',Vector3(.54,.1,.04),quaternion_from_euler(0.,0.,0.))
    hand = PoseSpec('panda_link0',Vector3(.54,.136,.154),quaternion_from_euler(.2,.3,.4))
    to_box = relative_pose(hand,box,'panda_hand')
    placed = compose_pose(place_hand(box,hand,yaw),to_box,'panda_link0')
    assert list(placed.position.as_dict().values())==pytest.approx(PLACE)
    assert placed.orientation.x==pytest.approx(0.)
    assert placed.orientation.y==pytest.approx(0.)
