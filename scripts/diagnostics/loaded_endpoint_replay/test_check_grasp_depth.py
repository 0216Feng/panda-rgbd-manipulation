from math import sin, cos, pi

import pytest

from check_grasp_depth import depth_hand, translated_hand
import depth_pregrasp_candidate
from depth_pregrasp_candidate import is_screened_offset
from panda_manipulation.geometry import PoseSpec, Quaternion, Vector3


def test_depth_offset_is_local_not_world_vertical():
    hand = PoseSpec('panda_link0',Vector3(.5,.1,.2),Quaternion(sin(pi/4),0.,0.,cos(pi/4)))
    moved = depth_hand(hand,3.)
    assert moved.orientation == hand.orientation
    assert moved.position.as_dict() == pytest.approx(dict(x=.5,y=.097,z=.2))
    assert depth_hand(moved,-3.).position.as_dict() == pytest.approx(hand.position.as_dict())


def test_plan_only_variant_requires_the_selected_offset_to_pass_screening():
    assert is_screened_offset(-1.5,[0,-1.5])
    assert not is_screened_offset(-3.,[0,-1.5])
    assert not is_screened_offset(1.5,[1.5])


def test_world_y_ignores_hand_quaternion_and_changes_only_base_y():
    hand = PoseSpec('panda_link0',Vector3(.5,.1,.2),Quaternion(0.,0.,0.,1.))
    moved = translated_hand(hand,-6.,'world-y')
    assert moved.orientation == hand.orientation
    assert moved.position.as_dict() == pytest.approx(dict(x=.5,y=.094,z=.2))
    with pytest.raises(ValueError,match='Panda base'):
        translated_hand(PoseSpec('camera',hand.position,hand.orientation),-6.,'world-y')


def test_candidates_cannot_cross_screen_policy(monkeypatch):
    monkeypatch.setattr(depth_pregrasp_candidate, 'audit', lambda *_: {
        'policy': 'isolated_grasp_world_y_geometry_v1', 'sampled_candidates_mm': [-3., -6.]})
    with pytest.raises(ValueError, match='own sampled geometry'):
        depth_pregrasp_candidate.load_candidate(None,None,None,-3.)
