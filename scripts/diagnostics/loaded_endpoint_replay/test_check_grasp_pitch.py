from math import cos, radians, sin

import pytest
from run import WIDE_PITCH, pitch_cases
from check_pitch_pick_place import bilateral_but_blocked

from check_grasp_pitch import pitched_hand
from panda_manipulation.geometry import (PoseSpec, Quaternion, Vector3, compose_pose,
                                         relative_pose, rotate_vector)


def test_pitch_keeps_box_center_and_closing_axis():
    angle = radians(-20)/2.
    original = PoseSpec('panda_link0',Vector3(.54,.14,.15),Quaternion(0.,sin(angle),0.,cos(angle)))
    box = PoseSpec('panda_link0',Vector3(.54,.10,.04),Quaternion(0.,0.,0.,1.))
    hand = pitched_hand(original,box,20)
    assert hand.orientation.as_dict()==pytest.approx(Quaternion(0.,0.,0.,1.).as_dict())
    assert rotate_vector(Vector3(0.,1.,0.),hand.orientation).as_dict()==pytest.approx(
        rotate_vector(Vector3(0.,1.,0.),original.orientation).as_dict())
    predicted = compose_pose(hand,PoseSpec('panda_hand',
        relative_pose(original,box,'panda_hand').position,Quaternion(0.,0.,0.,1.)),box.frame_id)
    assert predicted.position.as_dict()==pytest.approx(box.position.as_dict())


def test_wide_pitch_preserves_inventory_and_adds_only_four_face_axes():
    faces=[{'candidate_id':f'shared_palm_v1_pitch{pitch:+d}_yaw{yaw:02d}'}
           for pitch in (0,-20,20) for yaw in (0,2,4,6)]
    base=pitch_cases(faces,False)
    expanded=pitch_cases(faces,True)
    assert expanded[:12]==base and len(expanded)==28
    for angle in WIDE_PITCH:
        assert [f for f,p in expanded if p==angle]==faces[:4]
    with pytest.raises(ValueError):pitch_cases(faces[1:],True)


def test_wrist_search_is_not_admitted_by_failed_bilateral_contact():
    row=dict(ik=True,closure=False,closure_reasons=['unexpected_contact_pair','unintended_collision'])
    assert bilateral_but_blocked(row)
    row['closure_reasons'].append('missing_terminal_bilateral_contact')
    assert not bilateral_but_blocked(row)
