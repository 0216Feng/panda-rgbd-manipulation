from gazebo_probe_lift import measure_lift


def test_lift_requires_object_following_and_bilateral_contact_not_just_arm_success():
    hand = [0.,0.,.03]
    assert measure_lift(hand,[0.,0.,.029],4)
    assert not measure_lift(hand,[0.,0.,.001],4)
    assert not measure_lift(hand,[0.,0.,.03],2)
    assert not measure_lift(hand,[.009,0.,.03],4)
    assert not measure_lift([.004,0.,.03],[.004,0.,.03],4)
