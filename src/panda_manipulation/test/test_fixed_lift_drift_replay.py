from math import cos,radians,sin

import pytest
from diagnostics.audit_fixed_lift_drift import timeline


def sample(s,deg,status='valid'):
    q=[0.,0.,sin(radians(deg)/2),cos(radians(deg)/2)]
    return dict(rotation_status=status,rotation_pose_receipt_steady_ns=str(s*1_000_000_000),
        rotation_object_z='0.864',stage='cartesian_lift',rotation_left_contact='True',rotation_right_contact='True',
        **{'rotation_object_in_hand_q'+k:str(v) for k,v in zip('xyzw',q)})


def test_first_observed_crossing_uses_the_original_reference_and_clock_window():
    rows=[sample(1,7),sample(2,0),sample(3,.9),sample(4,7,'too_old'),sample(5,1.06),sample(6,1.28),sample(7,8)]
    valid,crossing=timeline(rows,[0.,0.,0.,1.],2,6,1.)
    assert len(valid)==4
    assert crossing['receipt_monotonic_s']==5 and crossing['rotation_deg']==pytest.approx(1.06)
    assert crossing['bilateral'] and crossing['reported_stage']=='cartesian_lift'


def test_stale_or_reordered_samples_cannot_be_used_to_assert_a_crossing():
    with pytest.raises(ValueError):timeline([sample(3,1.06),sample(2,0)],[0.,0.,0.,1.],2,3,1.)
    with pytest.raises(ValueError):timeline([sample(2,1.06,'too_old')],[0.,0.,0.,1.],2,3,1.)
