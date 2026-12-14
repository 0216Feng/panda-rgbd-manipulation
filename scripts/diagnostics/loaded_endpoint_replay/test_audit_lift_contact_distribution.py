import pytest
from unittest.mock import Mock, patch

from audit_lift_contact_distribution import contact_frame, summarize
from gazebo_probe_lift import LiftFeedbackUnavailable, await_stopped


def pair(name,z,force):
    vector = lambda y:dict(x=0.,y=y,z=0.)
    return dict(collision1=dict(name='target_cube::link::collision'),
                collision2=dict(name=f'panda::{name}::collision'),
                positions=[dict(x=0.,y=0.,z=z)],wrenches=[dict(header=dict(frame_id=''),
                    body_1_wrench=dict(force=vector(force)),body_2_wrench=dict(force=vector(-force)))])


def test_force_sizes_and_geometry_do_not_need_a_declared_force_frame():
    row = dict(stamp_ns=1,contacts=[pair('panda_leftfinger',.77,2.),pair('panda_rightfinger',.78,3.)])
    frame = contact_frame(row)
    assert frame['centroid_z_difference_m']==pytest.approx(-.01)
    assert frame['normalized_magnitude_imbalance']==pytest.approx(.2)
    assert frame['maximum_pair_antisymmetry_error']==0.
    assert summarize([row,row])['bilateral_geometry_frames']==1


def test_missing_wrenches_do_not_become_zero_force():
    left,right = pair('panda_leftfinger',.77,2.),pair('panda_rightfinger',.78,3.)
    right['wrenches'].clear()
    result = summarize([dict(stamp_ns=1,contacts=[left,right])])
    assert result['bilateral_geometry_frames']==1
    assert result['complete_force_frames']==0
    assert result['median_sum_point_force_magnitudes'] is None


def test_stopped_wait_retries_only_missing_feedback_not_motion():
    node = Mock()
    with (patch('gazebo_probe_lift.stopped',side_effect=[LiftFeedbackUnavailable(),('state',{})]),
          patch('gazebo_probe_lift.rclpy.spin_once') as spin):
        assert await_stopped(node,{})==('state',{})
        spin.assert_called_once()
    with patch('gazebo_probe_lift.stopped',side_effect=ValueError('arm moving')), pytest.raises(
            ValueError,match='moving'):
        await_stopped(node,{})
