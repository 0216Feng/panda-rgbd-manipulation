from math import cos, sin

import pytest

from audit_lift_contact_axis import contact_geometry, motion_axis
from panda_manipulation.geometry import Quaternion


def test_shortest_world_axis_is_sign_invariant():
    initial = Quaternion(0., 0., sin(.3), cos(.3))
    final = Quaternion(sin(.2)*cos(.3), -sin(.2)*sin(.3), cos(.2)*sin(.3), cos(.2)*cos(.3))
    axis, angle = motion_axis(initial, Quaternion(*(-v for v in vars(final).values())))
    assert axis == pytest.approx([1., 0., 0.], abs=1e-12)
    assert angle == pytest.approx(.4)
    assert motion_axis(initial, initial) == (None, 0.)


def test_contact_normal_axis_does_not_assume_centroid_line_is_normal():
    def contact(finger, x, z, normal):
        return dict(collision1={'name': 'target_cube::target_link::collision'},
                    collision2={'name': f'panda::{finger}::collision'},
                    positions=[dict(x=x, y=0., z=z)], normals=[dict(x=normal, y=0., z=0.)])
    row = dict(pose=dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),
               contact_witness={'contacts': [contact('panda_leftfinger',.025,.01,-1.),
                                              contact('panda_rightfinger',-.025,-.01,1.)]})
    geometry = contact_geometry(row)
    assert geometry['mean_contact_normal_axis'] == [1., 0., 0.]
    assert geometry['centroid_axis_from_right_to_left'][2] > .3
    assert geometry['maximum_side_plane_residual_m'] == 0.
    assert contact_geometry({}) is None
