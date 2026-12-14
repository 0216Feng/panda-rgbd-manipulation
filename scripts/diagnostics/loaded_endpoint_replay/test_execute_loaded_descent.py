import pytest

from execute_loaded_descent import projection
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler


def test_projection_refuses_support_penetration_even_at_target_center():
    center = Vector3(.5,-.3,.761)
    nominal = PoseSpec('world',center,quaternion_from_euler(0.,0.,-2.35))
    grade = projection(nominal.as_dict())
    assert grade['within_envelope']
    assert grade['bottom_above_table_m']==pytest.approx(.001)
    tilted = PoseSpec('world',center,quaternion_from_euler(.1,0.,-2.35))
    assert not projection(tilted.as_dict())['within_envelope']
