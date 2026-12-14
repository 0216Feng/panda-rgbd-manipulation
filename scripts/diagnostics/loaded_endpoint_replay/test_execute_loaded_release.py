from execute_loaded_release import observed_support, placement
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler


def test_release_requires_near_table_and_upright():
    def grade(roll,z):
        return placement(PoseSpec('world',Vector3(.5,-.3,z),quaternion_from_euler(roll,0.,0.)).as_dict())
    assert grade(0.,.76)['settled_geometry_passed']
    assert not grade(0.,.768)['settled_geometry_passed']
    assert not grade(.06,.76)['settled_geometry_passed']


def test_table_contact_is_not_a_finger_contact():
    def row(index,other):
        return dict(stamp_ns=index,contacts=[dict(collision1={'name':'target_cube::target_link::collision'},
                                                 collision2={'name':other})])
    table = 'work_table::table_top::collision'
    assert observed_support([row(1,table),row(1,table),row(2,'panda::panda_leftfinger::collision')])==(1,1)
