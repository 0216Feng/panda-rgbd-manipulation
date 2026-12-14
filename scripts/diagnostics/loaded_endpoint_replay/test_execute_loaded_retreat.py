from copy import deepcopy

from execute_loaded_retreat import evidence_reason
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler


def test_retreat_refuses_even_one_finger_contact_or_object_motion():
    pose = PoseSpec('world',Vector3(.5,-.3,.76),quaternion_from_euler(0.,0.,0.)).as_dict()
    assert evidence_reason(pose,pose,0) is None
    assert evidence_reason(pose,pose,1)=='finger_contact_after_release'
    moved = deepcopy(pose)
    moved['position']['x'] += .001
    assert evidence_reason(pose,moved,0)=='placed_object_moved'
