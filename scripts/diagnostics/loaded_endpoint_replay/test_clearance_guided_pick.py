import struct
import numpy as np
import pytest

from check_clearance_guided_pick import box_distance, mesh_samples


def test_box_distance_distinguishes_inside_edge_and_outside():
    points=np.array([[0,0,0],[1,0,0],[2,2,0]])
    assert box_distance(points,np.zeros(3),np.ones(3))==pytest.approx([-1.,0.,2**.5])


def test_interior_samples_include_intersecting_face_with_clear_vertices(tmp_path):
    path=tmp_path/'face.stl'
    tri=[-3.,-2.,0.,3.,-2.,0.,0.,4.,0.]
    path.write_bytes(bytes(80)+struct.pack('<I12fH',1,0.,0.,1.,*tri,0))
    _,surface=mesh_samples(path)
    assert box_distance(np.array(tri).reshape(3,3),np.zeros(3),np.ones(3)).min()>0
    assert box_distance(surface,np.zeros(3),np.ones(3)).min()==-1.
    path.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(ValueError):mesh_samples(path)
