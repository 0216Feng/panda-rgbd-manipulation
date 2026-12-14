import numpy as np
import pytest
from outside_camera_visibility import box_triangles,ray_hits


@pytest.mark.parametrize('z,hit',[(.5,True),(-.2,False),(1.2,False)])
def test_occluder_must_be_between_camera_and_surface(z,hit):
    camera=np.array([0.,0.,1.]);ends=np.array([[0.,0.,0.],[.8,0.,0.]])
    box=box_triangles(np.array([.2,.2,.1]))+[0,0,z]
    seen=ray_hits(camera,ends,box)
    assert np.isfinite(seen[0])==hit and np.isinf(seen[1])
    if hit:assert seen[0]==pytest.approx(.45)


def test_backfaces_are_not_treated_as_transparent():
    c=np.array([0.,0.,1.]);end=np.array([[0.,0.,0.]])
    tri=np.array([[[-.2,-.2,.5],[.2,-.2,.5],[0.,.2,.5]]])
    assert ray_hits(c,end,tri)[0]==ray_hits(c,end,tri[:,::-1])[0]==pytest.approx(.5)
