import cv2
import numpy as np
import pytest
from absolute_endpoint_box import SIGNS,cells,project,signed_planes


def test_planes_point_inward_in_both_vertex_orders():
    quad=np.array([[0.,0.],[1.,0.],[1.,1.],[0.,1.]])
    for ordered in (quad,quad[::-1]):
        n,b=signed_planes(ordered)
        assert min(np.array([.5,.5])@n.T-b)==pytest.approx(.5)
        assert min(np.array([-.2,.4])@n.T-b)<0


def test_occluded_box_keeps_true_center_and_impossible_background_refuses():
    camera=np.array([0.,0.,.7]);rot=np.diag([1.,-1.,-1.])
    k=np.array([[550.,0.,80.],[0.,550.,80.],[0.,0.,1.]])
    center=np.array([.0031,-.0062,.04])
    uv=project(center+SIGNS*[.025,.025,.04],k,camera,rot)
    mask=np.zeros((160,160),np.uint8);cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(uv).astype(np.int32)),255)
    partial=mask.copy();partial[:77]=0
    xy=np.array([[x,y] for x in np.linspace(-.024,.024,5) for y in np.linspace(-.024,.024,5)])+center[:2]
    result=cells(partial,mask==0,xy,center[2],k,camera,rot)
    assert result['state']=='bounded' and np.all(center[:2]>=result['lower_xy_m']) and np.all(center[:2]<=result['upper_xy_m'])
    assert cells(partial,np.ones_like(mask,bool),xy,center[2],k,camera,rot)['state']=='inconsistent'
    assert cells(partial,mask==0,xy[:2],center[2],k,camera,rot)['state']=='missing_depth_support'
