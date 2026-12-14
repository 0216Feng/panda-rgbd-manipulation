import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from audit_rgb_projection_sweep import silhouette_hull
from audit_silhouette_visibility import visibility


def render(center):
    k = np.array([[950.,0,320],[0,950,240],[0,0,1]])
    t = np.array([.65,0.,.93])
    r = np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,-1.]])
    size = [.05,.05,.08]
    image = np.zeros((480,640,3),dtype=np.uint8)
    hull = silhouette_hull(np.array(center),size,k,t,r)
    cv2.fillConvexPoly(image,np.rint(hull).astype(np.int32),(0,0,240))
    return image,(size,k,t,r,.08)


def test_full_outline_admits_and_major_crop_refuses():
    image,args = render([.54,.1,.04])
    result = visibility(image,*args)
    assert result['accepted']
    assert result['center_m'] == pytest.approx([.54,.1,.04],abs=.001)
    x = int(result['centroid_uv'][0])
    crop = image.copy()
    crop[:,x:] = 0
    result = visibility(crop,*args)
    assert not result['accepted']
    assert 'area_ratio' in result['failed_checks']
    assert 'center_m' not in result


def test_view_boundary_refuses_instead_of_estimating_from_partial_mask():
    image,args = render([.54,.266,.04])
    result = visibility(image,*args)
    assert not result['accepted']
    assert result['reason']=='silhouette_at_image_border'
