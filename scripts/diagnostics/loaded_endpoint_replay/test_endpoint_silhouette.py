import numpy as np
import pytest
from inspect_endpoint_sensors import center_intervals,pixel_diagnostic,shifts


def test_truncated_face_does_not_prove_stationarity():
    full=np.zeros((32,32),np.uint8);full[8:24,8:24]=255
    part=full.copy();part[:16,:]=0
    possible=shifts(full,part);matrix=.0009*np.eye(2)
    assert (0,0) in possible and (0,6) in possible
    assert pixel_diagnostic(possible,matrix)['state']=='ambiguous'
    moved=np.zeros_like(part);moved[:,5:]=part[:,:-5]
    shifted=shifts(full,moved)
    assert set(shifted)=={(u+5,v) for u,v in possible}
    assert pixel_diagnostic(shifted,matrix)['state']=='above'


def test_discrete_offsets_are_not_a_subpixel_certificate():
    result=pixel_diagnostic([(0,0),(0,2)],.0009*np.eye(2))
    assert result['upper_m']>.002 and result['state']=='ambiguous'
    assert pixel_diagnostic([],.0009*np.eye(2))['state']=='inconsistent'


def test_extent_refuses_too_few_points_or_inconsistent_footprint():
    assert center_intervals(np.zeros((7,2))) is None
    points=np.zeros((10,2));points[3,0]=.06
    assert center_intervals(points) is None
    points[3,0]=.048
    a,b=center_intervals(points)
    assert b[0]-a[0]==pytest.approx(.003)
